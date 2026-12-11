// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! Nose-view cloud composite.
//!
//! Volumetric clouds are composited by a bind of three targets and no depth:
//! R11G11B10 colour, R8_SNORM, R8_UNORM. On a secondary camera that colour
//! target is a same-size texture the view never samples. When that bind
//! immediately follows the nose scene colour on the same command list, target
//! 0 is replaced with the scene colour. The main view's merge already uses its
//! scene colour as target 0, so the same-resource check leaves it alone.
//!
//! The live stream copies a colour target at its first readable transition.
//! That transition is recorded before this pass draws, so the picture misses
//! the composite. After a redirect, the stream stops taking those early copies
//! and one copy of the redirected colour is recorded when the pass ends: the
//! next bind, a barrier on that colour, or `Close`. The draws are already in
//! the command list by then, and the colour is still the render target unless
//! the barrier says otherwise.
//!
//! Counters are the probe. `shaped == 0` means this view never binds that
//! merge. `shaped > 0` and `merges == 0` means the merge is real but does not
//! follow the nose colour (a barrier, or a different previous target).
//! `redirects > 0` and `posted == 0` means the pass never ended on this vtable.
//!
//! Lifetime: the map is keyed by descriptor handle, and the sim reuses a
//! handle for an unrelated view once it has freed the old target (the nose
//! view is recreated, a resize, a stowed HUD's view erased). A stale entry
//! there once pointed a redirect at a freed texture. So every view the
//! device creates at a tracked handle replaces or removes its entry, each
//! entry holds a reference on its texture and on its device, and a dropped
//! entry's references are only released [`RETIRE_AFTER`] later, after any
//! command list that latched its raw pointers has long been recorded.
//!
//! A handle the sim never writes again would keep its entry, and with it a
//! freed nose view's targets in video memory, for the rest of the session.
//! So an entry also goes once ours is the last reference on its texture
//! ([`release_unowned`], on the service thread's heartbeat), and when the
//! map is full the oldest goes to make room. Nothing is kept past the
//! views themselves: the device a redirect goes through is the one that
//! made the views it binds, held by their entries.

use std::cell::Cell;
use std::collections::HashMap;
use std::ffi::c_void;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{LazyLock, Mutex};
use std::time::{Duration, Instant};

use infinity_viewports_diag::hot;
use windows::Win32::Graphics::Direct3D12::{
    D3D12_CPU_DESCRIPTOR_HANDLE, D3D12_DESCRIPTOR_HEAP_DESC, D3D12_DESCRIPTOR_HEAP_FLAG_NONE,
    D3D12_DESCRIPTOR_HEAP_TYPE_RTV, D3D12_RENDER_TARGET_VIEW_DESC, D3D12_RENDER_TARGET_VIEW_DESC_0,
    D3D12_RESOURCE_DIMENSION_TEXTURE2D, D3D12_RESOURCE_STATE_RENDER_TARGET,
    D3D12_RTV_DIMENSION_TEXTURE2D, D3D12_RTV_DIMENSION_TEXTURE2DARRAY, D3D12_TEX2D_RTV,
    ID3D12DescriptorHeap, ID3D12Device, ID3D12Resource,
};
use windows::Win32::Graphics::Dxgi::Common::{
    DXGI_FORMAT, DXGI_FORMAT_R8_SNORM, DXGI_FORMAT_R8_UNORM, DXGI_FORMAT_R11G11B10_FLOAT,
};
use windows::core::{IUnknown_Vtbl, Interface};

/// Nose scene size. The driver asks the engine for this picture.
const NOSE_W: u32 = 1024;
const NOSE_H: u32 = 576;
const FMT_COLOR: u32 = DXGI_FORMAT_R11G11B10_FLOAT.0 as u32;
const FMT_SNORM: u32 = DXGI_FORMAT_R8_SNORM.0 as u32;
const FMT_UNORM: u32 = DXGI_FORMAT_R8_UNORM.0 as u32;

type OmFn = unsafe extern "system" fn(
    *mut c_void,
    u32,
    *const D3D12_CPU_DESCRIPTOR_HANDLE,
    i32,
    *const D3D12_CPU_DESCRIPTOR_HANDLE,
);

/// One render-target view we have seen created.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct View {
    /// The device that created it (the `this` of the call).
    pub device: usize,
    pub resource: usize,
    pub format: u32,
    pub width: u32,
    pub height: u32,
    pub mip: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CloudStats {
    pub tracked: u32,
    /// `OMSetRenderTargets` calls observed. Zero means this vtable is not the one the sim records on.
    pub om_calls: u64,
    pub scene_binds: u64,
    /// Three-target nose-sized merge signature, whether or not it followed the scene colour.
    pub shaped: u64,
    pub merges: u64,
    pub redirects: u64,
    pub refusals: u64,
    /// Copies of the redirected colour recorded after the cloud pass.
    pub posted: u64,
    /// Pass ended, but the copy was not recorded (stream off, or the slot was busy).
    pub misses: u64,
}

struct ListState {
    list: usize,
    scene: Option<View>,
    /// Redirected nose colour waiting until the cloud pass finishes drawing.
    pending: Option<View>,
}

/// A tracked view and the references that keep what it names alive.
struct Held {
    view: View,
    /// The descriptor step of the view's device: the views of a bind given
    /// as one handle sit this far apart.
    step: usize,
    /// Its place in the order views were tracked ([`TRACKED`]): the oldest
    /// goes first when the map is full.
    order: u64,
    /// `view.resource`.
    resource: ID3D12Resource,
    /// `view.device`: the redirect calls through that pointer.
    _device: ID3D12Device,
}

/// How long a dropped view's texture and device are kept: far longer than
/// one frame's recording, so a pointer latched on a command list never
/// dangles.
const RETIRE_AFTER: Duration = Duration::from_secs(3);
/// Views tracked at once. A nose view has a handful; this many means the
/// sim makes them at handles it never writes again and keeps their
/// textures, and then only the newest are worth knowing.
const MAX_VIEWS: usize = 4096;

/// The three descriptors a redirect binds through.
struct LocalHeap {
    /// The device they belong to (its pointer, and a reference so that
    /// pointer stays this device's).
    device: usize,
    _device: ID3D12Device,
    _heap: ID3D12DescriptorHeap,
    handles: [D3D12_CPU_DESCRIPTOR_HANDLE; 3],
}

static VIEWS: LazyLock<Mutex<HashMap<usize, Held>>> = LazyLock::new(|| Mutex::new(HashMap::new()));
/// Views counted as they are tracked ([`Held::order`]).
static TRACKED: AtomicU64 = AtomicU64::new(0);
/// Dropped views, released once [`RETIRE_AFTER`] has passed.
static RETIRED: Mutex<Vec<(Instant, Held)>> = Mutex::new(Vec::new());
static LISTS: Mutex<Vec<ListState>> = Mutex::new(Vec::new());
/// The redirect's descriptors, made on first use for the device that needs
/// them. One set for every thread: a redirect holds this from writing them
/// to binding them.
static HEAP: Mutex<Option<LocalHeap>> = Mutex::new(None);
/// Lists that currently hold a latched nose colour. Barriers skip the map when this is zero.
static LATCHED: AtomicU64 = AtomicU64::new(0);
static OM_CALLS: AtomicU64 = AtomicU64::new(0);
static SCENE_BINDS: AtomicU64 = AtomicU64::new(0);
static SHAPED: AtomicU64 = AtomicU64::new(0);
static MERGES: AtomicU64 = AtomicU64::new(0);
static REDIRECTS: AtomicU64 = AtomicU64::new(0);
static REFUSALS: AtomicU64 = AtomicU64::new(0);
static POSTED: AtomicU64 = AtomicU64::new(0);
static MISSES: AtomicU64 = AtomicU64::new(0);
/// Set after the first successful redirect. The stream then ignores early colour copies.
static COLOR_OWNED: AtomicBool = AtomicBool::new(false);

thread_local! {
    /// Inside the post-pass copy. Barriers recorded for that copy must not re-enter it.
    static COPYING: Cell<bool> = const { Cell::new(false) };
}

/// Moves dropped entries to the retired list, and releases the ones that
/// have been there long enough.
fn retire(dropped: impl IntoIterator<Item = Held>) {
    let Ok(mut retired) = RETIRED.lock() else {
        return;
    };
    let now = Instant::now();
    retired.extend(dropped.into_iter().map(|held| (now, held)));
    retired.retain(|(at, _)| now.duration_since(*at) < RETIRE_AFTER);
}

/// Whether anyone but this module holds `resource`.
fn held_elsewhere(resource: &ID3D12Resource) -> bool {
    let raw = Interface::as_raw(resource);
    // SAFETY: a COM object begins with a pointer to its vtable, and every
    // vtable begins with `IUnknown`'s three methods. `Release` answers
    // with the count that is left, ours included.
    unsafe {
        let vtable = &**(raw as *const *const IUnknown_Vtbl);
        (vtable.AddRef)(raw);
        (vtable.Release)(raw) > 1
    }
}

/// Takes out of `views` every entry whose texture the sim has let go of:
/// ours is the last reference, so no view of it can be bound again.
fn take_unowned(views: &mut HashMap<usize, Held>, dropped: &mut Vec<Held>) {
    let unowned: Vec<usize> = views
        .iter()
        .filter(|(_, held)| !held_elsewhere(&held.resource))
        .map(|(handle, _)| *handle)
        .collect();
    dropped.extend(unowned.iter().filter_map(|handle| views.remove(handle)));
}

/// Takes the entry tracked longest ago out of `views`.
fn take_oldest(views: &mut HashMap<usize, Held>, dropped: &mut Vec<Held>) {
    let oldest = views
        .iter()
        .min_by_key(|(_, held)| held.order)
        .map(|(handle, _)| *handle);
    dropped.extend(oldest.and_then(|handle| views.remove(&handle)));
}

/// Stops tracking the views whose texture the sim has let go of
/// ([`take_unowned`]), which gives the texture back once [`RETIRE_AFTER`]
/// has passed.
fn release_unowned() {
    let mut dropped = Vec::new();
    if let Ok(mut views) = VIEWS.lock() {
        take_unowned(&mut views, &mut dropped);
    }
    retire(dropped);
}

/// Lets go of every reference this module holds on the sim's objects: the
/// tracked views' textures and devices, and the redirect's descriptors.
/// For an unload, once the hooks are out and no call is inside one: nothing
/// is latched then, so nothing has to wait out [`RETIRE_AFTER`].
pub fn release() {
    reset_lists();
    let views = VIEWS
        .lock()
        .map(|mut views| std::mem::take(&mut *views))
        .unwrap_or_default();
    drop(views);
    if let Ok(mut retired) = RETIRED.lock() {
        retired.clear();
    }
    if let Ok(mut heap) = HEAP.lock() {
        *heap = None;
    }
}

/// The counters, for the service thread's heartbeat. Also where views the
/// sim has freed stop being tracked ([`release_unowned`]): off the render
/// threads, and often enough that a freed view's textures are not held
/// for long.
pub fn stats() -> CloudStats {
    release_unowned();
    let tracked = VIEWS.lock().map(|g| g.len() as u32).unwrap_or(0);
    CloudStats {
        tracked,
        om_calls: OM_CALLS.load(Ordering::Relaxed),
        scene_binds: SCENE_BINDS.load(Ordering::Relaxed),
        shaped: SHAPED.load(Ordering::Relaxed),
        merges: MERGES.load(Ordering::Relaxed),
        redirects: REDIRECTS.load(Ordering::Relaxed),
        refusals: REFUSALS.load(Ordering::Relaxed),
        posted: POSTED.load(Ordering::Relaxed),
        misses: MISSES.load(Ordering::Relaxed),
    }
}

/// The stream should leave colour to the post-merge copy.
pub fn color_owned_by_merge() -> bool {
    COLOR_OWNED.load(Ordering::Acquire)
}

/// True while this thread is recording the post-merge copy. The barrier hook
/// forwards straight through so the copy's own transitions do not recurse.
pub fn copying() -> bool {
    COPYING.with(|c| c.get())
}

/// This barrier is the redirected colour leaving the cloud pass.
pub fn barrier_ends_pass(list: *mut c_void, resource: usize) -> bool {
    if list.is_null() || resource == 0 || copying() {
        return false;
    }
    let Ok(lists) = LISTS.lock() else {
        return false;
    };
    lists
        .iter()
        .any(|s| s.list == list as usize && s.pending.is_some_and(|p| p.resource == resource))
}

/// Record the redirected colour, if this list still has one. `state_now` is the
/// resource state at this point in the command list.
///
/// # Safety
/// `list` must be a command list that is still recording.
pub unsafe fn flush_pending(list: *mut c_void, state_now: u32) {
    if list.is_null() || copying() {
        return;
    }
    let Some(view) = take_pending(list) else {
        return;
    };
    struct ClearCopy;
    impl Drop for ClearCopy {
        fn drop(&mut self) {
            COPYING.with(|c| c.set(false));
        }
    }
    COPYING.with(|c| c.set(true));
    let _guard = ClearCopy;
    let ok = unsafe {
        crate::stream::record_merged_color(list, view.resource, view.width, view.height, state_now)
    };
    if ok {
        POSTED.fetch_add(1, Ordering::Relaxed);
    } else {
        MISSES.fetch_add(1, Ordering::Relaxed);
    }
}

/// The cloud pass ended with the colour still bound as a render target.
///
/// # Safety
/// `list` must be a command list that is still recording.
pub unsafe fn flush_target(list: *mut c_void) {
    unsafe { flush_pending(list, D3D12_RESOURCE_STATE_RENDER_TARGET.0 as u32) }
}

/// The cloud pass ended where no copy can be recorded: the frame goes
/// without its colour.
pub fn miss_pending(list: *mut c_void) {
    if take_pending(list).is_some() {
        MISSES.fetch_add(1, Ordering::Relaxed);
    }
}

/// The list was reset. Its recorded draws will not execute.
pub fn drop_pending(list: *mut c_void) {
    if list.is_null() {
        return;
    }
    let Ok(mut lists) = LISTS.lock() else {
        return;
    };
    if let Some(state) = lists.iter_mut().find(|s| s.list == list as usize) {
        state.pending = None;
    }
}

/// Record a render-target view the device just created, when it views a
/// nose-sized cloud-merge target. Other views are ignored.
pub fn note_created(
    device: *mut c_void,
    resource: *mut c_void,
    desc: *const D3D12_RENDER_TARGET_VIEW_DESC,
    handle: usize,
) {
    if handle == 0 {
        return;
    }
    let Some(mut held) = describe(device, resource, desc) else {
        // Any other view at a tracked handle: the old target is gone from
        // that slot (and may be freed), so its entry must go too.
        forget_handle(handle);
        return;
    };
    let Ok(mut views) = VIEWS.lock() else { return };
    let mut dropped = Vec::new();
    if views.len() >= MAX_VIEWS && !views.contains_key(&handle) {
        take_unowned(&mut views, &mut dropped);
        if views.len() >= MAX_VIEWS {
            take_oldest(&mut views, &mut dropped);
        }
    }
    held.order = TRACKED.fetch_add(1, Ordering::Relaxed);
    dropped.extend(views.insert(handle, held));
    drop(views);
    retire(dropped);
}

fn forget_handle(handle: usize) {
    let Ok(mut views) = VIEWS.lock() else { return };
    if views.is_empty() {
        return;
    }
    let old = views.remove(&handle);
    drop(views);
    if old.is_some() {
        retire(old);
    }
}

/// Forget every command list's latch and pending copy. Called before the
/// hooks wake from idle: they did not see the resets in between, so any
/// state still here belongs to recordings that no longer exist.
pub fn reset_lists() {
    if let Ok(mut lists) = LISTS.lock() {
        lists.clear();
    }
    LATCHED.store(0, Ordering::Relaxed);
    // A view recreated while idle may never merge again: until a redirect
    // proves it does, the stream takes its own colour copies.
    COLOR_OWNED.store(false, Ordering::Release);
}

/// Drop a command list's latched scene colour. A barrier or reset between the
/// scene bind and the merge means that colour is no longer the bound target.
pub fn forget(list: *mut c_void) {
    if list.is_null() || LATCHED.load(Ordering::Relaxed) == 0 {
        return;
    }
    let Ok(mut lists) = LISTS.lock() else { return };
    let Some(state) = lists.iter_mut().find(|s| s.list == list as usize) else {
        return;
    };
    if state.scene.take().is_some() {
        LATCHED.fetch_sub(1, Ordering::Relaxed);
    }
}

/// Observe one `OMSetRenderTargets`. Always forwards to `orig`. May bind the
/// nose scene colour over the merge's unread target 0.
///
/// The second bind, when it happens, calls `orig` rather than the hooked
/// vtable, so it does not re-enter here.
///
/// # Safety
/// `list` must be a recording graphics command list. `orig` is the unhooked method.
pub unsafe fn on_om(
    list: *mut c_void,
    count: u32,
    handles: *const D3D12_CPU_DESCRIPTOR_HANDLE,
    contiguous: i32,
    depth: *const D3D12_CPU_DESCRIPTOR_HANDLE,
    orig: OmFn,
) {
    // A previous cloud pass has already drawn. Copy its colour before this bind
    // replaces the targets. The redirect below arms a new pending after that.
    unsafe { flush_target(list) };
    OM_CALLS.fetch_add(1, Ordering::Relaxed);
    let prev = scene_of(list);
    let looked = lookup(count, handles, contiguous != 0);
    let bound = looked.unwrap_or(Bound::UNKNOWN);
    let views = bound.views;
    let triple = match (count, views[0], views[1], views[2]) {
        (3, Some(a), Some(b), Some(c)) => Some([a, b, c]),
        _ => None,
    };
    let shaped = triple
        .as_ref()
        .is_some_and(|t| merge_shaped(!depth.is_null(), t));
    if shaped {
        SHAPED.fetch_add(1, Ordering::Relaxed);
    }
    let merge = shaped
        && scene_then_merge(
            prev,
            !depth.is_null(),
            triple.as_ref().unwrap_or(&[View::EMPTY; 3]),
        );
    if merge {
        MERGES.fetch_add(1, Ordering::Relaxed);
    }
    unsafe { orig(list, count, handles, contiguous, depth) };
    let mut redirected = None;
    if merge {
        if let (Some(scene), Some(targets)) = (prev, triple.as_ref()) {
            let step = bound.step;
            if unsafe { redirect(scene, targets, handles, contiguous != 0, step, orig, list) } {
                REDIRECTS.fetch_add(1, Ordering::Relaxed);
                COLOR_OWNED.store(true, Ordering::Release);
                redirected = Some(scene);
            } else {
                REFUSALS.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
    // A poisoned view map leaves the latch as it was. An unresolved bind clears it.
    if looked.is_some() {
        let new_scene = next_scene(merge, prev, views[0]);
        if new_scene.is_some() && !merge {
            SCENE_BINDS.fetch_add(1, Ordering::Relaxed);
        }
        set_scene(list, new_scene);
    }
    if let Some(scene) = redirected {
        set_pending(list, scene);
    }
}

/// Binds `scene` in place of target 0 of the merge `targets` the sim just
/// bound through `handles` (`step` apart when given as one handle). False
/// when it was left as the sim bound it.
unsafe fn redirect(
    scene: View,
    targets: &[View; 3],
    handles: *const D3D12_CPU_DESCRIPTOR_HANDLE,
    contiguous: bool,
    step: usize,
    orig: OmFn,
    list: *mut c_void,
) -> bool {
    // The view made below and the descriptors copied below all go through
    // one device: the one that made the scene colour's view. Targets
    // another device made (there is normally no other) are left alone:
    // mixing devices is a crash.
    let ours = scene.device;
    if ours == 0 || targets.iter().any(|t| t.device != ours) {
        return false;
    }
    if step == 0 || handles.is_null() {
        return false;
    }
    // Both alive: a tracked view holds its texture and its device, and a
    // latched one's hold outlasts the recording (`RETIRE_AFTER`).
    let raw = ours as *mut c_void;
    let Some(device) = (unsafe { ID3D12Device::from_raw_borrowed(&raw) }) else {
        return false;
    };
    let raw = scene.resource as *mut c_void;
    let Some(resource) = (unsafe { ID3D12Resource::from_raw_borrowed(&raw) }) else {
        return false;
    };
    let desc = D3D12_RENDER_TARGET_VIEW_DESC {
        Format: DXGI_FORMAT(scene.format as i32),
        ViewDimension: D3D12_RTV_DIMENSION_TEXTURE2D,
        Anonymous: D3D12_RENDER_TARGET_VIEW_DESC_0 {
            Texture2D: D3D12_TEX2D_RTV {
                MipSlice: 0,
                PlaneSlice: 0,
            },
        },
    };
    // Held to the end: the bind reads the three descriptors as it is
    // recorded, and another thread's redirect writes the same three. The
    // bind goes to `orig`, never back through the hook, so this is not
    // taken twice on one thread.
    let Ok(mut heap) = HEAP.lock() else {
        return false;
    };
    let Some(rtvs) = local_handles(&mut heap, device) else {
        return false;
    };
    // Through the unhooked method: the hooked one would take this view, in
    // our own heap, for one of the sim's and track it.
    let created = unsafe {
        crate::hook::create_rtv_unhooked(
            Interface::as_raw(device),
            Interface::as_raw(resource),
            &desc,
            rtvs[0],
        )
    };
    if !created {
        return false;
    }
    for i in 1..3 {
        let src = unsafe { src_handle(handles, i, contiguous, step) };
        if src == 0 {
            return false;
        }
        unsafe {
            device.CopyDescriptorsSimple(
                1,
                rtvs[i as usize],
                D3D12_CPU_DESCRIPTOR_HANDLE { ptr: src },
                D3D12_DESCRIPTOR_HEAP_TYPE_RTV,
            );
        }
    }
    hot!(
        "cloud: bind scene colour {:#x} over merge target 0 on list {:#x}",
        scene.resource,
        list as usize
    );
    unsafe { orig(list, 3, rtvs.as_ptr(), 0, std::ptr::null()) };
    true
}

/// The redirect's three descriptors on `device`, made the first time and
/// again when the device is another one.
fn local_handles(
    slot: &mut Option<LocalHeap>,
    device: &ID3D12Device,
) -> Option<[D3D12_CPU_DESCRIPTOR_HANDLE; 3]> {
    let owner = Interface::as_raw(device) as usize;
    if slot.as_ref().is_none_or(|heap| heap.device != owner) {
        *slot = None;
        let desc = D3D12_DESCRIPTOR_HEAP_DESC {
            Type: D3D12_DESCRIPTOR_HEAP_TYPE_RTV,
            NumDescriptors: 3,
            Flags: D3D12_DESCRIPTOR_HEAP_FLAG_NONE,
            NodeMask: 0,
        };
        let heap: ID3D12DescriptorHeap = unsafe { device.CreateDescriptorHeap(&desc) }.ok()?;
        let base = unsafe { heap.GetCPUDescriptorHandleForHeapStart() };
        let step =
            unsafe { device.GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV) }
                as usize;
        if step == 0 || base.ptr == 0 {
            return None;
        }
        *slot = Some(LocalHeap {
            device: owner,
            _device: device.clone(),
            _heap: heap,
            handles: [
                base,
                D3D12_CPU_DESCRIPTOR_HANDLE {
                    ptr: base.ptr + step,
                },
                D3D12_CPU_DESCRIPTOR_HANDLE {
                    ptr: base.ptr + 2 * step,
                },
            ],
        });
    }
    slot.as_ref().map(|heap| heap.handles)
}

/// The `index`-th handle of a bind: `step` past the first when the bind
/// gave one handle for a run of descriptors, otherwise the one it listed.
unsafe fn src_handle(
    handles: *const D3D12_CPU_DESCRIPTOR_HANDLE,
    index: u32,
    contiguous: bool,
    step: usize,
) -> usize {
    unsafe {
        if contiguous {
            (*handles).ptr + index as usize * step
        } else {
            (*handles.add(index as usize)).ptr
        }
    }
}

/// What the first three targets of a bind are.
#[derive(Clone, Copy)]
struct Bound {
    /// `None` for a handle that is not tracked.
    views: [Option<View>; 3],
    /// The descriptor step of the first target's device, 0 when that
    /// target is not tracked.
    step: usize,
}

impl Bound {
    const UNKNOWN: Bound = Bound {
        views: [None; 3],
        step: 0,
    };
}

/// `None` means the view map could not be read (leave the latch alone).
/// A bind whose first target is not tracked is all unknown: neither the
/// merge nor the scene colour starts with one.
fn lookup(
    count: u32,
    handles: *const D3D12_CPU_DESCRIPTOR_HANDLE,
    contiguous: bool,
) -> Option<Bound> {
    if count == 0 || count > 8 || handles.is_null() {
        return Some(Bound::UNKNOWN);
    }
    let Ok(views) = VIEWS.lock() else { return None };
    // SAFETY: the bind has at least one target, so one handle is there.
    let first = unsafe { (*handles).ptr };
    let Some(head) = views.get(&first) else {
        return Some(Bound::UNKNOWN);
    };
    let mut bound = Bound {
        views: [Some(head.view), None, None],
        step: head.step,
    };
    for i in 1..count.min(3) {
        let handle = unsafe { src_handle(handles, i, contiguous, head.step) };
        bound.views[i as usize] = views.get(&handle).map(|held| held.view);
    }
    Some(bound)
}

fn scene_of(list: *mut c_void) -> Option<View> {
    if list.is_null() || LATCHED.load(Ordering::Relaxed) == 0 {
        return None;
    }
    let Ok(lists) = LISTS.lock() else { return None };
    lists
        .iter()
        .find(|s| s.list == list as usize)
        .and_then(|s| s.scene)
}

fn set_scene(list: *mut c_void, scene: Option<View>) {
    if list.is_null() {
        return;
    }
    let Ok(mut lists) = LISTS.lock() else { return };
    if let Some(state) = lists.iter_mut().find(|s| s.list == list as usize) {
        let had = state.scene.is_some();
        let has = scene.is_some();
        state.scene = scene;
        if had != has {
            if has {
                LATCHED.fetch_add(1, Ordering::Relaxed);
            } else {
                LATCHED.fetch_sub(1, Ordering::Relaxed);
            }
        }
        return;
    }
    if scene.is_none() {
        return;
    }
    if lists.len() >= 128 {
        lists.clear();
        LATCHED.store(0, Ordering::Relaxed);
    }
    lists.push(ListState {
        list: list as usize,
        scene,
        pending: None,
    });
    LATCHED.fetch_add(1, Ordering::Relaxed);
}

fn set_pending(list: *mut c_void, view: View) {
    if list.is_null() || view.resource == 0 {
        return;
    }
    let Ok(mut lists) = LISTS.lock() else {
        return;
    };
    if let Some(state) = lists.iter_mut().find(|s| s.list == list as usize) {
        state.pending = Some(view);
        return;
    }
    if lists.len() >= 128 {
        lists.clear();
        LATCHED.store(0, Ordering::Relaxed);
    }
    lists.push(ListState {
        list: list as usize,
        scene: None,
        pending: Some(view),
    });
}

fn take_pending(list: *mut c_void) -> Option<View> {
    let Ok(mut lists) = LISTS.lock() else {
        return None;
    };
    lists
        .iter_mut()
        .find(|s| s.list == list as usize)
        .and_then(|s| s.pending.take())
}

/// The view, with a reference on its texture and its device, when it can
/// be a cloud-merge target of the nose size.
fn describe(
    device: *mut c_void,
    resource: *mut c_void,
    desc: *const D3D12_RENDER_TARGET_VIEW_DESC,
) -> Option<Held> {
    if resource.is_null() {
        return None;
    }
    let (fmt_hint, mip) = if desc.is_null() {
        (0, 0)
    } else {
        let d = unsafe { &*desc };
        let mip = mip_of(d)?;
        if mip != 0 {
            return None;
        }
        (d.Format.0 as u32, mip)
    };
    if fmt_hint != 0 && !cloud_format(fmt_hint) {
        return None;
    }
    let raw = resource;
    let res = unsafe { ID3D12Resource::from_raw_borrowed(&raw) }?;
    let rd = unsafe { res.GetDesc() };
    if rd.Dimension != D3D12_RESOURCE_DIMENSION_TEXTURE2D || rd.SampleDesc.Count > 1 {
        return None;
    }
    let format = if fmt_hint == 0 {
        rd.Format.0 as u32
    } else {
        fmt_hint
    };
    if !cloud_format(format) {
        return None;
    }
    let width = rd.Width as u32;
    let height = rd.Height;
    if width != NOSE_W || height != NOSE_H {
        return None;
    }
    // The `this` of the call that made the view: a device.
    let raw = device;
    let dev = unsafe { ID3D12Device::from_raw_borrowed(&raw) }?;
    let step =
        unsafe { dev.GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV) } as usize;
    if step == 0 {
        return None;
    }
    Some(Held {
        view: View {
            device: device as usize,
            resource: resource as usize,
            format,
            width,
            height,
            mip,
        },
        step,
        order: 0,
        resource: res.clone(),
        _device: dev.clone(),
    })
}

fn mip_of(desc: &D3D12_RENDER_TARGET_VIEW_DESC) -> Option<u32> {
    if desc.ViewDimension == D3D12_RTV_DIMENSION_TEXTURE2D
        || desc.ViewDimension == D3D12_RTV_DIMENSION_TEXTURE2DARRAY
    {
        Some(unsafe { desc.Anonymous.Texture2D.MipSlice })
    } else {
        None
    }
}

fn cloud_format(format: u32) -> bool {
    format == FMT_COLOR || format == FMT_SNORM || format == FMT_UNORM
}

fn nose_target(view: View) -> bool {
    view.resource != 0
        && view.mip == 0
        && view.width == NOSE_W
        && view.height == NOSE_H
        && cloud_format(view.format)
}

fn is_nose_colour(view: &View) -> bool {
    view.format == FMT_COLOR && nose_target(*view)
}

/// What the latch holds after this bind. A merge keeps the scene colour so a
/// following merge can still see it. Any other bind keeps target 0 only when
/// that target is the nose scene colour.
fn next_scene(merge: bool, prev: Option<View>, rt0: Option<View>) -> Option<View> {
    if merge {
        prev.filter(is_nose_colour)
    } else {
        rt0.filter(is_nose_colour)
    }
}

/// True when `current` is the three-target nose-sized merge, ignoring what was bound before it.
pub fn merge_shaped(depth: bool, current: &[View]) -> bool {
    if depth || current.len() != 3 {
        return false;
    }
    let color = current[0];
    color.resource != 0
        && color.mip == 0
        && color.format == FMT_COLOR
        && color.width == NOSE_W
        && color.height == NOSE_H
        && current[1].resource != 0
        && current[1].format == FMT_SNORM
        && current[1].width == color.width
        && current[1].height == color.height
        && current[2].resource != 0
        && current[2].format == FMT_UNORM
        && current[2].width == color.width
        && current[2].height == color.height
}

/// True when `current` is the unread nose cloud merge that follows `prev`.
pub fn scene_then_merge(prev: Option<View>, depth: bool, current: &[View]) -> bool {
    let Some(prev) = prev else { return false };
    if !merge_shaped(depth, current) || !is_nose_colour(&prev) {
        return false;
    }
    current[0].resource != prev.resource
}

impl View {
    const EMPTY: View = View {
        device: 0,
        resource: 0,
        format: 0,
        width: 0,
        height: 0,
        mip: 0,
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    fn view(resource: usize, format: u32) -> View {
        View {
            device: 1,
            resource,
            format,
            width: NOSE_W,
            height: NOSE_H,
            mip: 0,
        }
    }

    #[test]
    fn merge_follows_a_different_nose_colour() {
        let prev = view(1, FMT_COLOR);
        let current = [view(2, FMT_COLOR), view(3, FMT_SNORM), view(4, FMT_UNORM)];
        assert!(scene_then_merge(Some(prev), false, &current));
        assert!(merge_shaped(false, &current));
    }

    #[test]
    fn main_view_already_targets_its_scene_colour() {
        let prev = view(7, FMT_COLOR);
        let current = [view(7, FMT_COLOR), view(3, FMT_SNORM), view(4, FMT_UNORM)];
        assert!(!scene_then_merge(Some(prev), false, &current));
    }

    #[test]
    fn depth_or_wrong_size_is_not_the_merge() {
        let prev = view(1, FMT_COLOR);
        let current = [view(2, FMT_COLOR), view(3, FMT_SNORM), view(4, FMT_UNORM)];
        assert!(!scene_then_merge(Some(prev), true, &current));
        assert!(!merge_shaped(true, &current));
        let mut tall = prev;
        tall.height = 1262;
        assert!(!scene_then_merge(Some(tall), false, &current));
    }

    #[test]
    fn shaped_merge_without_a_previous_colour_is_not_redirected() {
        let current = [view(2, FMT_COLOR), view(3, FMT_SNORM), view(4, FMT_UNORM)];
        assert!(merge_shaped(false, &current));
        assert!(!scene_then_merge(None, false, &current));
    }

    #[test]
    fn latch_keeps_the_scene_across_the_merge_and_drops_it_after() {
        let scene = view(1, FMT_COLOR);
        let aux = view(9, FMT_SNORM);
        assert_eq!(next_scene(true, Some(scene), Some(aux)), Some(scene));
        assert_eq!(next_scene(false, Some(scene), Some(aux)), None);
        assert_eq!(next_scene(false, Some(scene), Some(scene)), Some(scene));
        assert_eq!(next_scene(false, Some(scene), None), None);
    }
}
