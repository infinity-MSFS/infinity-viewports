// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! One-shot diagnostic capture and the copy helpers shared with the live stream.
//!
//! The **layer scan** copies every shader-readable render target of a given size
//! seen within one frame into a single `RTGB` container. It is how a new
//! viewport's targets are identified (which RT is lit colour, depth, normals…)
//! before the stream is pointed at them. Copies are recorded into the sim's own
//! command list at the barrier where the target becomes readable, with balanced
//! transitions, and read back a few frames later.
//!
//! Nothing here can ask the sim's GPU whether it has run a copy: that takes
//! a fence on the sim's command queue, which the hooks never touch. So a
//! read-back buffer is marked before its copy is recorded
//! ([`Readback::mark_pending`]) and read only once the copy has written over
//! the marks ([`Readback::filled`]); the wait of a few frames is the
//! shortest a copy is given, not a promise that it ran.
//!
//! [`tick`] runs once per frame and also drives [`crate::stream`].

use std::cell::Cell;
use std::ffi::c_void;
use std::mem::ManuallyDrop;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use infinity_viewports_diag::hot;
use windows::Win32::Graphics::Direct3D12::{
    D3D12_HEAP_FLAG_NONE, D3D12_HEAP_PROPERTIES, D3D12_HEAP_TYPE_READBACK,
    D3D12_PLACED_SUBRESOURCE_FOOTPRINT, D3D12_RESOURCE_BARRIER, D3D12_RESOURCE_BARRIER_0,
    D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES, D3D12_RESOURCE_BARRIER_FLAG_NONE,
    D3D12_RESOURCE_BARRIER_TYPE_TRANSITION, D3D12_RESOURCE_DESC, D3D12_RESOURCE_DIMENSION_BUFFER,
    D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATES,
    D3D12_RESOURCE_TRANSITION_BARRIER, D3D12_TEXTURE_COPY_LOCATION, D3D12_TEXTURE_COPY_LOCATION_0,
    D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT, D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX,
    D3D12_TEXTURE_LAYOUT_ROW_MAJOR, ID3D12Device, ID3D12GraphicsCommandList, ID3D12Resource,
};
use windows::Win32::Graphics::Dxgi::Common::{DXGI_FORMAT, DXGI_SAMPLE_DESC};
use windows::core::Interface;

/// Result of the last scan, for the service thread to log.
static DUMP_RESULT: Mutex<Option<String>> = Mutex::new(None);
/// Our own frame counter; readbacks are read a few frames after the copy was
/// recorded, by when the sim's GPU has normally executed it.
static CAPTURE_FRAME: AtomicU64 = AtomicU64::new(0);
/// Frames to wait after recording before looking at a scan's read-backs.
const READBACK_LATENCY: u64 = 3;
/// Frames more a scan waits for copies the GPU has not run by then, before
/// it is written without them.
const SCAN_PATIENCE: u64 = 40;

/// Where a copied texture's rows lie in its read-back buffer.
#[derive(Clone, Copy)]
pub(crate) struct Rows {
    /// Bytes from one row's start to the next (the GPU pads rows).
    pub pitch: u32,
    /// Bytes of a row that are the texture's.
    pub bytes: u32,
    pub count: u32,
}

/// A read-back buffer, mapped for as long as it lives.
#[derive(Clone)]
pub(crate) struct Readback {
    buf: ID3D12Resource,
    /// Where it is mapped: good until the last reference to `buf` goes.
    base: usize,
}

/// What [`Readback::mark_pending`] leaves where a copy's first and last
/// bytes will land. Read as the stream's formats, each half is a NaN no
/// renderer writes: a signalling one as R32_FLOAT, and one in every channel
/// of R11G11B10_FLOAT with mantissas no hardware picks. In any other
/// format they are sixteen bytes a picture would have to match by chance.
const NOT_RUN_HEAD: [u8; 8] = [0xD5, 0x57, 0xBF, 0xFF, 0xEA, 0xAF, 0xBE, 0xFF];
const NOT_RUN_TAIL: [u8; 8] = [0xEA, 0xAF, 0xBE, 0xFF, 0xD5, 0x57, 0xBF, 0xFF];

impl Readback {
    /// A buffer of `size` bytes on `device`, in COPY_DEST state, mapped.
    pub(crate) unsafe fn create(device: &ID3D12Device, size: u64) -> Result<Readback, String> {
        let heap = D3D12_HEAP_PROPERTIES {
            Type: D3D12_HEAP_TYPE_READBACK,
            ..Default::default()
        };
        let desc = D3D12_RESOURCE_DESC {
            Dimension: D3D12_RESOURCE_DIMENSION_BUFFER,
            Alignment: 0,
            Width: size.max(1),
            Height: 1,
            DepthOrArraySize: 1,
            MipLevels: 1,
            Format: DXGI_FORMAT(0),
            SampleDesc: DXGI_SAMPLE_DESC {
                Count: 1,
                Quality: 0,
            },
            Layout: D3D12_TEXTURE_LAYOUT_ROW_MAJOR,
            Flags: Default::default(),
        };
        let mut res: Option<ID3D12Resource> = None;
        unsafe {
            device
                .CreateCommittedResource(
                    &heap,
                    D3D12_HEAP_FLAG_NONE,
                    &desc,
                    D3D12_RESOURCE_STATE_COPY_DEST,
                    None,
                    &mut res,
                )
                .map_err(|e| format!("CreateCommittedResource(readback): {e}"))?;
        }
        let buf = res.ok_or("readback resource is null")?;
        // Mapped once and left so: a buffer on a CPU-readable heap may stay
        // mapped while the GPU writes it, and what the GPU wrote is there
        // to read without mapping again.
        let mut base: *mut c_void = std::ptr::null_mut();
        unsafe { buf.Map(0, None, Some(&mut base)) }.map_err(|e| format!("Map(readback): {e}"))?;
        if base.is_null() {
            return Err("the readback buffer mapped to nothing".into());
        }
        Ok(Readback {
            buf,
            base: base as usize,
        })
    }

    pub(crate) fn resource(&self) -> &ID3D12Resource {
        &self.buf
    }

    /// Where the two marks of a copy laid out as `rows` go (the start of
    /// its first row, the end of its last) and how long each is. `None`
    /// for a copy of nothing.
    fn marks(rows: Rows) -> Option<(usize, usize, usize)> {
        if rows.count == 0 || rows.bytes == 0 {
            return None;
        }
        let len = (rows.bytes as usize).min(NOT_RUN_HEAD.len());
        let last_row = (rows.count as usize - 1) * rows.pitch as usize;
        Some((0, last_row + rows.bytes as usize - len, len))
    }

    /// Marks the buffer as not yet filled by the copy laid out as `rows`
    /// that is about to be recorded into it.
    ///
    /// # Safety
    /// The buffer holds at least what that copy writes.
    pub(crate) unsafe fn mark_pending(&self, rows: Rows) {
        let Some((head, tail, len)) = Self::marks(rows) else {
            return;
        };
        let base = self.base as *mut u8;
        // The tail last: on a copy so small that the two overlap, it is
        // the tail's bytes that `filled` then finds.
        unsafe {
            std::ptr::copy_nonoverlapping(NOT_RUN_HEAD.as_ptr(), base.add(head), len);
            std::ptr::copy_nonoverlapping(NOT_RUN_TAIL.as_ptr(), base.add(tail), len);
        }
    }

    /// Whether the GPU has run the copy recorded after
    /// [`mark_pending`](Self::mark_pending): both marks are written over.
    ///
    /// # Safety
    /// As for `mark_pending`, with the same `rows`.
    pub(crate) unsafe fn filled(&self, rows: Rows) -> bool {
        let Some((head, tail, len)) = Self::marks(rows) else {
            return true;
        };
        let base = self.base as *const u8;
        let at = |offset: usize| {
            let mut got = [0u8; NOT_RUN_HEAD.len()];
            // Copied out, not borrowed: the GPU may be writing it.
            unsafe { std::ptr::copy_nonoverlapping(base.add(offset), got.as_mut_ptr(), len) };
            got
        };
        at(head)[..len] != NOT_RUN_HEAD[..len] && at(tail)[..len] != NOT_RUN_TAIL[..len]
    }

    /// Copies row `y` of a copy laid out as `rows` to `dst`, without the
    /// padding.
    ///
    /// # Safety
    /// As for `mark_pending`, `y` below `rows.count`, and `dst` good for
    /// `rows.bytes` bytes.
    pub(crate) unsafe fn copy_row(&self, rows: Rows, y: usize, dst: *mut u8) {
        let src = (self.base as *const u8).wrapping_add(y * rows.pitch as usize);
        unsafe { std::ptr::copy_nonoverlapping(src, dst, rows.bytes as usize) };
    }

    /// Copies one channel of row `y` of a copy laid out as `rows` to `dst`,
    /// packed: of every `pixel` bytes, the `len` at `at` (`channel` is
    /// those three).
    ///
    /// # Safety
    /// As for `copy_row`, with `at + len` no more than `pixel`, and `dst`
    /// good for `len` bytes a pixel.
    pub(crate) unsafe fn copy_row_channel(
        &self,
        rows: Rows,
        y: usize,
        channel: (usize, usize, usize),
        dst: *mut u8,
    ) {
        let (pixel, at, len) = channel;
        let src = (self.base as *const u8).wrapping_add(y * rows.pitch as usize);
        for x in 0..rows.bytes as usize / pixel.max(1) {
            unsafe {
                std::ptr::copy_nonoverlapping(src.add(x * pixel + at), dst.add(x * len), len)
            };
        }
    }
}

/// A recorded layer awaiting read-back.
struct LayerReadback {
    buf: Readback,
    rows: Rows,
    w: u32,
    format: u32,
    role: u32,
}

/// A queued layer scan.
struct ScanJob {
    path: String,
    width: u32,
    height: u32,
    /// Resource pointers already captured this scan (dedupe; one RT transitions
    /// to readable several times a frame). Doubles as the reservation/cap count.
    seen: Vec<usize>,
    /// Captured layers (role = capture order).
    caps: Vec<LayerReadback>,
    /// Hard cap on captures so a busy size can't run away.
    max: usize,
}
static SCAN_JOB: Mutex<Option<ScanJob>> = Mutex::new(None);
/// Frame by which collection stops (0 = inactive). Collects over a couple of
/// presents so it spans a full frame of barriers.
static SCAN_DEADLINE: AtomicU64 = AtomicU64::new(0);
/// Frame at which to read the scanned layers back (0 = none pending).
static SCAN_READY_FRAME: AtomicU64 = AtomicU64::new(0);
/// Presents to collect over before reading back.
const SCAN_WINDOW: u64 = 2;

/// Request a one-shot scan of every readable RT at `width`×`height`.
pub fn request_layer_scan(path: String, width: u32, height: u32) {
    // A scan wakes the hooks as a stream does (`crate::hook::active`), and
    // what they remember from before they went idle is about command lists
    // that have since been reset unseen.
    if !crate::stream::stream_active() {
        crate::hook::wake();
    }
    if let Ok(mut g) = SCAN_JOB.lock() {
        *g = Some(ScanJob {
            path,
            width,
            height,
            seen: Vec::new(),
            caps: Vec::new(),
            max: 64,
        });
    }
    SCAN_READY_FRAME.store(0, Ordering::Release);
    SCAN_DEADLINE.store(
        CAPTURE_FRAME.load(Ordering::Acquire) + SCAN_WINDOW,
        Ordering::Release,
    );
}

/// Whether a layer scan is collecting (cheap gate for the barrier hook).
pub fn scan_pending() -> bool {
    SCAN_DEADLINE.load(Ordering::Acquire) != 0
}

/// If a scan is active and `resource` matches its size and hasn't been captured
/// yet, copy it. Claim under a brief lock, record lock-free, store under a brief
/// lock (holding it across the D3D work would convoy the sim's render threads).
///
/// # Safety
/// `cmdlist` must be a valid, recording `ID3D12GraphicsCommandList`.
pub unsafe fn record_scan_layer(
    cmdlist: *mut c_void,
    resource: &ID3D12Resource,
    desc: &D3D12_RESOURCE_DESC,
    state_after_raw: u32,
) {
    let (w, h) = (desc.Width as u32, desc.Height);
    let ptr = resource.as_raw() as usize;

    // Phase 1 — reserve (dedupe + cap) under a brief lock.
    {
        let Ok(mut guard) = SCAN_JOB.lock() else {
            return;
        };
        let Some(job) = guard.as_mut() else { return };
        if w != job.width || h != job.height || job.seen.len() >= job.max || job.seen.contains(&ptr)
        {
            return;
        }
        job.seen.push(ptr);
    }

    // Phase 2 — record the copy lock-free.
    let state_after = D3D12_RESOURCE_STATES(state_after_raw as i32);
    let result = unsafe { record_layer_inner(cmdlist, resource, desc, state_after, 0) };

    // Phase 3 — store the readback (role = capture order).
    let Ok(mut guard) = SCAN_JOB.lock() else {
        return;
    };
    let Some(job) = guard.as_mut() else { return };
    match result {
        Ok(mut rb) => {
            rb.role = job.caps.len() as u32;
            job.caps.push(rb);
        }
        Err(e) => set_result(format!("scan layer (fmt {}) failed: {e}", desc.Format.0)),
    }
}

/// Take the last scan result message, if any (called from the service thread).
pub fn take_result() -> Option<String> {
    DUMP_RESULT.lock().ok().and_then(|mut g| g.take())
}

fn set_result(msg: String) {
    if let Ok(mut g) = DUMP_RESULT.lock() {
        *g = Some(msg);
    }
}

unsafe fn record_layer_inner(
    cmdlist: *mut c_void,
    resource: &ID3D12Resource,
    desc: &D3D12_RESOURCE_DESC,
    state_after: D3D12_RESOURCE_STATES,
    role: u32,
) -> Result<LayerReadback, String> {
    unsafe {
        let mut dev: Option<ID3D12Device> = None;
        resource
            .GetDevice(&mut dev)
            .map_err(|e| format!("GetDevice: {e}"))?;
        let device = dev.ok_or("resource has no device")?;
        let mut fp = D3D12_PLACED_SUBRESOURCE_FOOTPRINT::default();
        let mut row_bytes = 0u64;
        let mut total = 0u64;
        device.GetCopyableFootprints(
            desc,
            0,
            1,
            0,
            Some(&mut fp),
            None,
            Some(&mut row_bytes),
            Some(&mut total),
        );
        if total == u64::MAX {
            return Err("the texture has no copyable footprint".into());
        }
        if !crate::device::alive(&device) {
            return Err("the device was removed".into());
        }
        let rows = Rows {
            pitch: fp.Footprint.RowPitch,
            bytes: row_bytes as u32,
            count: desc.Height,
        };
        let readback = Readback::create(&device, total)?;
        readback.mark_pending(rows);
        let list =
            ID3D12GraphicsCommandList::from_raw_borrowed(&cmdlist).ok_or("null command list")?;

        hot!(
            "scan: copy {:#x} (fmt {}) from state {:#x} on list {:#x}",
            resource.as_raw() as usize,
            desc.Format.0,
            state_after.0,
            cmdlist as usize
        );
        barrier(
            list,
            resource,
            D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES,
            state_after,
            D3D12_RESOURCE_STATE_COPY_SOURCE,
        );
        let src = D3D12_TEXTURE_COPY_LOCATION {
            pResource: ManuallyDrop::new(Some(resource.clone())),
            Type: D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX,
            Anonymous: D3D12_TEXTURE_COPY_LOCATION_0 {
                SubresourceIndex: 0,
            },
        };
        let dst = D3D12_TEXTURE_COPY_LOCATION {
            pResource: ManuallyDrop::new(Some(readback.resource().clone())),
            Type: D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT,
            Anonymous: D3D12_TEXTURE_COPY_LOCATION_0 {
                PlacedFootprint: fp,
            },
        };
        list.CopyTextureRegion(&dst, 0, 0, 0, &src, None);
        drop(ManuallyDrop::into_inner(src.pResource));
        drop(ManuallyDrop::into_inner(dst.pResource));
        barrier(
            list,
            resource,
            D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES,
            D3D12_RESOURCE_STATE_COPY_SOURCE,
            state_after,
        );

        Ok(LayerReadback {
            buf: readback,
            rows,
            w: desc.Width as u32,
            format: desc.Format.0 as u32,
            role,
        })
    }
}

/// Work one thread does at a time, done once more when it was asked for
/// while it ran.
///
/// Whoever asks meanwhile does not wait (it is a render thread, inside a
/// hook) and is not forgotten either: the thread at work goes round again
/// before it leaves, and that round starts after everyone who asked.
struct Turns(AtomicU32);

impl Turns {
    const fn new() -> Turns {
        Turns(AtomicU32::new(0))
    }

    fn run(&self, mut work: impl FnMut()) {
        // 0: nobody is at work. 1: someone is. More: and was asked again.
        if self.0.fetch_add(1, Ordering::AcqRel) != 0 {
            return;
        }
        loop {
            work();
            if self
                .0
                .compare_exchange(1, 0, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
            {
                return;
            }
            // However many asked, one more round serves them all.
            self.0.store(1, Ordering::Release);
        }
    }
}

/// One tick at a time: a tick reads the read-back buffers and writes the
/// video mapping, which has a single writer. And none lost: the stream's
/// only tick is the one asked for as a frame's slot fills, and a full slot
/// whose tick never ran is not filled, and so not ticked, again.
static TICKING: Turns = Turns::new();
/// When [`idle_tick`] last ticked.
static LAST_IDLE_TICK: Mutex<Option<Instant>> = Mutex::new(None);
/// The service thread's tick period while only a scan is running. Longer than
/// a frame at any rate worth scanning at, so [`SCAN_WINDOW`] ticks still span
/// a whole frame of barriers and [`READBACK_LATENCY`] ticks still outlast the
/// GPU.
const IDLE_TICK_PERIOD: Duration = Duration::from_millis(50);

/// Frames ticked so far (diagnostics).
pub fn frames_ticked() -> u64 {
    CAPTURE_FRAME.load(Ordering::Acquire)
}

/// The frame tick: advance the frame counter, drive the live stream, and
/// finish a layer scan once its copies have executed.
///
/// There is no `Present` hook to call this (`crate::hook`'s header has why).
/// While a stream runs, [`crate::stream`] calls it as each nose frame's slot
/// fills; while only a scan runs, the service thread does ([`idle_tick`]).
pub fn tick() {
    TICKING.run(tick_inner);
}

/// The service thread's tick, for a layer scan with no stream to pace it.
/// Call it every service loop: it does nothing while a stream is running
/// (the stream paces the scan then) or while no scan is in progress, and
/// otherwise ticks once per [`IDLE_TICK_PERIOD`].
pub fn idle_tick() {
    if crate::stream::stream_active() {
        return;
    }
    let scanning =
        SCAN_DEADLINE.load(Ordering::Acquire) != 0 || SCAN_READY_FRAME.load(Ordering::Acquire) != 0;
    if !scanning {
        return;
    }
    let due = match LAST_IDLE_TICK.lock() {
        Ok(mut last) => {
            let due = last.is_none_or(|t| t.elapsed() >= IDLE_TICK_PERIOD);
            if due {
                *last = Some(Instant::now());
            }
            due
        }
        Err(_) => false,
    };
    if due {
        tick();
    }
}

fn tick_inner() {
    let frame = CAPTURE_FRAME.fetch_add(1, Ordering::AcqRel) + 1;

    // Continuous stream: read back the ready frame and publish it, then rotate
    // the ring. Cheap and a no-op when not streaming.
    unsafe { crate::stream::stream_tick(frame) };

    // Layer scan: stop collecting at the deadline, schedule the read-back, then
    // write every captured layer to one container.
    let sdead = {
        let d = SCAN_DEADLINE.load(Ordering::Acquire);
        d != 0 && frame >= d
    };
    if sdead {
        SCAN_DEADLINE.store(0, Ordering::Release);
        SCAN_READY_FRAME.store(frame + READBACK_LATENCY, Ordering::Release);
    }
    let sready = SCAN_READY_FRAME.load(Ordering::Acquire);
    if sready != 0 && frame >= sready {
        // Written once the GPU has run every copy, or the wait for the
        // ones it has not is over.
        let waiting = frame < sready + SCAN_PATIENCE
            && SCAN_JOB
                .lock()
                .is_ok_and(|g| g.as_ref().is_some_and(|job| !job.filled()));
        if !waiting {
            SCAN_READY_FRAME.store(0, Ordering::Release);
            if let Some(job) = SCAN_JOB.lock().ok().and_then(|mut g| g.take()) {
                let msg = unsafe { write_scan(&job) };
                set_result(msg);
            }
        }
    }
}

impl ScanJob {
    /// Whether the GPU has run every copy the scan recorded.
    fn filled(&self) -> bool {
        // SAFETY: each buffer was made for the copy its `rows` describe.
        self.caps.iter().all(|rb| unsafe { rb.buf.filled(rb.rows) })
    }
}

/// Map every scanned layer and write one container file ("RTGB": magic, version,
/// layer count, then per layer {role, format, w, h, byte_len, tight bytes};
/// role = capture order). The consumer renders each layer
/// format-aware so we can eyeball which 1024×576 RT is which.
unsafe fn write_scan(job: &ScanJob) -> String {
    unsafe {
        let mut out = Vec::new();
        out.extend_from_slice(b"RTGB");
        out.extend_from_slice(&1u32.to_le_bytes()); // version
        out.extend_from_slice(&(job.caps.len() as u32).to_le_bytes());

        let mut got = Vec::new();
        let mut not_run = 0usize;
        for rb in &job.caps {
            // Left out rather than written as whatever the buffer held.
            if !rb.buf.filled(rb.rows) {
                not_run += 1;
                continue;
            }
            let (h, rowb) = (rb.rows.count as usize, rb.rows.bytes as usize);
            let mut bytes = vec![0u8; rowb * h];
            for y in 0..h {
                rb.buf
                    .copy_row(rb.rows, y, bytes.as_mut_ptr().add(y * rowb));
            }
            out.extend_from_slice(&rb.role.to_le_bytes());
            out.extend_from_slice(&rb.format.to_le_bytes());
            out.extend_from_slice(&rb.w.to_le_bytes());
            out.extend_from_slice(&rb.rows.count.to_le_bytes());
            out.extend_from_slice(&(bytes.len() as u32).to_le_bytes());
            out.extend_from_slice(&bytes);
            got.push(format!("#{} fmt{}", rb.role, rb.format));
        }
        // The count in the header is of the layers that follow it.
        out[8..12].copy_from_slice(&(got.len() as u32).to_le_bytes());

        let path = resolve_path(&job.path, "gbuf");
        if let Err(e) = std::fs::write(&path, &out) {
            return format!("scan write {}: {e}", path.display());
        }
        let left_out = if not_run == 0 {
            String::new()
        } else {
            format!("; {not_run} more left out, the GPU had not run their copies")
        };
        format!(
            "scanned {} layer(s) at {}x{} [{}] -> {}{left_out}",
            got.len(),
            job.width,
            job.height,
            got.join(", "),
            path.display()
        )
    }
}

/// Resolve `path` to a writable absolute file, defaulting relative names into the
/// temp dir and ensuring the given extension.
fn resolve_path(path: &str, ext: &str) -> std::path::PathBuf {
    let mut out = std::path::PathBuf::from(path);
    if out.extension().is_none() {
        out.set_extension(ext);
    }
    if out.is_relative() {
        // Sanitize the host-supplied final component: characters illegal in
        // Windows filenames (notably ':', which would otherwise create an NTFS
        // alternate data stream, hiding the output and dropping the extension).
        if let Some(name) = out.file_name().map(|n| {
            n.to_string_lossy()
                .replace([':', '*', '?', '"', '<', '>', '|'], "_")
        }) {
            out.set_file_name(name);
        }
        out = std::env::temp_dir().join(out);
    }
    out
}

thread_local! {
    /// Set while this thread is inside a barrier of ours ([`barrier`]).
    static OWN_BARRIER: Cell<bool> = const { Cell::new(false) };
}

/// True while this thread is recording a barrier of ours and not the sim's.
///
/// The command list's `ResourceBarrier` is hooked, so [`barrier`] comes back
/// in through `crate::hook`'s barrier hook, and the second barrier of a copy
/// (back to the readable state the texture was in) looks there like the sim
/// making that texture readable a second time. Found 31 Dec 2026 in the live
/// sim: that extra sighting stepped the stream's cloud group one texture
/// ahead, so the cloud range was taken in 10 frames of 7,000.
pub(crate) fn own_barrier() -> bool {
    OWN_BARRIER.with(|own| own.get())
}

/// Record a transition barrier of `subresource` (or
/// `D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES`) and reclaim the resource
/// reference it clones.
pub(crate) unsafe fn barrier(
    list: &ID3D12GraphicsCommandList,
    res: &ID3D12Resource,
    subresource: u32,
    before: D3D12_RESOURCE_STATES,
    after: D3D12_RESOURCE_STATES,
) {
    let b = D3D12_RESOURCE_BARRIER {
        Type: D3D12_RESOURCE_BARRIER_TYPE_TRANSITION,
        Flags: D3D12_RESOURCE_BARRIER_FLAG_NONE,
        Anonymous: D3D12_RESOURCE_BARRIER_0 {
            Transition: ManuallyDrop::new(D3D12_RESOURCE_TRANSITION_BARRIER {
                pResource: ManuallyDrop::new(Some(res.clone())),
                Subresource: subresource,
                StateBefore: before,
                StateAfter: after,
            }),
        },
    };
    let outer = OWN_BARRIER.with(|own| own.replace(true));
    unsafe { list.ResourceBarrier(std::slice::from_ref(&b)) };
    OWN_BARRIER.with(|own| own.set(outer));
    // Reclaim the cloned ref so the resource's ref-count stays balanced.
    let t = unsafe { ManuallyDrop::into_inner(b.Anonymous.Transition) };
    drop(ManuallyDrop::into_inner(t.pResource));
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    #[test]
    fn work_asked_for_while_it_runs_is_done_once_more() {
        let turns = Turns::new();
        let runs = Cell::new(0);
        turns.run(|| {
            runs.set(runs.get() + 1);
            if runs.get() == 1 {
                // Asked twice while the first round runs: neither runs
                // inside it, and one more round answers both.
                turns.run(|| unreachable!("two at work"));
                turns.run(|| unreachable!("two at work"));
            }
        });
        assert_eq!(runs.get(), 2);
        // Nobody is left at work.
        turns.run(|| runs.set(runs.get() + 1));
        assert_eq!(runs.get(), 3);
    }

    /// From many threads: never two at work, and a round always starts
    /// after the last one asked.
    #[test]
    fn rounds_do_not_overlap_and_the_last_request_is_served() {
        static TURNS: Turns = Turns::new();
        static AT_WORK: AtomicU32 = AtomicU32::new(0);
        static ASKED: AtomicU64 = AtomicU64::new(0);
        static SERVED: AtomicU64 = AtomicU64::new(0);
        let threads: Vec<_> = (0..8)
            .map(|_| {
                std::thread::spawn(|| {
                    for _ in 0..20_000 {
                        ASKED.fetch_add(1, Ordering::SeqCst);
                        TURNS.run(|| {
                            let asked = ASKED.load(Ordering::SeqCst);
                            assert_eq!(AT_WORK.fetch_add(1, Ordering::SeqCst), 0);
                            SERVED.fetch_max(asked, Ordering::SeqCst);
                            AT_WORK.fetch_sub(1, Ordering::SeqCst);
                        });
                    }
                })
            })
            .collect();
        for thread in threads {
            thread.join().expect("a round overlapped another");
        }
        assert_eq!(
            SERVED.load(Ordering::SeqCst),
            ASKED.load(Ordering::SeqCst),
            "the last request was dropped"
        );
    }
}
