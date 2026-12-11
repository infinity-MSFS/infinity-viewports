// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! A stand-in for the parts of the sim the driver touches, for tests.
//!
//! It is real memory laid out as `contract` records it (a view manager with
//! its entry table and id counter, a renderer with its eight views, camera
//! nodes behind generation handles) and the engine functions the driver
//! calls, behaving as the reviewed code does. Where the real function would
//! go on to corrupt something (it trusts the entry it is given), the fake
//! writes down a violation instead: a test that ends with none has not
//! asked the engine for anything it cannot survive.

use std::ffi::c_void;
use std::sync::atomic::{AtomicPtr, AtomicU64, Ordering};
use std::sync::{Mutex, MutexGuard};

use windows::Win32::System::LibraryLoader::GetModuleHandleW;

use crate::contract::*;
use crate::discover::Resolved;

/// The renderer global the driver reads. One per process, so one fake world
/// at a time ([`SERIAL`]).
static RENDERER: AtomicU64 = AtomicU64::new(0);
static WORLD: AtomicPtr<World> = AtomicPtr::new(std::ptr::null_mut());
static SERIAL: Mutex<()> = Mutex::new(());

const MANAGER_BYTES: usize = 0x100;
const ENTRY_BYTES: usize = 0x130;
const VIEW_BYTES: usize = 0x600;
const NODE_BYTES: usize = 0x180;
const CAMERA_BYTES: usize = 0x800;
/// The size the sim gives a view it brings up: the main window's.
pub const MAIN_SIZE: (i32, i32) = (2560, 1440);

/// Offsets inside a handle's control block: what it names, and the
/// generation that makes a handle to it live.
const CONTROL_PAYLOAD: u64 = 0;
const CONTROL_GENERATION: u64 = 28;

pub struct World {
    _serial: MutexGuard<'static, ()>,
    /// Everything allocated, kept so the addresses stay good.
    blocks: Vec<Box<[u64]>>,
    pub manager: u64,
    heads: u64,
    renderer: u64,
    views: [u64; VIEW_SLOTS],
    /// Entry nodes by id: a rebuilt manager gets the same memory for the
    /// same id again, the worst an allocator can do to the driver.
    nodes: Vec<u64>,
    generation: u32,
    /// The camera nodes and cameras of the sim's own views.
    sim_objects: Vec<u64>,
    /// Whether the sim brings new entries up on its update.
    pub realizes: bool,
    /// Whether a view brought up gets a size at all (not on a build whose
    /// view layout moved).
    pub sizes_views: bool,
    main_size: (i32, i32),
    resized: bool,
    /// What was asked of the engine, in order.
    pub calls: Vec<String>,
    /// Calls the real engine would have answered by corrupting something.
    pub violations: Vec<String>,
}

fn put<T>(addr: u64, value: T) {
    unsafe { (addr as *mut T).write_unaligned(value) }
}

fn get<T: Copy>(addr: u64) -> T {
    unsafe { (addr as *const T).read_unaligned() }
}

fn world() -> &'static mut World {
    // SAFETY: set by `World::new` to a box that outlives every call the
    // driver makes in that test; tests are serialised.
    unsafe { &mut *WORLD.load(Ordering::Acquire) }
}

impl World {
    /// A sim in flight: one renderer, one view manager, and the pilot's own
    /// view up in slot 0 as entry 1.
    pub fn new() -> Box<World> {
        let serial = SERIAL.lock().unwrap_or_else(|p| p.into_inner());
        let mut world = Box::new(World {
            _serial: serial,
            blocks: Vec::new(),
            manager: 0,
            heads: 0,
            renderer: 0,
            views: [0; VIEW_SLOTS],
            nodes: Vec::new(),
            generation: 100,
            sim_objects: Vec::new(),
            realizes: true,
            sizes_views: true,
            main_size: MAIN_SIZE,
            resized: false,
            calls: Vec::new(),
            violations: Vec::new(),
        });
        world.manager = world.alloc(MANAGER_BYTES);
        world.heads = world.alloc(8);
        world.renderer = world.alloc(RENDERER_VIEW_ARRAY as usize + 8);
        let array = world.alloc(VIEW_SLOTS * 8);
        for slot in 0..VIEW_SLOTS {
            let view = world.alloc(VIEW_BYTES);
            world.views[slot] = view;
            put(array + slot as u64 * 8, view);
        }
        put(world.renderer + RENDERER_VIEW_ARRAY, array);
        put(world.manager + ENTRY_TABLE + 4, 1u32);
        put(world.manager + ENTRY_TABLE + 8, world.heads);
        RENDERER.store(world.renderer, Ordering::Release);
        WORLD.store(&mut *world, Ordering::Release);
        world.sim_entry();
        world.update();
        world
    }

    /// The engine functions and the renderer global, as `discover` would
    /// hand them to a driver, with the image base they are relative to.
    pub fn resolved() -> (usize, Resolved) {
        let base = unsafe { GetModuleHandleW(None) }.map_or(0, |m| m.0 as usize);
        let rva = |address: usize| (address - base) as u32;
        let resolved = Resolved {
            init: rva(init as *const () as usize),
            activate: rva(activate as *const () as usize),
            create: rva(create as *const () as usize),
            erase: rva(erase as *const () as usize),
            set_position: rva(set_vector as *const () as usize),
            set_up: rva(set_vector as *const () as usize),
            set_target: rva(set_vector as *const () as usize),
            set_fov: rva(set_fov as *const () as usize),
            update_view: rva(update_view as *const () as usize),
            refresh: rva(refresh as *const () as usize),
            manager_update: 0,
            renderer_global: rva(&RENDERER as *const AtomicU64 as usize),
            manager_vtable: 0,
            clip_offsets_proved: true,
            how: String::new(),
        };
        (base, resolved)
    }

    fn alloc(&mut self, bytes: usize) -> u64 {
        let block = vec![0u64; bytes.div_ceil(8)].into_boxed_slice();
        let address = block.as_ptr() as u64;
        self.blocks.push(block);
        address
    }

    /// A handle to `payload` that no handle before it equals.
    fn handle(&mut self, payload: u64) -> (u64, u32) {
        self.generation += 1;
        let control = self.alloc(0x20);
        put(control + CONTROL_PAYLOAD, payload);
        put(control + CONTROL_GENERATION, self.generation);
        (control, self.generation)
    }

    fn put_handle(at: u64, handle: (u64, u32)) {
        put(at, handle.0);
        put(at + 8, handle.1);
    }

    fn get_handle(at: u64) -> (u64, u32) {
        (get(at), get(at + 8))
    }

    /// Makes every handle to what `handle` names stale.
    fn kill(handle: (u64, u32)) {
        if handle.0 != 0 {
            put(handle.0 + CONTROL_GENERATION, handle.1.wrapping_add(1));
        }
    }

    fn live(handle: (u64, u32)) -> bool {
        handle.0 != 0
            && get::<u32>(handle.0 + CONTROL_GENERATION) == handle.1
            && get::<u64>(handle.0 + CONTROL_PAYLOAD) != 0
    }

    /// The entry under `id` in the manager's table.
    pub fn entry(&self, id: u64) -> Option<u64> {
        let mut link: u64 = get(self.heads);
        while link != 0 {
            if get::<u64>(link) == id {
                return Some(link);
            }
            link = get::<u64>(link + ENTRY_NEXT) & !1;
        }
        None
    }

    /// Ids in the manager's table.
    pub fn ids(&self) -> Vec<u64> {
        let mut ids = Vec::new();
        let mut link: u64 = get(self.heads);
        while link != 0 {
            ids.push(get::<u64>(link));
            link = get::<u64>(link + ENTRY_NEXT) & !1;
        }
        ids.sort_unstable();
        ids
    }

    /// View slots some entry holds.
    pub fn slots_taken(&self) -> usize {
        self.views
            .iter()
            .filter(|&&view| Self::live(Self::get_handle(view + VIEW_ASSOCIATION)))
            .count()
    }

    /// The size of the view entry `id` holds.
    pub fn view_size(&self, id: u64) -> Option<(i32, i32)> {
        let view = self.view_of(self.entry(id)?)?;
        Some((get(view + VIEW_DIMENSIONS), get(view + VIEW_DIMENSIONS + 4)))
    }

    /// Whether the view entry `id` holds is open (drawn).
    pub fn view_open(&self, id: u64) -> Option<bool> {
        let view = self.view_of(self.entry(id)?)?;
        Some(get::<u64>(view + VIEW_FLAGS) & 1 == 0)
    }

    fn view_of(&self, entry: u64) -> Option<u64> {
        let index: i32 = get(entry + ENTRY_VIEW_INDEX);
        (get::<u8>(entry + ENTRY_READY) == 1)
            .then(|| self.views.get(index as usize).copied())
            .flatten()
    }

    /// `create_entry`: the next id from the manager's counter, and an entry
    /// that is not ready (and has no view index) until an update.
    fn create_entry(&mut self, mode: u32) -> u64 {
        let id = get::<u64>(self.manager + MANAGER_ID_COUNTER) + 1;
        put(self.manager + MANAGER_ID_COUNTER, id);
        let entry = match self.nodes.get(id as usize - 1) {
            Some(&entry) => entry,
            None => {
                let entry = self.alloc(ENTRY_BYTES);
                self.nodes.push(entry);
                entry
            }
        };
        unsafe { std::ptr::write_bytes(entry as *mut u8, 0, ENTRY_BYTES) };
        put(entry, id);
        put(entry + 16, id);
        put(entry + ENTRY_MODE, mode);
        // Whatever was in the memory: not a slot.
        put(entry + ENTRY_VIEW_INDEX, -1i32);
        put(entry + ENTRY_NEXT, get::<u64>(self.heads));
        put(self.heads, entry);
        put(
            self.manager + ENTRY_TABLE,
            get::<u32>(self.manager + ENTRY_TABLE) + 1,
        );
        id
    }

    /// One of the sim's own views (the engine drives its camera).
    pub fn sim_entry(&mut self) -> u64 {
        self.create_entry(0)
    }

    /// The sim's view-manager update, which the driver's step runs ahead
    /// of: brings up entries that are not ready, and gives every entry's
    /// view the main size when that changed.
    pub fn update(&mut self) {
        let mut link: u64 = get(self.heads);
        while link != 0 {
            let entry = link;
            link = get::<u64>(entry + ENTRY_NEXT) & !1;
            if get::<u8>(entry + ENTRY_READY) == 0 {
                if self.realizes {
                    self.realize(entry);
                }
            } else if self.resized
                && let Some(view) = self.view_of(entry)
            {
                self.size(view);
            }
        }
        self.resized = false;
    }

    fn size(&self, view: u64) {
        for pair in 0..3 {
            put(view + VIEW_DIMENSIONS + pair * 8, self.main_size.0);
            put(view + VIEW_DIMENSIONS + pair * 8 + 4, self.main_size.1);
        }
    }

    fn realize(&mut self, entry: u64) {
        let Some(slot) = self
            .views
            .iter()
            .position(|&view| !Self::live(Self::get_handle(view + VIEW_ASSOCIATION)))
        else {
            return;
        };
        let view = self.views[slot];
        let node = self.alloc(NODE_BYTES);
        let camera = self.alloc(CAMERA_BYTES);
        put(node + NODE_CAMERA, camera);
        put(node + NODE_POSITION, [10.0f64, 20.0, 30.0]);
        put(camera + CAMERA_TYPE, CAMERA_TYPE_VALUE);
        put(camera + CAMERA_NEAR, [0.5f32, 100_000.0, 150_000.0]);
        put(camera + CAMERA_TARGET, [10.0f64, 20.0, 130.0]);
        put(camera + CAMERA_UP, [0.0f64, 1.0, 0.0]);
        if get::<u32>(entry + ENTRY_MODE) != MODE_INDEPENDENT {
            self.sim_objects.extend([node, camera]);
        }
        let handle = self.handle(node);
        let owner = self.handle(entry);
        Self::put_handle(entry + ENTRY_NODE_HANDLE, handle);
        Self::put_handle(view + VIEW_NODE_HANDLE, handle);
        Self::put_handle(view + VIEW_ASSOCIATION, owner);
        put(view + VIEW_FLAGS, 0u64);
        if self.sizes_views {
            self.size(view);
        } else {
            unsafe { std::ptr::write_bytes((view + VIEW_DIMENSIONS) as *mut u8, 0, 24) };
        }
        put(entry + ENTRY_VIEW_INDEX, slot as i32);
        put(entry + ENTRY_READY, 1u8);
    }

    /// Frees view slot `view` for the next entry.
    fn release_view(view: u64) {
        Self::kill(Self::get_handle(view + VIEW_ASSOCIATION));
        Self::kill(Self::get_handle(view + VIEW_NODE_HANDLE));
    }

    /// The main window changed size.
    pub fn resize(&mut self, width: i32, height: i32) {
        self.main_size = (width, height);
        self.resized = true;
    }

    /// The scene is torn down (a flight reload) under a manager that stays:
    /// every camera node goes, the entries and their slots stay.
    pub fn unload_scene(&mut self) {
        for &view in &self.views {
            Self::kill(Self::get_handle(view + VIEW_NODE_HANDLE));
        }
    }

    /// The manager is destroyed and another built in the same memory, with
    /// `sim_entries` of the sim's own views, which it numbers from one.
    pub fn rebuild_manager(&mut self, sim_entries: usize) {
        for &view in &self.views {
            Self::release_view(view);
        }
        unsafe { std::ptr::write_bytes(self.manager as *mut u8, 0, MANAGER_BYTES) };
        put(self.heads, 0u64);
        put(self.manager + ENTRY_TABLE + 4, 1u32);
        put(self.manager + ENTRY_TABLE + 8, self.heads);
        for _ in 0..sim_entries {
            self.sim_entry();
        }
        self.update();
    }

    /// The sim takes the view of entry `id` away behind its back and gives
    /// the slot to a new entry of its own.
    pub fn reassign_view(&mut self, id: u64) -> u64 {
        if let Some(view) = self.entry(id).and_then(|entry| self.view_of(entry)) {
            Self::release_view(view);
        }
        let taker = self.sim_entry();
        self.update();
        taker
    }

    /// Another view manager, with nothing in it.
    pub fn other_manager(&mut self) -> u64 {
        let manager = self.alloc(MANAGER_BYTES);
        let heads = self.alloc(8);
        put(manager + ENTRY_TABLE + 4, 1u32);
        put(manager + ENTRY_TABLE + 8, heads);
        manager
    }

    /// Engine calls so far whose name starts with `what`.
    pub fn count(&self, what: &str) -> usize {
        self.calls.iter().filter(|c| c.starts_with(what)).count()
    }
}

impl Drop for World {
    fn drop(&mut self) {
        RENDERER.store(0, Ordering::Release);
        WORLD.store(std::ptr::null_mut(), Ordering::Release);
    }
}

extern "C" fn init(desc: *mut c_void) {
    let desc = desc as u64;
    put(desc, 0u8);
    put(desc + 0x20, 0u32);
    put(desc + 0x28, 0u32);
    put(desc + 0x2C, 1u8);
}

extern "C" fn create(manager: *mut c_void, desc: *mut c_void) -> u64 {
    let world = world();
    // Only the one manager is modelled; another gives no entry.
    if manager as u64 != world.manager {
        world.calls.push("create elsewhere".into());
        return 0;
    }
    let id = world.create_entry(get::<u32>(desc as u64 + 0x28));
    world.calls.push(format!("create {id}"));
    id
}

/// As the engine's: goes to the view at the entry's index without a look at
/// whether the entry is ready.
extern "C" fn activate(manager: *mut c_void, id: u64, open: i32) {
    let world = world();
    world
        .calls
        .push(format!("{} {id}", if open != 0 { "open" } else { "close" }));
    if manager as u64 != world.manager {
        return;
    }
    let Some(entry) = world.entry(id) else {
        return;
    };
    let Some(view) = world.view_of(entry) else {
        world
            .violations
            .push(format!("activate on entry {id}, which has no view"));
        return;
    };
    if get::<u32>(entry + ENTRY_MODE) != MODE_INDEPENDENT {
        world
            .violations
            .push(format!("activate on the sim's own entry {id}"));
    }
    let flags: u64 = get(view + VIEW_FLAGS);
    put(
        view + VIEW_FLAGS,
        if open != 0 { flags & !1 } else { flags | 1 },
    );
}

/// As the engine's: nothing without a renderer; releases the view at the
/// entry's index when the entry is ready, whoever holds that view now.
extern "C" fn erase(manager: *mut c_void, id: *mut c_void) {
    let world = world();
    let id = id as u64;
    world.calls.push(format!("erase {id}"));
    if manager as u64 != world.manager || RENDERER.load(Ordering::Acquire) == 0 {
        return;
    }
    let Some(entry) = world.entry(id) else {
        return;
    };
    if get::<u32>(entry + ENTRY_MODE) != MODE_INDEPENDENT {
        world
            .violations
            .push(format!("erased the sim's own entry {id}"));
    }
    if get::<u8>(entry + ENTRY_READY) != 0 {
        match world.view_of(entry) {
            Some(view) => {
                if World::get_handle(view + VIEW_NODE_HANDLE)
                    != World::get_handle(entry + ENTRY_NODE_HANDLE)
                {
                    world
                        .violations
                        .push(format!("erasing entry {id} released another entry's view"));
                }
                World::release_view(view);
            }
            None => world.violations.push(format!(
                "erased entry {id} with a view index outside the pool"
            )),
        }
    }
    // Unlink.
    let mut at = world.heads;
    loop {
        let link = get::<u64>(at) & !1;
        if link == 0 {
            break;
        }
        if link == entry {
            put(at, get::<u64>(entry + ENTRY_NEXT));
            break;
        }
        at = link + ENTRY_NEXT;
    }
    put(
        world.manager + ENTRY_TABLE,
        get::<u32>(world.manager + ENTRY_TABLE) - 1,
    );
}

/// The driver moved `object`: fine for its own camera, not for the sim's.
fn posed(object: *mut c_void) {
    let world = world();
    world.calls.push("pose".into());
    if world.sim_objects.contains(&(object as u64)) {
        world
            .violations
            .push("posed one of the sim's own cameras".into());
    }
}

/// `set_position`, `set_up` and `set_target`: three doubles into an object.
extern "C" fn set_vector(object: *mut c_void, _vector: *mut c_void) {
    posed(object);
}

extern "C" fn set_fov(camera: *mut c_void, _fov: f32) {
    posed(camera);
}

extern "C" fn update_view(_view: *mut c_void) {}

extern "C" fn refresh(view: *mut c_void) -> *mut c_void {
    (view as u64 + VIEW_OUTPUT) as *mut c_void
}
