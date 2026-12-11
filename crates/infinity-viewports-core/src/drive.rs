// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

use std::ffi::c_void;

use infinity_viewports_diag::{event, hot};
use infinity_viewports_protocol::{
    APPLIED_FOLLOW, APPLIED_MISSING, APPLIED_PLACED, CameraStatus, ECEF_MATCH_M, EcefMap,
    MOUNT_AIRCRAFT, NOSE_CREATING, NOSE_LIVE, NOSE_REACQUIRING, NOSE_STOPPED, fit_ecef,
    pose_populated,
};
use infinity_viewports_shim::{
    Faulted, engine_calls_poisoned, guarded_activate, guarded_call1, guarded_call1_ret,
    guarded_call2, guarded_call2_ret, guarded_read, guarded_set_fov, guarded_write,
};

use crate::contract::*;
use crate::control::Share;
use crate::mount::Mount;
use crate::pose::{self, Association, Basis, Station, ViewCand};

#[derive(Clone, Copy, PartialEq, Eq)]
enum PoseLock {
    Unknown,
    Locked,
    Unmatched,
}

type Call1 = extern "C" fn(*mut c_void);
type Call1Ret = extern "C" fn(*mut c_void) -> *mut c_void;
type Call2 = extern "C" fn(*mut c_void, *mut c_void);
type Call2Ret = extern "C" fn(*mut c_void, *mut c_void) -> u64;
type Activate = extern "C" fn(*mut c_void, u64, i32);
type SetFov = extern "C" fn(*mut c_void, f32);

struct Fns {
    init: Call1,
    activate: Activate,
    create: Call2Ret,
    erase: Call2,
    set_position: Call2,
    set_up: Call2,
    set_target: Call2,
    set_fov: SetFov,
    update_view: Call1,
    refresh: Call1Ret,
}

/// The entry this driver created, and what tells it from another entry
/// under the same id.
///
/// The id alone does not: a view manager numbers its entries from its own
/// counter ([`MANAGER_ID_COUNTER`]), so a manager built where a destroyed
/// one was (a flight reload) gives the same ids to the sim's own views.
/// Closing or erasing "our" id there would take one of those out.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Made {
    id: u64,
    /// The entry's node in the manager's table. A node stays where it is
    /// for as long as it is in the table.
    entry: u64,
}

/// A handle as the engine stores it: a control block and the generation the
/// holder expects of it. The pair is never reused, which makes it an
/// identity even after what it names is gone.
type Handle = (u64, u32);

/// The nose view's life. Nothing but [`Driver::release`] ends it: a view the
/// sim takes away (a flight reload, a renderer reset, a slot reshuffle) or a
/// step that fails goes to `Lost` and is recreated after a backoff, for as
/// long as the core is loaded.
#[derive(Clone, Copy)]
enum Phase {
    Create,
    Ready {
        made: Made,
        waits: u32,
    },
    Live(Live),
    /// Recreate at frame `at`.
    Lost {
        at: u64,
    },
    Stopped,
}

/// A view that is up, and everything it was made of when it came up.
#[derive(Clone, Copy)]
struct Live {
    made: Made,
    /// The camera node's handle as the entry held it then.
    handle: Handle,
    view: u64,
    node: u64,
    camera: u64,
    renderer: u64,
    /// The frame it came up on.
    since: u64,
    /// Consecutive frames the view failed its health check.
    suspect: u32,
}

/// How the camera was posed this update: an `APPLIED_*` for the host and
/// the words that go with it.
///
/// The camera's node is posed in world space every update and never moved
/// in the sim's scene graph, so `APPLIED_PARENTED` is not among them and
/// [`CameraStatus::parented`] stays 0.
struct Mounted {
    applied: u32,
    note: &'static str,
}

/// Differing fields the view dump lists ([`Driver::projection_dump`]) before
/// it only counts them. The two views differ in most of what they hold;
/// the dump is to look at, once per injection, and must not bury the log.
const DUMP_LINES: usize = 64;

/// What one update says about the manager that holds our entry
/// ([`Driver::owner_seen`]).
enum Owner {
    /// The update is its own.
    Here,
    /// The update is another manager's; ours may still be alive.
    Other,
    /// Ours is gone, and how that showed.
    Gone(&'static str),
}

/// What can be done about an entry this driver created ([`Driver::disposal`]).
enum Disposal {
    /// It is not in the manager's table any more: nothing to give back.
    Gone,
    /// It is in the table without a view: erasing only unlinks it.
    Erase,
    /// It is in the table and holds the view it was given: close the view,
    /// then erase.
    CloseAndErase,
    /// It is in the table, but the engine's close and erase would act on a
    /// view that is not provably this entry's.
    Leave(String),
}

/// Frames a live view may fail its health check before it counts as lost:
/// rides out a frame where the sim is part-way through changing its tables.
const SUSPECT_FRAMES: u32 = 3;
/// Backoff before recreating, doubling per consecutive failure (about half a
/// second up to ten at 60 fps).
const RETRY_FIRST: u64 = 30;
const RETRY_MAX: u64 = 600;
/// A view live this long clears the failure count.
const STABLE_FRAMES: u64 = 600;
/// Frames to wait for a created entry to come up before erasing it.
const READY_WAITS: u32 = 180;
/// Updates of other view managers, with none of the one that holds our
/// entry, before that one counts as destroyed (a flight reload), our entry
/// with it. Counted rather than timed: after a stall of any length (a
/// loading hitch, a debugger) another manager's update may be the first to
/// run, and a clock would call the owner gone while it is next in line.
const OWNER_MISSED_UPDATES: u32 = 120;
/// Entries this driver may leave in the sim's tables (ones it could not
/// prove safe to erase) before it stops making views. Each may hold one of
/// the sim's [`VIEW_SLOTS`] scene views, and the sim needs the rest.
const LEFT_BEHIND_LIMIT: u32 = 2;

pub struct Driver {
    base: usize,
    renderer_global: u32,
    fns: Fns,
    phase: Phase,
    /// Updates of the owning manager (or of any manager while none owns).
    frame: u64,
    /// The view manager our entry lives in; 0 while there is none.
    owner: u64,
    /// Other managers' updates since the owner's last one.
    owner_missed: u32,
    /// The owner's id counter when last read. It only ever grows in one
    /// manager, so a smaller value is another manager at the same address.
    /// `None` when the counter was not where the template says.
    owner_ids: Option<u64>,
    /// Entries left in the sim's tables ([`LEFT_BEHIND_LIMIT`]).
    left_behind: u32,
    /// Consecutive attempts that ended lost; drives the backoff.
    failures: u32,
    /// Views lost since injection, for the host.
    losses: u16,
    /// What the host is told while the view is not live.
    status_note: String,
    slot_noted: bool,
    waits_for_slot: u32,
    zero_ids: u32,
    sized: bool,
    refresh_noted: bool,
    proj_dumped: bool,
    ladder: [f32; 4],
    clip_logged: Option<(u32, u32, u32)>,
    /// The view's own near plane, from before any near was written, so a
    /// cleared setting gives it back.
    stock_near: Option<f32>,
    mount_note: Option<&'static str>,
    mount_diag_done: bool,
    pose_lock: PoseLock,
    ecef_map: Option<EcefMap>,
    published: Option<CameraStatus>,
    share: Share,
    air: Mount,
    pending_note: Option<String>,
    /// The near/far offsets are proved for this image
    /// ([`crate::discover::Resolved::clip_offsets_proved`]).
    clip_offsets_proved: bool,
    /// The clip planes were found implausible once (logged once).
    clip_refused: bool,
}

impl Driver {
    /// A driver that has made nothing yet. `share` is told so at once: the
    /// block may still hold what an earlier core left there.
    pub fn new(base: usize, resolved: &crate::discover::Resolved, share: Share) -> Driver {
        let mut driver = Driver {
            base,
            renderer_global: resolved.renderer_global,
            fns: Fns {
                init: fn_at(base, resolved.init),
                activate: fn_at(base, resolved.activate),
                create: fn_at(base, resolved.create),
                erase: fn_at(base, resolved.erase),
                set_position: fn_at(base, resolved.set_position),
                set_up: fn_at(base, resolved.set_up),
                set_target: fn_at(base, resolved.set_target),
                set_fov: fn_at(base, resolved.set_fov),
                update_view: fn_at(base, resolved.update_view),
                refresh: fn_at(base, resolved.refresh),
            },
            phase: Phase::Create,
            frame: 0,
            owner: 0,
            owner_missed: 0,
            owner_ids: None,
            left_behind: 0,
            failures: 0,
            losses: 0,
            status_note: "creating the nose view".into(),
            slot_noted: false,
            waits_for_slot: 0,
            zero_ids: 0,
            sized: false,
            refresh_noted: false,
            proj_dumped: false,
            ladder: [f32::NAN; 4],
            clip_logged: None,
            stock_near: None,
            mount_note: None,
            mount_diag_done: false,
            pose_lock: PoseLock::Unknown,
            ecef_map: None,
            published: None,
            share,
            air: Mount::default(),
            clip_offsets_proved: resolved.clip_offsets_proved,
            clip_refused: false,
            pending_note: None,
        };
        driver.publish_nose();
        driver
    }

    /// Gives the status block back, for a driver that is not going to run.
    pub fn into_share(self) -> Share {
        self.share
    }

    pub fn phase_name(&self) -> &'static str {
        match self.phase {
            Phase::Create => "create",
            Phase::Ready { .. } => "ready",
            Phase::Live { .. } => "live",
            Phase::Lost { .. } => "lost",
            Phase::Stopped => "stopped",
        }
    }

    fn nose_state(&self) -> u16 {
        match self.phase {
            Phase::Live { .. } => NOSE_LIVE,
            Phase::Stopped => NOSE_STOPPED,
            Phase::Lost { .. } => NOSE_REACQUIRING,
            Phase::Create | Phase::Ready { .. } if self.losses > 0 => NOSE_REACQUIRING,
            Phase::Create | Phase::Ready { .. } => NOSE_CREATING,
        }
    }

    pub fn take_note(&mut self) -> Option<String> {
        self.pending_note.take()
    }

    /// Gives the nose view back to the sim: closes and erases the entry this
    /// driver created, so an unload leaves no extra view rendering (and no
    /// slot taken) behind it. Must run where `step` runs, on the sim's
    /// view-manager update. False when this update is another manager's and
    /// ours is still alive: call again on the next one. Idempotent. `why`
    /// is the status note the stopped driver leaves for the host.
    pub fn release(&mut self, manager: *mut c_void, why: &str) -> bool {
        let Some((made, handle)) = self.made() else {
            self.stop(why);
            return true;
        };
        if manager.is_null() {
            return false;
        }
        match self.owner_seen(manager as u64) {
            Owner::Other => return false,
            // Our manager is gone, and the entry with it.
            Owner::Gone(_) => {}
            Owner::Here => self.give_back(manager, made, handle),
        }
        self.stop(why);
        true
    }

    fn stop(&mut self, why: &str) {
        self.phase = Phase::Stopped;
        self.owner = 0;
        self.status_note = why.into();
        self.publish_nose();
    }

    /// The entry in the sim right now, and the node handle it went live
    /// with.
    fn made(&self) -> Option<(Made, Option<Handle>)> {
        match self.phase {
            Phase::Ready { made, .. } => Some((made, None)),
            Phase::Live(live) => Some((live.made, Some(live.handle))),
            Phase::Create | Phase::Lost { .. } | Phase::Stopped => None,
        }
    }

    /// Reads one update for news of the manager that holds our entry.
    fn owner_seen(&mut self, manager: u64) -> Owner {
        if manager != self.owner {
            self.owner_missed += 1;
            return if self.owner_missed < OWNER_MISSED_UPDATES {
                Owner::Other
            } else {
                Owner::Gone("the view manager holding it went away")
            };
        }
        self.owner_missed = 0;
        let Some(before) = self.owner_ids else {
            return Owner::Here;
        };
        match read_u64(manager + MANAGER_ID_COUNTER) {
            Ok(ids) if ids < before => {
                Owner::Gone("the view manager was rebuilt where the old one was")
            }
            Ok(ids) => {
                self.owner_ids = Some(ids);
                Owner::Here
            }
            // Cannot tell; the step's own reads say more.
            Err(_) => Owner::Here,
        }
    }

    /// Works out, from reads alone, what may be asked of the engine about
    /// `made`.
    ///
    /// `activate_entry` and `erase_entry` take `(manager, id)` and trust
    /// the entry they find. Both go to the view at the entry's slot index:
    /// the first without checking that the entry is ready (the index means
    /// nothing before then), neither checking that the slot is still that
    /// entry's. Asked about an entry in the wrong state they close or
    /// release some other view, so the checks are made here.
    fn disposal(
        &self,
        manager: u64,
        made: Made,
        handle: Option<Handle>,
    ) -> Result<Disposal, String> {
        // Without a renderer both engine functions return at once and the
        // entry stays.
        let Some(renderer) = read_global(self.base, self.renderer_global)? else {
            return Ok(Disposal::Leave("there is no renderer".into()));
        };
        let entry = made.entry;
        // Not in the table, or its id now names an entry that is not ours
        // (so ours is not in the table).
        if find_entry(manager, made.id)? != Some(entry)
            || read_u32(entry + ENTRY_MODE)? != MODE_INDEPENDENT
        {
            return Ok(Disposal::Gone);
        }
        match read_u8(entry + ENTRY_READY)? {
            0 => return Ok(Disposal::Erase),
            1 => {}
            other => return Ok(Disposal::Leave(format!("its ready byte is {other}"))),
        }
        let index = read_i32(entry + ENTRY_VIEW_INDEX)?;
        if !(0..VIEW_SLOTS as i32).contains(&index) {
            return Ok(Disposal::Leave(format!(
                "its view index {index} is outside the pool"
            )));
        }
        let array = read_u64(renderer + RENDERER_VIEW_ARRAY)?;
        let view = read_u64(array + index as u64 * 8)?;
        let node = read_handle(entry + ENTRY_NODE_HANDLE)?;
        if handle.is_some_and(|live| live != node) {
            return Ok(Disposal::Leave(
                "it holds another camera node than it went live with".into(),
            ));
        }
        // Compared as stored, not resolved: after a flight reload the node
        // is gone, but the slot keeps the same (dead) handle until it is
        // given to another entry.
        if node.0 == 0 || read_handle(view + VIEW_NODE_HANDLE)? != node {
            return Ok(Disposal::Leave(format!(
                "view slot {index} does not hold its camera node"
            )));
        }
        Ok(Disposal::CloseAndErase)
    }

    /// Closes and erases `made` as far as that is provably safe
    /// ([`disposal`](Self::disposal)). An entry it cannot erase is left in
    /// the sim's table and counted.
    fn give_back(&mut self, manager: *mut c_void, made: Made, handle: Option<Handle>) {
        let id = made.id;
        // After a faulted engine call nothing more is asked of the engine.
        let disposal = if engine_calls_poisoned() {
            Ok(Disposal::Leave(
                "engine calls are stopped after a fault".into(),
            ))
        } else {
            self.disposal(manager as u64, made, handle)
        };
        let kept = match disposal {
            Ok(Disposal::Gone) => return,
            Ok(Disposal::Erase) => self.erase(manager, id, false).err(),
            Ok(Disposal::CloseAndErase) => self.erase(manager, id, true).err(),
            Ok(Disposal::Leave(why)) => Some(why),
            Err(err) => Some(format!("it could not be examined ({err})")),
        };
        match kept {
            None => self.note(format!("nose view {id:#x} erased")),
            Some(why) => {
                self.left_behind += 1;
                self.note(format!("entry {id:#x} left in the sim's table: {why}"));
            }
        }
    }

    /// Asks the engine to erase entry `id`, closing its view first when it
    /// has one, and checks that the entry went.
    fn erase(&mut self, manager: *mut c_void, id: u64, close: bool) -> Result<(), String> {
        if close {
            calling_rare("activate(close)", manager as u64, id);
            unsafe {
                guarded_activate(self.fns.activate, manager, id, false)
                    .map_err(fault("activate(close) on erase"))?
            };
        }
        calling_rare("erase_entry", manager as u64, id);
        unsafe {
            guarded_call2(self.fns.erase, manager, id as usize as *mut c_void)
                .map_err(fault("erase_entry"))?
        };
        match find_entry(manager as u64, id)? {
            None => Ok(()),
            Some(_) => Err("the engine kept it".into()),
        }
    }

    pub fn step(&mut self, manager: *mut c_void) -> Result<(), String> {
        if matches!(self.phase, Phase::Stopped) || manager.is_null() {
            return Ok(());
        }
        if engine_calls_poisoned() {
            self.stop_on_fault();
            return Err("engine call faulted".into());
        }
        if self.owner != 0 {
            match self.owner_seen(manager as u64) {
                Owner::Here => {}
                // Another manager instance's update; ours runs too.
                Owner::Other => return Ok(()),
                // Destroyed, and our entry with it: nothing is left to
                // erase.
                Owner::Gone(why) => {
                    self.lost(None, why);
                    self.publish_nose();
                    return Ok(());
                }
            }
        }
        self.frame += 1;
        let result = match self.phase {
            Phase::Create => self.try_create(manager),
            Phase::Ready { made, waits } => self.try_ready(manager, made, waits),
            Phase::Live(live) => self.track(manager, live),
            Phase::Lost { at } => {
                if self.frame >= at {
                    self.phase = Phase::Create;
                    self.status_note = "recreating the nose view".into();
                }
                Ok(())
            }
            Phase::Stopped => Ok(()),
        };
        if let Err(err) = &result {
            let err = err.clone();
            self.lost(Some(manager), &err);
        }
        self.publish_nose();
        result
    }

    /// An engine call faulted (in this step or an earlier one): the
    /// engine's state is unknown, so this driver makes no further calls at
    /// all, not even the close and erase a lost view would get. The manager
    /// reads the note and leaves this sim alone.
    fn stop_on_fault(&mut self) {
        let detail = infinity_viewports_shim::last_fault()
            .map(|f| f.to_string())
            .unwrap_or_default();
        self.note(format!(
            "an engine call faulted ({detail}); the nose view is stopped for this sim session"
        ));
        self.stop(&format!("{ENGINE_FAULT_NOTE} {detail}"));
    }

    /// The view is gone or failed: give back what is left of it (when
    /// `manager` still holds it) and schedule a fresh one.
    fn lost(&mut self, manager: Option<*mut c_void>, why: &str) {
        if let (Some(manager), Some((made, handle))) = (manager, self.made())
            && manager as u64 == self.owner
        {
            self.give_back(manager, made, handle);
        }
        self.failures = self.failures.saturating_add(1);
        self.losses = self.losses.saturating_add(1);
        self.owner = 0;
        self.reset_view_state();
        if engine_calls_poisoned() {
            // The fault says more than the entry it made us leave behind.
            self.stop_on_fault();
            return;
        }
        if self.left_behind >= LEFT_BEHIND_LIMIT {
            let left = self.left_behind;
            self.note(format!(
                "nose view lost: {why}; {left} entries could not be given back, so no more are made in this sim session"
            ));
            self.stop(&format!(
                "{DISABLED_NOTE} {left} nose views could not be given back to the sim"
            ));
            return;
        }
        let delay = retry_delay(self.failures);
        self.phase = Phase::Lost {
            at: self.frame + delay,
        };
        self.status_note = format!("nose view lost ({why}); reacquiring");
        self.note(format!(
            "nose view lost: {why}; recreating in {delay} frames (attempt {})",
            self.failures
        ));
    }

    /// Forgets everything that belonged to the old view.
    fn reset_view_state(&mut self) {
        self.waits_for_slot = 0;
        self.zero_ids = 0;
        self.slot_noted = false;
        self.sized = false;
        self.refresh_noted = false;
        self.ladder = [f32::NAN; 4];
        self.clip_logged = None;
        self.stock_near = None;
        self.mount_note = None;
        self.mount_diag_done = false;
        self.air = Mount::default();
        self.published = None;
    }

    /// Tells the host the view's state when it changes. While live,
    /// [`publish_status`](Self::publish_status) carries it with the pose.
    fn publish_nose(&mut self) {
        let nose = self.nose_state();
        let mut status = self.published.unwrap_or_else(CameraStatus::empty);
        status.nose = nose;
        status.nose_losses = self.losses;
        if nose != NOSE_LIVE {
            status.applied = APPLIED_MISSING;
            status.set_note(&self.status_note);
        }
        if self
            .published
            .as_ref()
            .is_some_and(|prev| status_same(prev, &status))
        {
            return;
        }
        self.share.publish(status);
        self.published = Some(status);
    }

    fn try_create(&mut self, manager: *mut c_void) -> Result<(), String> {
        let Some(renderer) = read_global(self.base, self.renderer_global)? else {
            return Ok(());
        };
        if free_count(renderer)? == 0 {
            // The sim's own views hold every slot: one frees up eventually,
            // so keep waiting rather than give up.
            self.waits_for_slot += 1;
            if self.waits_for_slot > 300 && !self.slot_noted {
                self.slot_noted = true;
                self.status_note = "waiting for the sim to free a scene-view slot".into();
                self.note("every scene-view slot is taken; waiting for one".into());
            }
            return Ok(());
        }
        #[repr(C, align(16))]
        struct Desc([u8; 256]);
        let mut desc = Desc([0u8; 256]);
        calling_rare("initialize_descriptor", 0, 0);
        unsafe {
            guarded_call1(self.fns.init, desc.0.as_mut_ptr().cast())
                .map_err(fault("initialize_descriptor"))?
        };
        desc.0[40] = MODE_INDEPENDENT as u8;
        desc.0[44] = 1;
        calling_rare("create_entry", manager as u64, 0);
        let id = unsafe {
            guarded_call2_ret(self.fns.create, manager, desc.0.as_mut_ptr().cast())
                .map_err(fault("create_entry"))?
        };
        if id == 0 {
            self.zero_ids += 1;
            if self.zero_ids > 30 {
                return Err("create_entry returned no id".into());
            }
            return Ok(());
        }
        let manager = manager as u64;
        let Ok(Some(entry)) = find_entry(manager, id) else {
            // The entry just made is not where the table is recorded to
            // be, so it cannot be followed. It is erased at once, while
            // the id is certain to be the one the engine just issued, and
            // no more are made.
            calling_rare("erase_entry", manager, id);
            let erased = unsafe {
                guarded_call2(
                    self.fns.erase,
                    manager as *mut c_void,
                    id as usize as *mut c_void,
                )
            };
            self.note(format!(
                "created entry {id:#x} but it is not in the manager's table as recorded; the manager layout changed, stopping (erase {})",
                if erased.is_ok() { "asked" } else { "faulted" }
            ));
            self.stop(&format!(
                "{DISABLED_NOTE} the view manager layout changed in this sim build"
            ));
            return Ok(());
        };
        self.note(format!("created entry {id:#x}"));
        self.owner = manager;
        self.owner_missed = 0;
        // The counter the id came from reads the id just issued, or it is
        // not where the template says and is not used.
        self.owner_ids = read_u64(manager + MANAGER_ID_COUNTER)
            .ok()
            .filter(|&ids| ids == id);
        if self.owner_ids.is_none() {
            self.note(
                "the manager's id counter does not read the id just issued; a manager rebuilt in place is told apart by the entry alone"
                    .into(),
            );
        }
        self.phase = Phase::Ready {
            made: Made { id, entry },
            waits: 0,
        };
        Ok(())
    }

    fn try_ready(&mut self, manager: *mut c_void, made: Made, waits: u32) -> Result<(), String> {
        let Made { id, entry } = made;
        if waits > READY_WAITS {
            // `lost` gives it back.
            return Err(format!("entry {id:#x} never became ready"));
        }
        if find_entry(manager as u64, id)? != Some(entry) {
            return Err(format!("entry {id:#x} is no longer in the table"));
        }
        let ready = read_u8(entry + ENTRY_READY)?;
        if ready == 0 {
            self.phase = Phase::Ready {
                made,
                waits: waits + 1,
            };
            return Ok(());
        }
        if ready != 1 {
            return Err(format!("entry {id:#x} ready byte is {ready}"));
        }
        let mode = read_u32(entry + ENTRY_MODE)?;
        if mode != MODE_INDEPENDENT {
            return Err(format!(
                "entry {id:#x} mode is {mode}, want {MODE_INDEPENDENT}"
            ));
        }
        let index = read_i32(entry + ENTRY_VIEW_INDEX)?;
        if !(0..VIEW_SLOTS as i32).contains(&index) {
            return Err(format!(
                "entry {id:#x} view index {index} is outside the pool"
            ));
        }
        let Some(renderer) = read_global(self.base, self.renderer_global)? else {
            self.phase = Phase::Ready {
                made,
                waits: waits + 1,
            };
            return Ok(());
        };
        let array = read_u64(renderer + RENDERER_VIEW_ARRAY)?;
        let view = read_u64(array + index as u64 * 8)?;
        let node = resolve_handle(entry + ENTRY_NODE_HANDLE)?;
        let view_node = resolve_handle(view + VIEW_NODE_HANDLE)?;
        if node == 0 || node != view_node {
            self.phase = Phase::Ready {
                made,
                waits: waits + 1,
            };
            return Ok(());
        }
        let camera = read_u64(node + NODE_CAMERA)?;
        let kind = read_u16(camera + CAMERA_TYPE)?;
        if kind != CAMERA_TYPE_VALUE {
            self.phase = Phase::Ready {
                made,
                waits: waits + 1,
            };
            return Ok(());
        }

        // The entry is ready, its index is in the pool and its view holds
        // its camera node: what `activate_entry` assumes without checking.
        calling_rare("activate(close)", manager as u64, id);
        unsafe {
            guarded_activate(self.fns.activate, manager, id, false)
                .map_err(fault("activate(close)"))?
        };
        let flags = read_u64(view + VIEW_FLAGS)?;
        if flags & 1 == 0 {
            self.phase = Phase::Ready {
                made,
                waits: waits + 1,
            };
            return Ok(());
        }
        if !self.sized {
            // The dimensions offset is not searched: on a layout that moved,
            // the 24 bytes written here would land in live fields. A real
            // view holds three plausible sizes there; anything else stops
            // the driver rather than corrupt the view.
            let dims = read_size_pairs(view + VIEW_DIMENSIONS)?;
            if !dims.iter().all(|&(w, h)| plausible_size(w, h)) {
                self.note(format!(
                    "view {view:#x}: sizes at +{VIEW_DIMENSIONS:#x} read {dims:?}; the view layout changed, not writing"
                ));
                // Not left behind: a stopped core is taken out and another
                // injected, and each would leave one more.
                self.give_back(manager, made, None);
                self.stop(&format!(
                    "{DISABLED_NOTE} the view layout changed in this sim build"
                ));
                return Ok(());
            }
            write_nose_size(view)?;
            let control = self.share.read();
            self.sync_camera_clip(renderer, view, camera, control.near_m, control.far_m)?;
            calling_rare("update_view", view, id);
            unsafe {
                guarded_call1(self.fns.update_view, view as *mut c_void)
                    .map_err(fault("update_view"))?
            };
            calling_rare("refresh_output", view, id);
            let produced = unsafe {
                guarded_call1_ret(self.fns.refresh, view as *mut c_void)
                    .map_err(fault("refresh_output"))?
            };
            if produced as u64 != view + VIEW_OUTPUT {
                self.phase = Phase::Ready {
                    made,
                    waits: waits + 1,
                };
                if !self.refresh_noted {
                    self.refresh_noted = true;
                    self.note(format!(
                        "refresh_output returned {produced:?}, want view+{VIEW_OUTPUT}; retrying"
                    ));
                }
                return Ok(());
            }
            self.sized = true;
        }
        self.apply_pose(view, node, camera)?;
        // Read before the view opens: an entry that cannot be told from
        // another later is not driven.
        let handle = read_handle(entry + ENTRY_NODE_HANDLE)?;
        calling_rare("activate(open)", manager as u64, id);
        unsafe {
            guarded_activate(self.fns.activate, manager, id, true)
                .map_err(fault("activate(open)"))?
        };
        self.note(format!("nose view live id={id:#x} view={view:#x} camera={camera:#x} size {NOSE_WIDTH}x{NOSE_HEIGHT}"));
        if self.failures > 0 {
            self.note(format!(
                "nose view reacquired ({} lost since injection)",
                self.losses
            ));
        }
        self.phase = Phase::Live(Live {
            made,
            handle,
            view,
            node,
            camera,
            renderer,
            since: self.frame,
            suspect: 0,
        });
        Ok(())
    }

    fn track(&mut self, manager: *mut c_void, live: Live) -> Result<(), String> {
        let health = still_ours(self.base, self.renderer_global, manager as u64, &live);
        let suspect = match health {
            Ok(()) => 0,
            Err(why) if live.suspect + 1 >= SUSPECT_FRAMES => return Err(why),
            Err(_) => live.suspect + 1,
        };
        self.phase = Phase::Live(Live { suspect, ..live });
        let Live {
            view,
            node,
            camera,
            since,
            ..
        } = live;
        if suspect != 0 {
            // Not posed while in doubt: the node may already be freed.
            return Ok(());
        }
        if self.failures > 0 && self.frame.saturating_sub(since) > STABLE_FRAMES {
            self.failures = 0;
        }
        // Both through `note`: they are added to what this update already
        // has to say, and neither is dropped for the other.
        if !self.proj_dumped {
            self.proj_dumped = true;
            let dump = self.projection_dump(view, camera);
            self.note(dump);
        }
        if let Ok(cur) = read_ladder(view) {
            if cur
                .iter()
                .zip(self.ladder)
                .any(|(a, b)| a.to_bits() != b.to_bits())
            {
                self.ladder = cur;
                self.note(format!(
                    "view+0x460 ladder: {:.2} {:.2} {:.2} {:.2}",
                    cur[0], cur[1], cur[2], cur[3]
                ));
            }
        }
        self.apply_pose(view, node, camera)
    }

    /// The nose view beside the pilot's, field by field: what to look at
    /// when the picture's projection is off. Made once per injection, for
    /// the first view that comes up; at most [`DUMP_LINES`] fields.
    fn projection_dump(&self, our_view: u64, nose_camera: u64) -> String {
        let Some(renderer) = read_global(self.base, self.renderer_global).ok().flatten() else {
            return "view dump: no renderer".into();
        };
        let Some((pilot_view, pilot_camera)) = pilot_pick(renderer, our_view).ok().flatten() else {
            return format!("view dump: no pilot view resolved (nose view {our_view:#x})");
        };
        let nfov = read_f32(nose_camera + CAMERA_FOV).unwrap_or(f32::NAN);
        let pfov = read_f32(pilot_camera + CAMERA_FOV).unwrap_or(f32::NAN);
        let nclip = read_clip(nose_camera).unwrap_or([f32::NAN; 3]);
        let pclip = read_clip(pilot_camera).unwrap_or([f32::NAN; 3]);
        let mut lines = vec![
            format!("view dump  nose view {our_view:#x}  vs  pilot view {pilot_view:#x}"),
            format!("  cam FOV  nose {nfov:.5} | pilot {pfov:.5}  (anchor)"),
            format!(
                "  cam clip near/far/default  nose {:.3}/{:.3}/{:.3} | pilot {:.3}/{:.3}/{:.3}",
                nclip[0], nclip[1], nclip[2], pclip[0], pclip[1], pclip[2]
            ),
            "  differing plausible f32 (off: nose | pilot ; also as f64):".into(),
        ];
        lines.extend(first_lines(
            diff_plausible_f32(our_view, pilot_view, 0x00, 0x600),
            DUMP_LINES,
        ));
        lines.join("\n")
    }

    fn apply_pose(&mut self, our_view: u64, node: u64, camera: u64) -> Result<(), String> {
        let Some(renderer) = read_global(self.base, self.renderer_global)? else {
            return Ok(());
        };
        let Some((pilot_node, eye, look_at, look_up)) = pilot_pose(renderer, our_view)? else {
            return Ok(());
        };
        let node = if node != 0 {
            node
        } else {
            resolve_handle(our_view + VIEW_NODE_HANDLE)?
        };
        if node == 0 {
            return Ok(());
        }
        let control = self.share.read();
        let on_aircraft = control.mount == MOUNT_AIRCRAFT;
        let sim = if on_aircraft {
            self.sim_basis(eye)
        } else {
            None
        };
        // The aircraft model's transform, read in this update: the camera
        // moves with the drawn aircraft. The SimConnect pose arrives on the
        // manager's clock and lags the frame by a varying amount, which
        // shows as the nose jittering in the picture; it only checks the
        // model transform, and stands in when there is none.
        let frame = if on_aircraft {
            self.air.frame_basis(pilot_node, sim)
        } else {
            None
        };
        if on_aircraft && frame.is_none() {
            if !self.mount_diag_done {
                self.mount_diag_done = true;
                let diag = self.air.diagnose(pilot_node);
                self.note(diag);
            }
        } else {
            self.mount_diag_done = false;
        }
        let (basis, mounted) = if !on_aircraft {
            (
                pose::basis_from_look(eye, look_at, look_up),
                Mounted {
                    applied: APPLIED_FOLLOW,
                    note: "following the pilot view",
                },
            )
        } else if let Some(f) = frame {
            // The drawn airframe wins over the sim datum. The datum arrives
            // late and sometimes not at all; following it is what leaves the
            // camera behind the aircraft or a few dozen metres off the station.
            let note = match sim {
                Some(s) if !pose::bases_agree(&f, &s) => "on the aircraft model; sim pose lagged",
                Some(_) => "on the aircraft model, same frame",
                None => "on the aircraft model",
            };
            (
                Some(f),
                Mounted {
                    applied: APPLIED_PLACED,
                    note,
                },
            )
        } else if let Some(s) = sim {
            (
                Some(s),
                Mounted {
                    applied: APPLIED_PLACED,
                    note: "on the sim pose (no model transform; lags the frame)",
                },
            )
        } else {
            (
                None,
                Mounted {
                    applied: APPLIED_MISSING,
                    note: "no aircraft pose; camera held",
                },
            )
        };
        let on_body = on_aircraft && basis.is_some();
        let mut origin = eye;
        if let Some(basis) = basis {
            let aim = if control.aim_m > 0.0 {
                control.aim_m as f64
            } else if on_body {
                10_000.0
            } else {
                look_length(eye, look_at)
            };
            if let Some((position, target, up)) = pose::place(
                basis,
                Station {
                    right_m: control.right_m as f64,
                    up_m: control.up_m as f64,
                    forward_m: control.forward_m as f64,
                    yaw_deg: control.yaw_deg as f64,
                    pitch_deg: control.pitch_deg as f64,
                    roll_deg: control.roll_deg as f64,
                    aim_m: aim,
                },
            ) {
                origin = position;
                unsafe {
                    calling("set_position", node);
                    guarded_call2(
                        self.fns.set_position,
                        node as *mut c_void,
                        position.as_ptr() as *mut c_void,
                    )
                    .map_err(fault("set_position"))?;
                    calling("set_up", camera);
                    guarded_call2(
                        self.fns.set_up,
                        camera as *mut c_void,
                        up.as_ptr() as *mut c_void,
                    )
                    .map_err(fault("set_up"))?;
                    calling("set_target", camera);
                    guarded_call2(
                        self.fns.set_target,
                        camera as *mut c_void,
                        target.as_ptr() as *mut c_void,
                    )
                    .map_err(fault("set_target"))?;
                }
            }
        }
        calling("set_fov", camera);
        unsafe {
            guarded_set_fov(
                self.fns.set_fov,
                camera as *mut c_void,
                pose::fov_radians(control.fov_deg),
            )
            .map_err(fault("set_fov"))?;
        }
        let (near, far) =
            self.sync_camera_clip(renderer, our_view, camera, control.near_m, control.far_m)?;
        calling("update_view", our_view);
        unsafe {
            guarded_call1(self.fns.update_view, our_view as *mut c_void)
                .map_err(fault("update_view"))?
        };
        self.publish_status(&mounted, control.fov_deg, near, far, origin);
        Ok(())
    }

    fn sim_basis(&mut self, eye: [f64; 3]) -> Option<Basis> {
        let pose = self.share.read_pose();
        if !pose_populated(&pose) {
            return None;
        }
        let fit = fit_ecef(pose.origin, eye)?;
        let cached_ok = self.ecef_map.is_some_and(|map| {
            let d = dist3(map.apply(pose.origin), eye);
            d <= ECEF_MATCH_M
        });
        let fresh_map = fit.residual_m <= ECEF_MATCH_M && fit.separated;
        let previous = self.ecef_map;
        if fresh_map {
            self.ecef_map = Some(fit.map);
        } else if !cached_ok {
            if self.pose_lock != PoseLock::Unmatched {
                self.pose_lock = PoseLock::Unmatched;
                self.ecef_map = None;
                if fit.residual_m <= ECEF_MATCH_M {
                    self.note(
                        "sim pose ambiguous; the eye is too close to an ECEF axis to pick the frame"
                            .into(),
                    );
                } else {
                    self.note(format!(
                        "sim pose unmatched, best {:.0} m from the eye",
                        fit.residual_m
                    ));
                }
            }
            return None;
        }
        let map = self.ecef_map?;
        let basis = Basis {
            origin: map.apply(pose.origin),
            right: map.apply(pose.right),
            up: map.apply(pose.up),
            forward: map.apply(pose.forward),
        };
        if dist3(basis.origin, eye) > ECEF_MATCH_M || !pose::basis_usable(&basis) {
            if self.pose_lock != PoseLock::Unmatched {
                self.note(format!(
                    "sim pose rejected, {:.0} m from the eye",
                    dist3(basis.origin, eye)
                ));
            }
            self.ecef_map = None;
            self.pose_lock = PoseLock::Unmatched;
            return None;
        }
        if fresh_map && (self.pose_lock != PoseLock::Locked || previous != Some(fit.map)) {
            self.pose_lock = PoseLock::Locked;
            self.note(format!(
                "sim pose locked, {:.1} m from the eye, axes {}",
                fit.residual_m,
                axes_label(fit.map)
            ));
        }
        Some(basis)
    }

    fn publish_status(
        &mut self,
        mounted: &Mounted,
        fov: f32,
        near: f32,
        far: f32,
        origin: [f64; 3],
    ) {
        if self.mount_note != Some(mounted.note) {
            self.mount_note = Some(mounted.note);
            self.note(format!("camera mount: {}", mounted.note));
        }
        let mut status = CameraStatus::empty();
        status.applied = mounted.applied;
        status.fov_deg = fov;
        status.near_m = near;
        status.far_m = far;
        status.origin = origin;
        status.set_note(mounted.note);
        status.nose = self.nose_state();
        status.nose_losses = self.losses;
        if self
            .published
            .as_ref()
            .is_some_and(|prev| status_same(prev, &status))
        {
            return;
        }
        self.share.publish(status);
        self.published = Some(status);
    }

    fn sync_camera_clip(
        &mut self,
        renderer: u64,
        our_view: u64,
        camera: u64,
        near_m: f32,
        far_m: f32,
    ) -> Result<(f32, f32), String> {
        let nose = read_clip(camera)?;
        // Write the planes only where the offsets are proved for this build
        // and the camera holds plausible planes there now: anything else
        // means the layout moved, and the write would corrupt it.
        if !self.clip_offsets_proved || !plausible_clip(nose) {
            if !self.clip_refused {
                self.clip_refused = true;
                self.note(format!(
                    "camera clip planes left alone (offsets proved: {}, read {nose:?})",
                    self.clip_offsets_proved
                ));
            }
            return Ok((nose[0], nose[1]));
        }
        let (want_far, want_default, manual) = if far_m > 0.0 {
            (far_m, far_m, true)
        } else if let Some((_, pilot_camera)) = pilot_pick(renderer, our_view)? {
            let pilot = read_clip(pilot_camera)?;
            if plausible_clip(pilot) {
                (pilot[1], pilot[2], false)
            } else {
                (nose[1], nose[2], false)
            }
        } else {
            (nose[1], nose[2], false)
        };
        let stock_near = *self.stock_near.get_or_insert(nose[0]);
        let want_near = if near_m > 0.0 { near_m } else { stock_near };
        if !plausible_clip([want_near, want_far, want_default]) {
            return Ok((nose[0], nose[1]));
        }
        if want_near.to_bits() != nose[0].to_bits() {
            write_camera_near(camera, want_near)?;
        }
        if want_far.to_bits() != nose[1].to_bits() || want_default.to_bits() != nose[2].to_bits() {
            write_camera_far(camera, want_far, want_default)?;
        }
        let key = (
            want_near.to_bits(),
            want_far.to_bits(),
            want_default.to_bits(),
        );
        if self.clip_logged != Some(key) {
            self.clip_logged = Some(key);
            let far_same = want_far.to_bits() == nose[1].to_bits()
                && want_default.to_bits() == nose[2].to_bits();
            let why = if manual {
                "manual far"
            } else if near_m > 0.0 && want_near.to_bits() != nose[0].to_bits() && far_same {
                "wrote near"
            } else if far_same {
                "already matched"
            } else {
                "wrote pilot far"
            };
            self.note(format!(
                "camera clip near/cull/default {want_near:.3}/{want_far:.3}/{want_default:.3} ({why})"
            ));
        }
        Ok((want_near, want_far))
    }

    fn note(&mut self, line: String) {
        self.pending_note = Some(match self.pending_note.take() {
            Some(prev) => format!("{prev}\n{line}"),
            None => line,
        });
    }
}

fn plausible_clip(c: [f32; 3]) -> bool {
    c[0].is_finite()
        && c[1].is_finite()
        && c[2].is_finite()
        && c[0] > 0.0
        && c[2] > c[0]
        && (c[1] < 0.0 || c[1] > c[0])
}

fn read_clip(camera: u64) -> Result<[f32; 3], String> {
    Ok([
        read_f32(camera + CAMERA_NEAR)?,
        read_f32(camera + CAMERA_FAR)?,
        read_f32(camera + CAMERA_DEFAULT_FAR)?,
    ])
}

fn write_camera_near(camera: u64, near: f32) -> Result<(), String> {
    let bytes = near.to_le_bytes();
    unsafe {
        guarded_write((camera + CAMERA_NEAR) as *mut u8, &bytes)
            .map_err(fault("write camera near"))?
    };
    Ok(())
}

fn write_camera_far(camera: u64, far: f32, default_far: f32) -> Result<(), String> {
    let mut bytes = [0u8; 8];
    bytes[..4].copy_from_slice(&far.to_le_bytes());
    bytes[4..].copy_from_slice(&default_far.to_le_bytes());
    unsafe {
        guarded_write((camera + CAMERA_FAR) as *mut u8, &bytes)
            .map_err(fault("write camera far"))?
    };
    Ok(())
}

fn write_nose_size(view: u64) -> Result<(), String> {
    let mut bytes = [0u8; 24];
    for pair in 0..3 {
        bytes[pair * 8..pair * 8 + 4].copy_from_slice(&NOSE_WIDTH.to_le_bytes());
        bytes[pair * 8 + 4..pair * 8 + 8].copy_from_slice(&NOSE_HEIGHT.to_le_bytes());
    }
    unsafe {
        guarded_write((view + VIEW_DIMENSIONS) as *mut u8, &bytes)
            .map_err(fault("write dimensions"))?
    };
    Ok(())
}

fn axes_label(map: EcefMap) -> String {
    let one = |i: usize| format!("{}{}", map.axis[i], if map.sign[i] < 0 { '-' } else { '+' });
    format!("{} {} {}", one(0), one(1), one(2))
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d0 = a[0] - b[0];
    let d1 = a[1] - b[1];
    let d2 = a[2] - b[2];
    (d0 * d0 + d1 * d1 + d2 * d2).sqrt()
}

fn look_length(eye: [f64; 3], look_at: [f64; 3]) -> f64 {
    let d = [
        look_at[0] - eye[0],
        look_at[1] - eye[1],
        look_at[2] - eye[2],
    ];
    let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
    if len.is_finite() && len >= 1.0 {
        len
    } else {
        1.0
    }
}

fn status_same(a: &CameraStatus, b: &CameraStatus) -> bool {
    a.applied == b.applied
        && a.parented == b.parented
        && a.fov_deg.to_bits() == b.fov_deg.to_bits()
        && a.near_m.to_bits() == b.near_m.to_bits()
        && a.far_m.to_bits() == b.far_m.to_bits()
        && a.nose == b.nose
        && a.nose_losses == b.nose_losses
        && a.note == b.note
}

fn pilot_pose(
    renderer: u64,
    our_view: u64,
) -> Result<Option<(u64, [f64; 3], [f64; 3], [f64; 3])>, String> {
    let array = read_u64(renderer + RENDERER_VIEW_ARRAY)?;
    let mut cands = [ViewCand {
        w: 0,
        h: 0,
        ours: false,
        occupied: false,
    }; VIEW_SLOTS];
    let mut nodes = [0u64; VIEW_SLOTS];
    let mut cameras = [0u64; VIEW_SLOTS];
    for i in 0..VIEW_SLOTS {
        let view = read_u64(array + i as u64 * 8)?;
        let (w, h) = read_dimensions(view + VIEW_DIMENSIONS)?;
        let assoc = read_association(view + VIEW_ASSOCIATION)?;
        let occupied = !pose::slot_is_free(assoc);
        let node = if occupied {
            resolve_handle(view + VIEW_NODE_HANDLE).unwrap_or(0)
        } else {
            0
        };
        let camera = if node != 0 {
            read_u64(node + NODE_CAMERA).unwrap_or(0)
        } else {
            0
        };
        nodes[i] = node;
        cameras[i] = camera;
        cands[i] = ViewCand {
            w,
            h,
            ours: view == our_view,
            occupied: occupied && camera != 0,
        };
    }
    let Some(index) = pose::pick_pilot(cands.iter()) else {
        return Ok(None);
    };
    let node = nodes[index];
    let camera = cameras[index];
    if node == 0 || camera == 0 {
        return Ok(None);
    }
    let position = read_f64x3(node + NODE_POSITION)?;
    let target = read_f64x3(camera + CAMERA_TARGET)?;
    let up = read_f64x3(camera + CAMERA_UP)?;
    Ok(Some((node, position, target, up)))
}

fn pilot_pick(renderer: u64, our_view: u64) -> Result<Option<(u64, u64)>, String> {
    let array = read_u64(renderer + RENDERER_VIEW_ARRAY)?;
    let mut cands = [ViewCand {
        w: 0,
        h: 0,
        ours: false,
        occupied: false,
    }; VIEW_SLOTS];
    let mut views = [0u64; VIEW_SLOTS];
    let mut cameras = [0u64; VIEW_SLOTS];
    for i in 0..VIEW_SLOTS {
        let view = read_u64(array + i as u64 * 8)?;
        let (w, h) = read_dimensions(view + VIEW_DIMENSIONS)?;
        let assoc = read_association(view + VIEW_ASSOCIATION)?;
        let occupied = !pose::slot_is_free(assoc);
        let node = if occupied {
            resolve_handle(view + VIEW_NODE_HANDLE).unwrap_or(0)
        } else {
            0
        };
        let camera = if node != 0 {
            read_u64(node + NODE_CAMERA).unwrap_or(0)
        } else {
            0
        };
        views[i] = view;
        cameras[i] = camera;
        cands[i] = ViewCand {
            w,
            h,
            ours: view == our_view,
            occupied: occupied && camera != 0,
        };
    }
    let Some(index) = pose::pick_pilot(cands.iter()) else {
        return Ok(None);
    };
    let (view, camera) = (views[index], cameras[index]);
    Ok((camera != 0).then_some((view, camera)))
}

/// The first `limit` of `lines`, and after them how many were left out.
fn first_lines(mut lines: Vec<String>, limit: usize) -> Vec<String> {
    let more = lines.len().saturating_sub(limit);
    lines.truncate(limit);
    if more != 0 {
        lines.push(format!("    ({more} more differ)"));
    }
    lines
}

fn diff_plausible_f32(a: u64, b: u64, start: u64, end: u64) -> Vec<String> {
    let mut out = Vec::new();
    let mut off = start;
    while off < end {
        if let (Ok(na), Ok(pb)) = (read_f32(a + off), read_f32(b + off)) {
            let m = na.abs().max(pb.abs());
            if na.is_finite()
                && pb.is_finite()
                && (na - pb).abs() > 1e-3
                && (1.0..1.0e8).contains(&m)
            {
                let ad = read_f64(a + (off & !7)).unwrap_or(f64::NAN);
                let bd = read_f64(b + (off & !7)).unwrap_or(f64::NAN);
                out.push(format!(
                    "    {off:#05x}: {na:.3} | {pb:.3}   (f64@{:#05x} {ad:.3} | {bd:.3})",
                    off & !7
                ));
            }
        }
        off += 4;
    }
    if out.is_empty() {
        out.push("    (none)".into());
    }
    out
}

/// Frames to wait before the `failures`-th consecutive recreate.
fn retry_delay(failures: u32) -> u64 {
    (RETRY_FIRST << failures.saturating_sub(1).min(8)).min(RETRY_MAX)
}

/// Whether the live view is still the one we made: the same entry under
/// the id, ready, on the same slot, bound to the same node and camera, in
/// the same renderer and at the nose size. Otherwise, why not.
fn still_ours(base: usize, renderer_global: u32, manager: u64, live: &Live) -> Result<(), String> {
    let Live {
        made: Made { id, entry },
        handle,
        view,
        node,
        camera,
        renderer,
        ..
    } = *live;
    if read_global(base, renderer_global)? != Some(renderer) {
        return Err("the renderer was replaced".into());
    }
    match find_entry(manager, id)? {
        Some(found) if found == entry => {}
        Some(_) => return Err(format!("id {id:#x} now names another entry")),
        None => return Err(format!("the sim removed entry {id:#x}")),
    }
    if read_u8(entry + ENTRY_READY)? != 1 {
        return Err(format!("entry {id:#x} is no longer ready"));
    }
    let index = read_i32(entry + ENTRY_VIEW_INDEX)?;
    if !(0..VIEW_SLOTS as i32).contains(&index) {
        return Err(format!("entry {id:#x} lost its view slot"));
    }
    let array = read_u64(renderer + RENDERER_VIEW_ARRAY)?;
    if read_u64(array + index as u64 * 8)? != view {
        return Err(format!("entry {id:#x} moved to another view"));
    }
    if read_handle(entry + ENTRY_NODE_HANDLE)? != handle {
        return Err(format!("entry {id:#x} was given another camera node"));
    }
    if resolve_handle(entry + ENTRY_NODE_HANDLE)? != node
        || resolve_handle(view + VIEW_NODE_HANDLE)? != node
    {
        return Err("the view's camera node was released".into());
    }
    if read_u64(node + NODE_CAMERA)? != camera
        || read_u16(camera + CAMERA_TYPE)? != CAMERA_TYPE_VALUE
    {
        return Err("the view's camera was replaced".into());
    }
    // When the main view changes size, the manager's update writes the new
    // size into the view of every entry, ours included. The view then no
    // longer draws the nose picture, and its size is only set while it is
    // closed, so it is made again.
    let (w, h) = read_dimensions(view + VIEW_DIMENSIONS)?;
    if (w, h) != (NOSE_WIDTH, NOSE_HEIGHT) {
        return Err(format!("the sim resized the view to {w}x{h}"));
    }
    Ok(())
}

fn free_count(renderer: u64) -> Result<usize, String> {
    let array = read_u64(renderer + RENDERER_VIEW_ARRAY)?;
    let mut free = 0usize;
    for i in 0..VIEW_SLOTS {
        let view = read_u64(array + i as u64 * 8)?;
        if view == 0 {
            return Err("scene-view pool contains a null view".into());
        }
        let assoc = read_association(view + VIEW_ASSOCIATION)?;
        if pose::slot_is_free(assoc) {
            free += 1;
        }
    }
    Ok(free)
}

fn find_entry(manager: u64, id: u64) -> Result<Option<u64>, String> {
    let count = read_u32(manager + ENTRY_TABLE)? as usize;
    let buckets = read_u32(manager + ENTRY_TABLE + 4)? as usize;
    let heads = read_u64(manager + ENTRY_TABLE + 8)?;
    if buckets == 0 || buckets > 4096 || count > 4096 {
        return Ok(None);
    }
    let mut visited = 0usize;
    for b in 0..buckets {
        let mut link = read_u64(heads + b as u64 * 8)?;
        let mut guard = 0u32;
        while link != 0 && guard < 1024 {
            let addr = link & !1;
            if addr < 0x10000 {
                return Err("entry link is not a pointer".into());
            }
            let key = read_u64(addr)?;
            let payload = read_u64(addr + 16)?;
            if key == id && payload == id {
                return Ok(Some(addr));
            }
            link = read_u64(addr + ENTRY_NEXT)?;
            guard += 1;
            visited += 1;
            if visited > 4096 {
                return Ok(None);
            }
        }
    }
    Ok(None)
}

fn read_association(addr: u64) -> Result<Association, String> {
    let control = read_u64(addr)?;
    let generation = read_u32(addr + 8)?;
    if control == 0 {
        return Ok(Association {
            control: 0,
            generation,
            control_generation: 0,
            payload: 0,
        });
    }
    let control_generation = read_u32(control + 28)?;
    let payload = if control_generation == generation {
        read_u64(control)?
    } else {
        0
    };
    Ok(Association {
        control,
        generation,
        control_generation,
        payload,
    })
}

/// The handle stored at `addr`, as stored.
fn read_handle(addr: u64) -> Result<Handle, String> {
    Ok((read_u64(addr)?, read_u32(addr + 8)?))
}

fn resolve_handle(addr: u64) -> Result<u64, String> {
    let assoc = read_association(addr)?;
    if pose::slot_is_free(assoc) {
        Ok(0)
    } else {
        Ok(assoc.payload)
    }
}

fn read_size_pairs(addr: u64) -> Result<[(i32, i32); 3], String> {
    Ok([
        read_dimensions(addr)?,
        read_dimensions(addr + 8)?,
        read_dimensions(addr + 16)?,
    ])
}

/// A render size a view could hold.
fn plausible_size(w: i32, h: i32) -> bool {
    (1..=16_384).contains(&w) && (1..=16_384).contains(&h)
}

fn read_dimensions(addr: u64) -> Result<(i32, i32), String> {
    Ok((read_i32(addr)?, read_i32(addr + 4)?))
}

fn read_f64x3(addr: u64) -> Result<[f64; 3], String> {
    Ok([read_f64(addr)?, read_f64(addr + 8)?, read_f64(addr + 16)?])
}

fn read_global(base: usize, rva: u32) -> Result<Option<u64>, String> {
    let v = read_u64(base as u64 + rva as u64)?;
    Ok((v != 0).then_some(v))
}

fn fn_at<T: Copy>(base: usize, rva: u32) -> T {
    let addr = base + rva as usize;
    assert_eq!(size_of::<T>(), size_of::<usize>());
    unsafe { std::mem::transmute_copy(&addr) }
}

/// Starts the status note of a driver stopped by a faulted engine call. The
/// manager matches on it: such a sim gets no fresh injection.
pub const ENGINE_FAULT_NOTE: &str = "engine fault:";

/// The status note of a driver that gave its view back for an unload.
pub const UNLOAD_NOTE: &str = "given back for an unload";

/// Tells the host that a core has loaded and is finding its way around the
/// sim. Until a core publishes, the block holds what the last one left.
pub fn publish_starting(share: &Share) {
    let mut status = CameraStatus::empty();
    status.applied = APPLIED_MISSING;
    status.nose = NOSE_CREATING;
    status.set_note("starting");
    share.publish(status);
}

/// Tells the host that this core makes no nose view, and why.
pub fn publish_stopped(share: &Share, why: &str) {
    let mut status = CameraStatus::empty();
    status.applied = APPLIED_MISSING;
    status.nose = NOSE_STOPPED;
    status.set_note(why);
    share.publish(status);
}

/// Starts the status note of a driver that stopped for a reason a fresh
/// injection would only repeat (a layout that moved in this sim build,
/// entries it could not give back). The manager matches on it and injects
/// nothing more into that sim.
pub const DISABLED_NOTE: &str = "disabled:";

/// Breadcrumb for a per-frame engine call about to be made: if the sim dies
/// inside it, the last breadcrumb says which call that was.
fn calling(what: &str, on: u64) {
    hot!("engine {what}({on:#x})");
}

/// As [`calling`], for the calls that make, open, close and erase a view.
/// These stay in the file long after the per-frame ones have wrapped.
fn calling_rare(what: &str, on: u64, id: u64) {
    event!("engine {what}({on:#x}, {id:#x})");
}

fn fault(what: &'static str) -> impl Fn(Faulted) -> String {
    move |_| match infinity_viewports_shim::last_fault() {
        Some(f) if engine_calls_poisoned() => format!("{what} faulted: {f}"),
        _ => format!("{what} faulted"),
    }
}

fn read_bytes<const N: usize>(addr: u64) -> Result<[u8; N], String> {
    let mut buf = [0u8; N];
    unsafe { guarded_read(&mut buf, addr as *const u8).map_err(fault("read"))? };
    Ok(buf)
}

fn read_u8(addr: u64) -> Result<u8, String> {
    Ok(read_bytes::<1>(addr)?[0])
}
fn read_u16(addr: u64) -> Result<u16, String> {
    Ok(u16::from_le_bytes(read_bytes::<2>(addr)?))
}
fn read_u32(addr: u64) -> Result<u32, String> {
    Ok(u32::from_le_bytes(read_bytes::<4>(addr)?))
}
fn read_i32(addr: u64) -> Result<i32, String> {
    Ok(i32::from_le_bytes(read_bytes::<4>(addr)?))
}
fn read_u64(addr: u64) -> Result<u64, String> {
    Ok(u64::from_le_bytes(read_bytes::<8>(addr)?))
}
fn read_f32(addr: u64) -> Result<f32, String> {
    Ok(f32::from_le_bytes(read_bytes::<4>(addr)?))
}
/// Read-only: the four f32 at `view+0x460`. Not the camera far plane.
fn read_ladder(view: u64) -> Result<[f32; 4], String> {
    Ok([
        read_f32(view + 0x460)?,
        read_f32(view + 0x464)?,
        read_f32(view + 0x468)?,
        read_f32(view + 0x46C)?,
    ])
}
fn read_f64(addr: u64) -> Result<f64, String> {
    Ok(f64::from_le_bytes(read_bytes::<8>(addr)?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fake_sim::{MAIN_SIZE, World};

    #[test]
    fn recreating_backs_off_to_a_ceiling_and_never_stops() {
        assert_eq!(retry_delay(1), RETRY_FIRST);
        assert_eq!(retry_delay(2), RETRY_FIRST * 2);
        assert_eq!(retry_delay(3), RETRY_FIRST * 4);
        assert_eq!(retry_delay(10), RETRY_MAX);
        assert_eq!(retry_delay(u32::MAX), RETRY_MAX);
        assert_eq!(retry_delay(0), RETRY_FIRST);
    }

    fn driver() -> Driver {
        let (base, resolved) = World::resolved();
        Driver::new(base, &resolved, Share::create())
    }

    /// One frame: the driver's step runs ahead of the sim's own update.
    fn frame(world: &mut World, driver: &mut Driver) {
        let _ = driver.step(world.manager as *mut c_void);
        world.update();
    }

    /// Runs frames until the driver is in `phase`; panics if it never is.
    fn run_until(world: &mut World, driver: &mut Driver, phase: &str) {
        for _ in 0..2 * RETRY_MAX {
            if driver.phase_name() == phase {
                return;
            }
            frame(world, driver);
        }
        panic!(
            "never reached {phase}; at {}, notes {:?}, calls {:?}",
            driver.phase_name(),
            driver.take_note(),
            world.calls
        );
    }

    /// The id of the view the driver holds.
    fn id_of(driver: &Driver) -> u64 {
        driver.made().map(|(made, _)| made.id).unwrap()
    }

    #[test]
    fn a_long_dump_is_cut_and_says_by_how_much() {
        let lines = |n: usize| (0..n).map(|i| i.to_string()).collect::<Vec<_>>();
        assert_eq!(first_lines(lines(3), 3), lines(3));
        let cut = first_lines(lines(10), 3);
        assert_eq!(cut[..3], lines(3));
        assert_eq!(cut[3..], ["    (7 more differ)"]);
    }

    /// The view dump and the first ladder reading come on the same update.
    /// Each is added to the update's note; neither replaces it or is left
    /// out because there already is one.
    #[test]
    fn the_first_live_update_reports_the_dump_and_the_ladder() {
        let mut world = World::new();
        let mut driver = driver();
        run_until(&mut world, &mut driver, "live");
        frame(&mut world, &mut driver);
        let note = driver.take_note().unwrap_or_default();
        assert!(
            note.contains("created entry"),
            "what came before is gone: {note}"
        );
        assert!(note.contains("view dump"), "{note}");
        assert!(note.contains("ladder"), "{note}");
        // Once per injection: a view made later is not dumped again.
        for _ in 0..5 {
            frame(&mut world, &mut driver);
        }
        let later = driver.take_note().unwrap_or_default();
        assert!(!later.contains("view dump"), "{later}");
    }

    #[test]
    fn a_view_comes_up_at_the_nose_size_and_is_given_back() {
        let mut world = World::new();
        let mut driver = driver();
        run_until(&mut world, &mut driver, "live");
        let id = id_of(&driver);
        assert_eq!(id, 2, "after the pilot's own view");
        assert_eq!(world.view_size(id), Some((NOSE_WIDTH, NOSE_HEIGHT)));
        assert_eq!(world.view_open(id), Some(true));
        assert_eq!(world.slots_taken(), 2);
        for _ in 0..10 {
            frame(&mut world, &mut driver);
        }
        assert_eq!(driver.phase_name(), "live");

        assert!(driver.release(world.manager as *mut c_void, UNLOAD_NOTE));
        assert_eq!(driver.phase_name(), "stopped");
        assert_eq!(world.ids(), [1], "only the pilot's view is left");
        assert_eq!(world.slots_taken(), 1);
        assert_eq!(world.calls.last().unwrap(), &format!("erase {id}"));
        assert_eq!(world.violations, Vec::<String>::new());
        // Asked again, it has nothing to do.
        let calls = world.calls.len();
        assert!(driver.release(world.manager as *mut c_void, UNLOAD_NOTE));
        assert_eq!(world.calls.len(), calls);
    }

    /// The engine's `activate_entry` goes to the view at the entry's index
    /// without checking that the entry has one yet.
    #[test]
    fn an_entry_that_never_comes_up_is_erased_without_touching_a_view() {
        let mut world = World::new();
        world.realizes = false;
        let mut driver = driver();
        run_until(&mut world, &mut driver, "lost");
        assert_eq!(world.count("create"), 1);
        assert_eq!(world.count("erase"), 1);
        assert_eq!(world.count("close") + world.count("open"), 0);
        assert_eq!(world.ids(), [1]);
        assert_eq!(world.violations, Vec::<String>::new());
        assert_eq!(driver.left_behind, 0);
        // And it keeps trying.
        world.realizes = true;
        run_until(&mut world, &mut driver, "live");
        assert_eq!(world.violations, Vec::<String>::new());
    }

    /// A flight reload builds a manager where the old one was, and it
    /// numbers the sim's own views from one again: our id now names one of
    /// those.
    #[test]
    fn a_manager_rebuilt_in_place_keeps_its_own_entries() {
        for counter_known in [true, false] {
            let mut world = World::new();
            let mut driver = driver();
            run_until(&mut world, &mut driver, "live");
            let ours = id_of(&driver);
            if !counter_known {
                driver.owner_ids = None;
            }
            // Three of the sim's own this time, one under our id.
            world.rebuild_manager(3);
            assert!(world.entry(ours).is_some());
            let before = world.calls.len();
            run_until(&mut world, &mut driver, "lost");
            assert_eq!(
                &world.calls[before..],
                &[] as &[String],
                "nothing asked of the engine about an entry that is not ours"
            );
            assert_eq!(world.ids(), [1, 2, 3]);
            assert_eq!(driver.left_behind, 0);
            run_until(&mut world, &mut driver, "live");
            assert_eq!(id_of(&driver), 4);
            assert_eq!(world.violations, Vec::<String>::new());
        }
    }

    #[test]
    fn another_managers_updates_drop_the_view_only_when_its_own_is_long_gone() {
        let mut world = World::new();
        let mut driver = driver();
        run_until(&mut world, &mut driver, "live");
        let other = world.other_manager() as *mut c_void;
        for _ in 0..3 {
            for _ in 0..OWNER_MISSED_UPDATES - 1 {
                let _ = driver.step(other);
            }
            assert_eq!(driver.phase_name(), "live");
            // Its own manager updates in between: it was only slow.
            frame(&mut world, &mut driver);
        }
        let before = world.calls.len();
        for _ in 0..OWNER_MISSED_UPDATES {
            let _ = driver.step(other);
        }
        assert_eq!(driver.phase_name(), "lost");
        assert_eq!(world.calls.len(), before, "nothing is left to erase");
        assert_eq!(driver.left_behind, 0);
    }

    /// The sim's update writes the main view's size into every entry's view
    /// when the main view is resized.
    #[test]
    fn a_view_the_sim_resized_is_made_again() {
        let mut world = World::new();
        let mut driver = driver();
        run_until(&mut world, &mut driver, "live");
        let first = id_of(&driver);
        world.resize(1920, 1080);
        frame(&mut world, &mut driver);
        assert_eq!(world.view_size(first), Some((1920, 1080)));
        run_until(&mut world, &mut driver, "lost");
        assert!(world.entry(first).is_none(), "the resized view was erased");
        run_until(&mut world, &mut driver, "live");
        let second = id_of(&driver);
        assert_eq!(world.view_size(second), Some((NOSE_WIDTH, NOSE_HEIGHT)));
        assert_eq!(world.slots_taken(), 2);
        assert_eq!(world.violations, Vec::<String>::new());
    }

    /// A flight reload under a manager that stays: the camera node goes,
    /// the entry and its slot do not.
    #[test]
    fn a_view_whose_scene_was_unloaded_is_erased_and_made_again() {
        let mut world = World::new();
        let mut driver = driver();
        run_until(&mut world, &mut driver, "live");
        let first = id_of(&driver);
        world.unload_scene();
        run_until(&mut world, &mut driver, "lost");
        assert!(world.entry(first).is_none());
        assert_eq!(driver.left_behind, 0);
        assert_eq!(world.violations, Vec::<String>::new());
    }

    #[test]
    fn a_view_whose_slot_went_to_another_entry_is_left_alone() {
        let mut world = World::new();
        let mut driver = driver();
        run_until(&mut world, &mut driver, "live");
        let ours = id_of(&driver);
        let taker = world.reassign_view(ours);
        let before = world.calls.len();
        run_until(&mut world, &mut driver, "lost");
        assert_eq!(
            &world.calls[before..],
            &[] as &[String],
            "closing or erasing would have hit the other entry's view"
        );
        assert_eq!(driver.left_behind, 1);
        assert_eq!(world.view_open(taker), Some(true));
        assert_eq!(world.violations, Vec::<String>::new());
    }

    #[test]
    fn entries_it_cannot_give_back_stop_the_driver_before_the_sim_runs_out_of_views() {
        let mut world = World::new();
        let mut driver = driver();
        for _ in 0..LEFT_BEHIND_LIMIT {
            run_until(&mut world, &mut driver, "live");
            let ours = id_of(&driver);
            world.reassign_view(ours);
            for _ in 0..SUSPECT_FRAMES {
                frame(&mut world, &mut driver);
            }
        }
        assert_eq!(driver.phase_name(), "stopped");
        assert!(driver.status_note.starts_with(DISABLED_NOTE));
        let creates = world.count("create");
        for _ in 0..2 * RETRY_MAX {
            frame(&mut world, &mut driver);
        }
        assert_eq!(world.count("create"), creates);
        assert_eq!(world.violations, Vec::<String>::new());
    }

    #[test]
    fn a_view_layout_that_moved_stops_the_driver_with_nothing_left_behind() {
        let mut world = World::new();
        world.sizes_views = false;
        let mut driver = driver();
        run_until(&mut world, &mut driver, "stopped");
        assert!(driver.status_note.starts_with(DISABLED_NOTE));
        assert_eq!(world.ids(), [1]);
        assert_eq!(world.slots_taken(), 1);
        assert_eq!(driver.left_behind, 0);
        assert_eq!(world.violations, Vec::<String>::new());
        let _ = MAIN_SIZE;
    }
}
