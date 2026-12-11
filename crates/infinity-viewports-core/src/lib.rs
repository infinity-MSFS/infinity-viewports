// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

// Every way into this DLL from the sim (the hook, its own threads) catches
// a panic and turns it into "stop, and leave the sim alone". Without
// unwinding there is nothing to catch: a panic ends the sim.
#[cfg(panic = "abort")]
compile_error!(
    "infinity-viewports-core runs inside the sim and must be built with panic = \"unwind\""
);

mod contract;
mod control;
mod discover;
mod drive;
#[cfg(test)]
mod fake_sim;
mod mount;
mod patterns;
mod pose;

use std::ffi::c_void;
use std::panic::AssertUnwindSafe;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicUsize, Ordering};
use std::sync::{Mutex, MutexGuard};
use std::time::{Duration, Instant};

use infinity_viewports_diag::{self as diag, event, log::LogFile};
use windows::Win32::Foundation::{CloseHandle, HMODULE};
use windows::Win32::System::LibraryLoader::{
    DisableThreadLibraryCalls, FreeLibraryAndExitThread, GetModuleHandleW,
};
use windows::Win32::System::Memory::{
    PAGE_EXECUTE_READWRITE, PAGE_PROTECTION_FLAGS, VirtualProtect,
};
use windows::Win32::System::Threading::{
    CreateEventW, CreateThread, GetCurrentProcessId, INFINITE, THREAD_CREATION_FLAGS,
    WaitForSingleObject,
};
use windows::core::PCWSTR;

use contract::{MANAGER_UPDATE_SLOT, NOSE_HEIGHT, NOSE_WIDTH};
use control::Share;
use drive::Driver;

static MODULE: AtomicUsize = AtomicUsize::new(0);
static IN_HOOK: AtomicBool = AtomicBool::new(false);
/// Teardown handshake between the watcher thread and the update hook: the
/// view can only be erased on the sim's update, so the watcher asks
/// ([`RELEASE_ASKED`]) and waits for the hook to answer ([`RELEASE_DONE`]).
const RELEASE_NONE: u8 = 0;
const RELEASE_ASKED: u8 = 1;
const RELEASE_DONE: u8 = 2;
static RELEASE: AtomicU8 = AtomicU8::new(RELEASE_NONE);
/// How long the watcher waits for an update before it looks at whether
/// there is a view to give back at all. The update runs every frame; a sim
/// that has not run one for this long is paused or loading.
const RELEASE_WAIT: Duration = Duration::from_secs(2);
static DRIVER: Mutex<Option<Driver>> = Mutex::new(None);
/// Vtable slot swapped by [`install`]. Unhook writes this address back; a
/// discovered build does not use the recorded vtable RVA.
static HOOK_SLOT: AtomicUsize = AtomicUsize::new(0);
/// The status block of a core that is not driving a view (it did not hook,
/// or dropped its driver), kept mapped so the host can read why.
static HELD_SHARE: Mutex<Option<Share>> = Mutex::new(None);
static LOG: Mutex<Option<LogFile>> = Mutex::new(None);
/// Panics caught in the update hook ([`on_panic`]).
static PANICS: AtomicU32 = AtomicU32::new(0);
/// A driver that has panicked this often is dropped.
const PANIC_LIMIT: u32 = 3;
/// What the last panic said, from the panic hook to [`on_panic`].
static LAST_PANIC: Mutex<String> = Mutex::new(String::new());
/// Sim threads inside [`nose_update_thunk`]'s body right now. Teardown waits
/// for zero after unhooking before it unloads the module the thunk lives in.
static INFLIGHT: AtomicUsize = AtomicUsize::new(0);
/// How long teardown waits for callers still inside the thunk.
const DRAIN_WAIT: Duration = Duration::from_secs(5);
/// After the count reaches zero, a caller can still be in the few
/// instructions before the increment or after the decrement (prologue,
/// epilogue, the final jump's read of [`NOSE_UPDATE_ORIGINAL`]). This covers
/// a thread descheduled there; a sim stalled longer is not running the
/// update at all.
const DRAIN_SETTLE: Duration = Duration::from_millis(500);
/// Between taking the fault recorder out and unloading: a call into it that
/// was already running on another thread finishes within this.
const RECORDER_SETTLE: Duration = Duration::from_millis(100);

// The `.seh_*` directives give the thunk unwind info: without them a stack
// walk through it (a crash dump taken during our step, or an exception
// passing through) loses the sim's frames. `pushfq` is described as an
// 8-byte allocation, which is all the unwinder needs.
std::arch::global_asm!(
    r#"
        .globl nose_update_thunk
        .p2align 4
        nose_update_thunk:
        .seh_proc nose_update_thunk
            push rbp
            .seh_pushreg rbp
            pushfq
            .seh_stackalloc 8
            sub rsp, 232
            .seh_stackalloc 232
            .seh_endprologue
            lock inc qword ptr [rip + {inflight}]
            mov [rsp + 32], rax
            mov [rsp + 40], rcx
            mov [rsp + 48], rdx
            mov [rsp + 56], r8
            mov [rsp + 64], r9
            mov [rsp + 72], r10
            mov [rsp + 80], r11
            movdqu [rsp + 96], xmm0
            movdqu [rsp + 112], xmm1
            movdqu [rsp + 128], xmm2
            movdqu [rsp + 144], xmm3
            movdqu [rsp + 160], xmm4
            movdqu [rsp + 176], xmm5
            stmxcsr [rsp + 192]
            mov rcx, [rsp + 40]
            call {step}
            ldmxcsr [rsp + 192]
            movdqu xmm0, [rsp + 96]
            movdqu xmm1, [rsp + 112]
            movdqu xmm2, [rsp + 128]
            movdqu xmm3, [rsp + 144]
            movdqu xmm4, [rsp + 160]
            movdqu xmm5, [rsp + 176]
            mov rax, [rsp + 32]
            mov rcx, [rsp + 40]
            mov rdx, [rsp + 48]
            mov r8, [rsp + 56]
            mov r9, [rsp + 64]
            mov r10, [rsp + 72]
            mov r11, [rsp + 80]
            lock dec qword ptr [rip + {inflight}]
            add rsp, 232
            popfq
            pop rbp
            jmp qword ptr [rip + {original}]
        .seh_endproc
    "#,
    step = sym nose_on_update,
    original = sym NOSE_UPDATE_ORIGINAL,
    inflight = sym INFLIGHT,
);

unsafe extern "C" {
    fn nose_update_thunk();
}

static mut NOSE_UPDATE_ORIGINAL: u64 = 0;

unsafe extern "C" fn nose_on_update(manager: *mut c_void) {
    if IN_HOOK.swap(true, Ordering::AcqRel) {
        return;
    }
    if std::panic::catch_unwind(AssertUnwindSafe(|| on_update(manager))).is_err() {
        on_panic();
    }
    IN_HOOK.store(false, Ordering::Release);
}

/// One view-manager update: gives the view back if that was asked (or the
/// driver has panicked), otherwise drives it one step.
fn on_update(manager: *mut c_void) {
    let mut guard = lock(&DRIVER);
    let release = RELEASE.load(Ordering::Acquire);
    if release == RELEASE_DONE {
        return;
    }
    let Some(driver) = guard.as_mut() else {
        // No driver, so no view to give back.
        if release == RELEASE_ASKED {
            RELEASE.store(RELEASE_DONE, Ordering::Release);
        }
        return;
    };
    let panicked = PANICS.load(Ordering::Acquire) != 0;
    if release == RELEASE_ASKED || panicked {
        let done = if release == RELEASE_ASKED {
            driver.release(manager, drive::UNLOAD_NOTE)
        } else {
            driver.release(manager, &internal_error_note())
        };
        if let Some(note) = driver.take_note() {
            log_changed("INFO", &note);
        }
        if done && release == RELEASE_ASKED {
            RELEASE.store(RELEASE_DONE, Ordering::Release);
        }
        return;
    }
    let before = driver.phase_name();
    let result = driver.step(manager);
    let after = driver.phase_name();
    if let Some(note) = driver.take_note() {
        log_changed("INFO", &note);
    }
    if before != after {
        log_changed(
            "INFO",
            &format!("phase {before} -> {after} ({NOSE_WIDTH}x{NOSE_HEIGHT})"),
        );
    }
    if let Err(err) = result {
        log_changed("WARN", &format!("error: {err}"));
    }
}

fn internal_error_note() -> String {
    format!("{} the core hit an internal error", drive::DISABLED_NOTE)
}

/// A panic unwound out of the driver: a bug in this crate, caught so the sim
/// does not die of it. The driver's state is no longer trusted to drive a
/// view, so from the next update it only gives the view back
/// ([`on_update`]). One that goes on panicking is dropped.
fn on_panic() {
    let panics = PANICS.fetch_add(1, Ordering::AcqRel) + 1;
    let what = std::mem::take(&mut *lock(&LAST_PANIC));
    if panics < PANIC_LIMIT {
        log(
            "ERROR",
            &format!("{what}; giving the nose view back and stopping"),
        );
    } else if panics == PANIC_LIMIT {
        *lock(&DRIVER) = None;
        log("ERROR", &format!("{what}; the driver is dropped"));
        park("the core hit an internal error");
    }
}

/// For a core that stays loaded with no driver: tells the host that it is
/// out of use for the rest of this sim session, and why. Without that the
/// host would find it loaded, wait for a view that never comes, ask it to
/// unload, and start over.
fn park(why: &str) {
    log(
        "WARN",
        &format!("{why}; the core stays loaded and idle until the sim exits"),
    );
    let share = Share::create();
    drive::publish_stopped(&share, &format!("{} {why}", drive::DISABLED_NOTE));
    *lock(&HELD_SHARE) = Some(share);
}

/// Hooks the sim's view-manager update, or says why not ([`refuse`]).
fn install(share: Share) {
    let base = match unsafe { GetModuleHandleW(None) } {
        Ok(module) => module.0 as usize,
        Err(err) => return refuse(share, &format!("GetModuleHandleW(exe) failed: {err}")),
    };
    let resolved = match discover::resolve(base, signature_path().as_deref()) {
        Ok(resolved) => resolved,
        Err(err) => return refuse(share, &format!("this sim build is not supported: {err}")),
    };
    log("INFO", &resolved.how);
    for line in resolved.addresses() {
        log("INFO", &line);
    }
    let slot = (base + resolved.manager_vtable as usize + MANAGER_UPDATE_SLOT * size_of::<usize>())
        as *mut usize;
    let expected = base + resolved.manager_update as usize;
    unsafe {
        NOSE_UPDATE_ORIGINAL = expected as u64;
        let mut old = PAGE_PROTECTION_FLAGS(0);
        if let Err(err) = VirtualProtect(
            slot.cast(),
            size_of::<usize>(),
            PAGE_EXECUTE_READWRITE,
            &mut old,
        ) {
            return refuse(share, &format!("VirtualProtect failed: {err}"));
        }
        // The driver is in place before the first call can reach it.
        *lock(&DRIVER) = Some(Driver::new(base, &resolved, share));
        let atomic = AtomicUsize::from_ptr(slot);
        let swapped = atomic.compare_exchange(
            expected,
            nose_update_thunk as *const () as usize,
            Ordering::SeqCst,
            Ordering::SeqCst,
        );
        let mut restored = PAGE_PROTECTION_FLAGS(0);
        let _ = VirtualProtect(slot.cast(), size_of::<usize>(), old, &mut restored);
        match swapped {
            Ok(_) => {
                HOOK_SLOT.store(slot as usize, Ordering::Release);
                log(
                    "INFO",
                    &format!(
                        "hooked manager update at {expected:#x} (exe+{:#x}), slot {:#x}; nose target {NOSE_WIDTH}x{NOSE_HEIGHT}",
                        resolved.manager_update, slot as usize
                    ),
                );
            }
            Err(found) => {
                // Another hook is already on the slot (an earlier core that
                // could not unload, or someone else's).
                if let Some(driver) = lock(&DRIVER).take() {
                    refuse(
                        driver.into_share(),
                        &format!("the vtable slot holds {found:#x}, not the sim's update"),
                    );
                }
            }
        }
    }
}

/// Leaves the sim unhooked: says why in the log and to the host, and keeps
/// the status block mapped so the host can read it for as long as the core
/// is loaded.
fn refuse(share: Share, why: &str) {
    log("WARN", &format!("not hooking: {why}"));
    drive::publish_stopped(&share, &format!("{} {why}", drive::DISABLED_NOTE));
    *lock(&HELD_SHARE) = Some(share);
}

fn teardown_event_name(pid: u32) -> String {
    format!("Local\\InfinityViewports.{pid}.teardown")
}

/// Writes the sim's own function back into the vtable slot and drops the
/// driver. False when the slot no longer held our thunk.
fn unhook() -> bool {
    let slot = HOOK_SLOT.load(Ordering::Acquire) as *mut usize;
    if slot.is_null() {
        return false;
    }
    let original = unsafe { core::ptr::addr_of!(NOSE_UPDATE_ORIGINAL).read() } as usize;
    if original == 0 {
        return false;
    }
    let thunk = nose_update_thunk as *const () as usize;
    let restored = unsafe {
        let mut old = PAGE_PROTECTION_FLAGS(0);
        if VirtualProtect(
            slot.cast(),
            size_of::<usize>(),
            PAGE_EXECUTE_READWRITE,
            &mut old,
        )
        .is_err()
        {
            return false;
        }
        let atomic = AtomicUsize::from_ptr(slot);
        let ok = atomic
            .compare_exchange(thunk, original, Ordering::SeqCst, Ordering::SeqCst)
            .is_ok();
        let mut back = PAGE_PROTECTION_FLAGS(0);
        let _ = VirtualProtect(slot.cast(), size_of::<usize>(), old, &mut back);
        ok
    };
    *lock(&DRIVER) = None;
    restored
}

unsafe extern "system" fn teardown_watcher(_: *mut c_void) -> u32 {
    // A panic must not leave an `extern` function: that aborts the sim.
    let unload = std::panic::catch_unwind(wait_for_teardown).unwrap_or_else(|_| {
        log("ERROR", "the teardown watcher panicked; staying loaded");
        false
    });
    if !unload {
        return 0;
    }
    let module = MODULE.load(Ordering::Acquire);
    unsafe { FreeLibraryAndExitThread(HMODULE(module as *mut c_void), 0) }
}

/// Waits for the host's teardown signal, then takes the core out of the
/// sim's way. True when the module can be unloaded.
fn wait_for_teardown() -> bool {
    let pid = unsafe { GetCurrentProcessId() };
    let name: Vec<u16> = teardown_event_name(pid)
        .encode_utf16()
        .chain(std::iter::once(0))
        .collect();
    let Ok(event) = (unsafe { CreateEventW(None, false, false, PCWSTR(name.as_ptr())) }) else {
        log(
            "WARN",
            "teardown watcher: CreateEventW failed; teardown unavailable",
        );
        return false;
    };
    let signalled = unsafe { WaitForSingleObject(event, INFINITE) }.0 == 0;
    let _ = unsafe { CloseHandle(event) };
    if !signalled {
        return false;
    }
    log("INFO", "teardown signal received");
    if HOOK_SLOT.load(Ordering::Acquire) != 0 && !release_and_unhook() {
        return false;
    }
    log("INFO", "unloading infinity_viewports_core");
    *lock(&HELD_SHARE) = None;
    diag::stop();
    std::thread::sleep(RECORDER_SETTLE);
    // Closed here: statics are not dropped when a DLL unloads, and an open
    // log would stay locked in the sim.
    *lock(&LOG) = None;
    true
}

/// Has the update hook give the nose view back, takes the hook out and
/// waits for the sim's threads to leave it. False when the module must stay
/// loaded.
fn release_and_unhook() -> bool {
    log("INFO", "giving the nose view back");
    RELEASE.store(RELEASE_ASKED, Ordering::Release);
    let asked = Instant::now();
    let mut waiting_noted = false;
    while RELEASE.load(Ordering::Acquire) != RELEASE_DONE {
        if !waiting_noted && asked.elapsed() >= RELEASE_WAIT {
            // No update has run. With no view in the sim there is nothing
            // to wait for. With one, unhooking now would leave it drawing
            // for the rest of the flight with nobody to erase it, so the
            // hook stays until the sim runs an update again.
            let nothing_to_give_back = lock(&DRIVER)
                .as_mut()
                .is_none_or(|driver| driver.release(std::ptr::null_mut(), drive::UNLOAD_NOTE));
            if nothing_to_give_back {
                break;
            }
            waiting_noted = true;
            log(
                "WARN",
                &format!(
                    "no view-manager update has run for {RELEASE_WAIT:?} (the sim is paused or loading); keeping the hook until one gives the nose view back"
                ),
            );
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    log("INFO", "unhooking");
    // The slot did not hold our thunk any more: something hooked over it and
    // calls on into our thunk. Unloading would leave it jumping into
    // unmapped memory. Stay loaded, idle (no driver).
    if !unhook() {
        park("another hook is chained over the core's, so it cannot be unloaded");
        return false;
    }
    if !drain() {
        park(&format!(
            "{} caller(s) were still inside the core's hook after {DRAIN_WAIT:?}, so it cannot be unloaded",
            INFLIGHT.load(Ordering::Acquire)
        ));
        return false;
    }
    log("INFO", "unhook: slot restored, no caller inside");
    true
}

/// Waits for every sim thread to leave the thunk, then [`DRAIN_SETTLE`]
/// more. False if they did not within [`DRAIN_WAIT`].
fn drain() -> bool {
    let deadline = Instant::now() + DRAIN_WAIT;
    loop {
        if INFLIGHT.load(Ordering::Acquire) == 0 {
            std::thread::sleep(DRAIN_SETTLE);
            // A caller that fetched the thunk's address just before the
            // unhook may have entered meanwhile.
            if INFLIGHT.load(Ordering::Acquire) == 0 {
                return true;
            }
        }
        if Instant::now() >= deadline {
            return false;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}

/// A lock that a panic elsewhere does not take away: what these mutexes
/// hold stays usable.
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// Runs `write` on the core's log, opening it first if need be.
fn with_log(write: impl FnOnce(&mut LogFile)) {
    let mut log = lock(&LOG);
    if log.is_none() {
        *log = diag::sibling(MODULE.load(Ordering::Acquire), "core", "log")
            .and_then(|path| LogFile::open(&path, "core"));
    }
    if let Some(log) = log.as_mut() {
        write(log);
    }
}

/// Writes one line to the log and leaves it as a breadcrumb.
fn log(level: &str, msg: &str) {
    event!("{level} {msg}");
    with_log(|log| log.line(level, "core", msg));
}

/// As [`log`], for what the driver reports on every update: written when it
/// is not what was written last.
fn log_changed(level: &str, msg: &str) {
    with_log(|log| {
        if log.line_once(level, "core", msg) {
            event!("{level} {msg}");
        }
    });
}

fn signature_path() -> Option<PathBuf> {
    diag::sibling(MODULE.load(Ordering::Acquire), "core", "sig")
}

unsafe extern "system" fn boot(_: *mut c_void) -> u32 {
    // A panic must not leave an `extern` function: that aborts the sim.
    if std::panic::catch_unwind(start).is_err() {
        let what = std::mem::take(&mut *lock(&LAST_PANIC));
        log("ERROR", &format!("{what} while starting; the core is idle"));
    }
    0
}

/// Everything the core does when it is loaded, off the loader lock.
fn start() {
    std::panic::set_hook(Box::new(|info| {
        event!("{info}");
        if let Ok(mut last) = LAST_PANIC.try_lock() {
            *last = info.to_string();
        }
    }));
    // Before anything else: until this core says otherwise, the status
    // block holds whatever the last one left there (a stopped view, which
    // the host answers by taking the core out again).
    let share = Share::create();
    drive::publish_starting(&share);
    match diag::start("core", MODULE.load(Ordering::Acquire)) {
        Ok(path) => log("INFO", &format!("breadcrumbs in {}", path.display())),
        Err(err) => log("WARN", &format!("no breadcrumbs: {err}")),
    }
    install(share);
    // Also for a core that did not hook: the host can then take it out
    // (to put a newer build in) without restarting the sim.
    match unsafe {
        CreateThread(
            None,
            0,
            Some(teardown_watcher),
            None,
            THREAD_CREATION_FLAGS(0),
            None,
        )
    } {
        Ok(thread) => {
            let _ = unsafe { CloseHandle(thread) };
        }
        Err(err) => log(
            "WARN",
            &format!("no teardown watcher ({err}); the core stays until the sim exits"),
        ),
    }
}

#[unsafe(no_mangle)]
pub unsafe extern "system" fn DllMain(
    module: *mut c_void,
    reason: u32,
    _reserved: *mut c_void,
) -> i32 {
    const DLL_PROCESS_ATTACH: u32 = 1;
    if reason == DLL_PROCESS_ATTACH {
        MODULE.store(module as usize, Ordering::Release);
        unsafe {
            let _ = DisableThreadLibraryCalls(HMODULE(module));
            if let Ok(thread) =
                CreateThread(None, 0, Some(boot), None, THREAD_CREATION_FLAGS(0), None)
            {
                let _ = CloseHandle(thread);
            }
        }
    }
    1
}
