// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! Records the fault that kills the sim, next to the breadcrumbs.
//!
//! A vectored exception handler sees every exception in the process before
//! any `__try` does. Ours only looks: it writes one line to the breadcrumb
//! file for the kinds of exception a crash is made of, and always lets the
//! search continue, so nothing about how the sim (or anyone else) handles
//! the exception changes. It does not allocate, lock or call the loader.
//!
//! Not every line is the crash. A program may recover from an access
//! violation in its own handler, and each such first-chance fault is listed
//! too; the one that matters is the last before the sim exited.
//!
//! The core's guarded reads fault on purpose (that is how a stale pointer
//! is found). Those are announced through [`expect_fault`], in a few words
//! of shared memory both DLLs map, so neither DLL's handler lists them. An
//! announcement is one thread's: a fault on any other thread meanwhile is
//! listed as usual.

use std::ffi::c_void;
use std::fmt;
use std::marker::PhantomData;
use std::sync::Mutex;
use std::sync::atomic::{AtomicPtr, AtomicU32, AtomicUsize, Ordering};

use windows::Win32::Foundation::{CloseHandle, HANDLE, INVALID_HANDLE_VALUE};
use windows::Win32::System::Diagnostics::Debug::{
    AddVectoredExceptionHandler, EXCEPTION_POINTERS, RemoveVectoredExceptionHandler,
};
use windows::Win32::System::LibraryLoader::GetModuleHandleW;
use windows::Win32::System::Memory::{
    CreateFileMappingW, FILE_MAP_ALL_ACCESS, MEMORY_MAPPED_VIEW_ADDRESS, MapViewOfFile,
    PAGE_READWRITE, UnmapViewOfFile,
};
use windows::Win32::System::Threading::{GetCurrentProcessId, GetCurrentThreadId};
use windows::core::PCWSTR;

use crate::crumbs::{self, Ring};

/// A loaded image's address range, for naming a faulting address.
struct Image {
    base: AtomicUsize,
    size: AtomicUsize,
}

impl Image {
    const fn unknown() -> Image {
        Image {
            base: AtomicUsize::new(0),
            size: AtomicUsize::new(0),
        }
    }

    /// Reads `SizeOfImage` from the PE header of the image mapped at `base`.
    fn locate(&self, base: usize) {
        if base == 0 {
            return;
        }
        // SAFETY: `base` is a loaded module, whose headers are mapped and
        // readable for as long as it is loaded.
        let size = unsafe {
            let pe = (base as *const u8).add(0x3C).cast::<u32>().read_unaligned() as usize;
            // Past the 4-byte signature and the 20-byte file header, the
            // optional header holds `SizeOfImage` at +56.
            (base as *const u8)
                .add(pe + 24 + 56)
                .cast::<u32>()
                .read_unaligned() as usize
        };
        self.set(base, size);
    }

    fn set(&self, base: usize, size: usize) {
        self.size.store(size, Ordering::Relaxed);
        self.base.store(base, Ordering::Release);
    }

    fn range(&self) -> (usize, usize) {
        (
            self.base.load(Ordering::Acquire),
            self.size.load(Ordering::Relaxed),
        )
    }

    fn offset_of(&self, address: usize) -> Option<usize> {
        let (base, size) = self.range();
        (base != 0 && address >= base && address - base < size).then(|| address - base)
    }
}

/// This DLL and the sim's exe.
static OWN: Image = Image::unknown();
static EXE: Image = Image::unknown();

/// The registered handler, for [`remove`].
static HANDLER: AtomicPtr<c_void> = AtomicPtr::new(std::ptr::null_mut());
/// The thread inside the handler, to stop a fault of its own recursing.
static HANDLING: AtomicU32 = AtomicU32::new(0);

/// Threads that can be announced at once. The core's guarded reads run on
/// the sim's update thread and, around an inject or an unload, on a thread
/// of the core's own; the rest is room. With all of them taken an
/// announcement is not made, and a fault it would have covered is listed.
const ANNOUNCERS: usize = 8;
/// The ids of the threads that may fault on purpose, 0 where there is none.
type Announced = [AtomicU32; ANNOUNCERS];

/// The shared [`Announced`], or null while it is not mapped.
static GUARD: AtomicPtr<Announced> = AtomicPtr::new(std::ptr::null_mut());
/// Its section handle and view, for [`remove`].
static GUARD_MAPPING: Mutex<Option<(usize, usize)>> = Mutex::new(None);

/// Records where this DLL and the exe are, for [`describe_modules`] and the
/// handler. Call before either.
pub(crate) fn locate(module: usize) {
    OWN.locate(module);
    if let Ok(exe) = unsafe { GetModuleHandleW(None) } {
        EXE.locate(exe.0 as usize);
    }
}

/// The second header line of the breadcrumb file: where the images are, so
/// a raw address in a line can be placed by hand.
pub(crate) fn describe_modules() -> String {
    let (own, own_size) = OWN.range();
    let (exe, exe_size) = EXE.range();
    format!("modules own={own:#x}+{own_size:#x} exe={exe:#x}+{exe_size:#x}")
}

/// Maps the announcements and registers the handler.
pub(crate) fn install() {
    open_guard();
    if !HANDLER.load(Ordering::Acquire).is_null() {
        return;
    }
    // Last in the chain: a handler that resumes execution (someone's own
    // recovery) then never reaches us, and what it handled is not a crash.
    let handle = unsafe { AddVectoredExceptionHandler(0, Some(on_exception)) };
    HANDLER.store(handle, Ordering::Release);
}

/// Unregisters the handler and unmaps the announcements. A handler call
/// already running on another thread may outlive this by a few
/// instructions: wait a moment before unloading the DLL.
pub(crate) fn remove() {
    let handle = HANDLER.swap(std::ptr::null_mut(), Ordering::AcqRel);
    if !handle.is_null() {
        unsafe { RemoveVectoredExceptionHandler(handle) };
    }
    close_guard();
}

fn open_guard() {
    let Ok(mut mapping) = GUARD_MAPPING.lock() else {
        return;
    };
    if mapping.is_some() {
        return;
    }
    // Not the name of the one-word section builds before this one made:
    // one of those may be loaded in the same sim, and the two layouts
    // must not be taken for each other.
    let name: Vec<u16> = format!("Local\\InfinityViewports.{}.expected", unsafe {
        GetCurrentProcessId()
    })
    .encode_utf16()
    .chain(std::iter::once(0))
    .collect();
    unsafe {
        // Created by whichever DLL gets here first, opened by the other.
        let Ok(section) = CreateFileMappingW(
            INVALID_HANDLE_VALUE,
            None,
            PAGE_READWRITE,
            0,
            size_of::<Announced>() as u32,
            PCWSTR(name.as_ptr()),
        ) else {
            return;
        };
        let view = MapViewOfFile(section, FILE_MAP_ALL_ACCESS, 0, 0, size_of::<Announced>());
        if view.Value.is_null() {
            let _ = CloseHandle(section);
            return;
        }
        *mapping = Some((section.0 as usize, view.Value as usize));
        GUARD.store(view.Value.cast(), Ordering::Release);
    }
}

fn close_guard() {
    let Some((section, view)) = GUARD_MAPPING.lock().ok().and_then(|mut m| m.take()) else {
        return;
    };
    GUARD.store(std::ptr::null_mut(), Ordering::Release);
    unsafe {
        let _ = UnmapViewOfFile(MEMORY_MAPPED_VIEW_ADDRESS {
            Value: view as *mut _,
        });
        let _ = CloseHandle(HANDLE(section as *mut _));
    }
}

/// Held around code that may fault on purpose and catches the fault itself
/// (a guarded read of sim memory).
pub struct ExpectedFault {
    /// Which announcement this holds, when one could be made.
    slot: Option<usize>,
    /// An announcement is its thread's: it is not handed to another.
    _thread: PhantomData<*const ()>,
}

/// The mapped announcements, if they are mapped.
fn announced() -> Option<&'static Announced> {
    // SAFETY: a non-null pointer stays mapped until `remove`, which runs
    // once no other thread is in this DLL's code.
    unsafe { GUARD.load(Ordering::Acquire).as_ref() }
}

/// Announces that this thread may fault until the returned value drops.
///
/// Any thread may, and several at once ([`ANNOUNCERS`]): each takes a free
/// place and gives back its own, so one thread's guarded read ending does
/// not uncover another's that is still running.
pub fn expect_fault() -> ExpectedFault {
    let thread = unsafe { GetCurrentThreadId() };
    let slot = announced().and_then(|slots| {
        slots.iter().position(|slot| {
            slot.compare_exchange(0, thread, Ordering::AcqRel, Ordering::Relaxed)
                .is_ok()
        })
    });
    ExpectedFault {
        slot,
        _thread: PhantomData,
    }
}

impl Drop for ExpectedFault {
    fn drop(&mut self) {
        // Through the mapping as it is now: once it is unmapped there is
        // nothing left to withdraw.
        if let Some(slot) = self.slot.and_then(|at| announced()?.get(at)) {
            slot.store(0, Ordering::Release);
        }
    }
}

fn expected_on(thread: u32) -> bool {
    announced().is_some_and(|slots| {
        slots
            .iter()
            .any(|slot| slot.load(Ordering::Acquire) == thread)
    })
}

const ACCESS_VIOLATION: u32 = 0xC000_0005;

/// The exceptions a crash is made of. Everything else (C++ exceptions,
/// debugger chatter, guard pages) is ordinary control flow somewhere.
fn fatal_name(code: u32) -> Option<&'static str> {
    Some(match code {
        ACCESS_VIOLATION => "access violation",
        0xC000_0006 => "in-page error",
        0xC000_001D => "illegal instruction",
        0xC000_0025 => "noncontinuable exception",
        0xC000_008C => "array bounds exceeded",
        0xC000_0094 => "integer divide by zero",
        0xC000_0096 => "privileged instruction",
        0xC000_00FD => "stack overflow",
        0xC000_0374 => "heap corruption",
        0xC000_0409 => "fail fast",
        0xC000_0420 => "assertion failure",
        _ => return None,
    })
}

/// An address as `exe+0x…` or `own+0x…` when it is in one of the two images
/// we know, otherwise as it is.
struct Place(usize);

impl fmt::Display for Place {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if let Some(offset) = EXE.offset_of(self.0) {
            write!(f, "exe+{offset:#x}")
        } else if let Some(offset) = OWN.offset_of(self.0) {
            write!(f, "own+{offset:#x}")
        } else {
            write!(f, "{:#x}", self.0)
        }
    }
}

/// The handler. Always continues the search.
///
/// Runs on the faulting thread, possibly with very little stack left and
/// with the process in any state: no allocation, no lock, no panic.
unsafe extern "system" fn on_exception(info: *mut EXCEPTION_POINTERS) -> i32 {
    const CONTINUE_SEARCH: i32 = 0;
    // SAFETY: the OS passes valid pointers; null is checked anyway.
    let Some(record) =
        (unsafe { info.as_ref() }).and_then(|info| unsafe { info.ExceptionRecord.as_ref() })
    else {
        return CONTINUE_SEARCH;
    };
    let code = record.ExceptionCode.0 as u32;
    let Some(name) = fatal_name(code) else {
        return CONTINUE_SEARCH;
    };
    let thread = unsafe { GetCurrentThreadId() };
    if expected_on(thread) {
        return CONTINUE_SEARCH;
    }
    // A fault while writing the line below would come straight back here.
    if HANDLING.swap(thread, Ordering::AcqRel) == thread {
        return CONTINUE_SEARCH;
    }
    let at = Place(record.ExceptionAddress as usize);
    // An access violation says what it did to which address.
    let touched = (code == ACCESS_VIOLATION && record.NumberParameters >= 2).then(|| {
        let how = match record.ExceptionInformation[0] {
            0 => "reading",
            1 => "writing",
            8 => "executing",
            _ => "touching",
        };
        (how, record.ExceptionInformation[1])
    });
    match touched {
        Some((how, address)) => crumbs::write(
            Ring::Faults,
            format_args!("{code:#010x} {name} at {at} {how} {address:#x}"),
        ),
        None => crumbs::write(Ring::Faults, format_args!("{code:#010x} {name} at {at}")),
    }
    let _ = HANDLING.compare_exchange(thread, 0, Ordering::AcqRel, Ordering::Relaxed);
    CONTINUE_SEARCH
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_crash_exceptions_are_listed() {
        assert_eq!(fatal_name(0xC000_0005), Some("access violation"));
        // A C++ throw, a debugger string and a stack guard page are not.
        assert_eq!(fatal_name(0xE06D_7363), None);
        assert_eq!(fatal_name(0x4001_0006), None);
        assert_eq!(fatal_name(0x8000_0001), None);
    }

    #[test]
    fn each_thread_announces_and_withdraws_its_own_fault() {
        open_guard();
        let here = unsafe { GetCurrentThreadId() };
        assert!(!expected_on(here));
        let outer = expect_fault();
        assert!(expected_on(here));

        // Another thread's announcement comes and goes without touching
        // this one's.
        let other = std::thread::spawn(|| {
            let thread = unsafe { GetCurrentThreadId() };
            let expected = expect_fault();
            let during = expected_on(thread);
            drop(expected);
            (thread, during, expected_on(thread))
        });
        let (other, during, after) = other.join().unwrap();
        assert!(during && !after);
        assert!(expected_on(here) && !expected_on(other));

        // One inside another on the same thread: the inner one ending
        // leaves the outer in place.
        drop(expect_fault());
        assert!(expected_on(here));
        drop(outer);
        assert!(!expected_on(here));

        // More than there is room for: the extra ones announce nothing,
        // and what was announced is withdrawn all the same.
        let many: Vec<ExpectedFault> = (0..ANNOUNCERS + 2).map(|_| expect_fault()).collect();
        assert_eq!(many.iter().filter(|e| e.slot.is_some()).count(), ANNOUNCERS);
        drop(many);
        assert!(!expected_on(here));
    }

    #[test]
    fn addresses_are_named_by_image() {
        let image = Image::unknown();
        assert_eq!(image.offset_of(0x1000), None);
        image.set(0x7000_0000, 0x2000);
        assert_eq!(image.offset_of(0x7000_0010), Some(0x10));
        assert_eq!(image.offset_of(0x7000_2000), None);
        assert_eq!(image.offset_of(0x6FFF_FFFF), None);
    }

    #[test]
    fn an_image_knows_its_own_size() {
        // The test executable is a loaded image like any other.
        let exe = unsafe { GetModuleHandleW(None) }.unwrap().0 as usize;
        let image = Image::unknown();
        image.locate(exe);
        let here = an_image_knows_its_own_size as *const () as usize;
        assert!(image.offset_of(here).is_some());
    }
}
