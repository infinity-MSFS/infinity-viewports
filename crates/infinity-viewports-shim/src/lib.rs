// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

#![cfg_attr(not(all(windows, target_env = "msvc")), allow(unused))]

#[cfg(all(windows, target_env = "msvc"))]
mod ffi {
    use core::ffi::c_void;
    unsafe extern "C" {
        pub fn infinity_viewports_guarded_read(
            dst: *mut c_void,
            src: *const c_void,
            len: usize,
        ) -> i32;
        pub fn infinity_viewports_guarded_read_ptr(
            src: *const c_void,
            out: *mut *mut c_void,
        ) -> i32;
        pub fn infinity_viewports_guarded_call2(
            fn_: extern "C" fn(*mut c_void, *mut c_void),
            rcx: *mut c_void,
            rdx: *mut c_void,
        ) -> i32;
        pub fn infinity_viewports_guarded_call2_ret(
            fn_: extern "C" fn(*mut c_void, *mut c_void) -> u64,
            rcx: *mut c_void,
            rdx: *mut c_void,
            out: *mut u64,
        ) -> i32;
        pub fn infinity_viewports_guarded_write(
            dst: *mut c_void,
            src: *const c_void,
            len: usize,
        ) -> i32;
        pub fn infinity_viewports_guarded_call1(
            fn_: extern "C" fn(*mut c_void),
            rcx: *mut c_void,
        ) -> i32;
        pub fn infinity_viewports_guarded_call1_ret(
            fn_: extern "C" fn(*mut c_void) -> *mut c_void,
            rcx: *mut c_void,
            out: *mut *mut c_void,
        ) -> i32;
        pub fn infinity_viewports_guarded_activate(
            fn_: extern "C" fn(*mut c_void, u64, i32),
            mgr: *mut c_void,
            id: u64,
            open: i32,
        ) -> i32;
        pub fn infinity_viewports_guarded_set_fov(
            fn_: extern "C" fn(*mut c_void, f32),
            camera: *mut c_void,
            fov: f32,
        ) -> i32;
        pub fn infinity_viewports_last_fault(
            code: *mut u32,
            address: *mut *mut c_void,
            data: *mut *mut c_void,
        );
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Faulted;

pub type Guarded<T> = Result<T, Faulted>;

/// Set by the first fault inside an engine CALL; from then on every guarded
/// call refuses without calling.
///
/// A fault in a read means a bad pointer and nothing else: the read is
/// abandoned and the engine never knew. A fault in a call is different: the
/// engine was part-way through its own work, maybe holding a lock or with a
/// list half-updated, and the SEH unwind ran none of its cleanup. Calling it
/// again (closing or erasing the entry it was building) is what turns one
/// caught fault into a crash some seconds later. So the first one stops all
/// engine calls from this module for the life of the process.
///
/// What counts as a fault differs too (`csrc/seh_shim.c`). A read or write
/// catches only what a bad pointer raises: an access violation, an in-page
/// error, a guard page (which it sets again for its owner). A call catches
/// every exception the engine raises, of any kind, because none can be
/// carried past the hook's thunk; after a stack overflow it also gives the
/// thread its stack guard back.
static CALLS_POISONED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// An engine call has faulted in this process; no more are made.
pub fn engine_calls_poisoned() -> bool {
    CALLS_POISONED.load(core::sync::atomic::Ordering::Acquire)
}

/// Where the last engine call faulted.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FaultInfo {
    /// NTSTATUS, e.g. `0xC0000005` for an access violation.
    pub code: u32,
    /// The faulting instruction.
    pub address: usize,
    /// For an access violation, the address it touched.
    pub data: usize,
}

impl core::fmt::Display for FaultInfo {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "exception {:#010x} at {:#x} (data {:#x})",
            self.code, self.address, self.data
        )
    }
}

#[cfg(all(windows, target_env = "msvc"))]
pub fn last_fault() -> Option<FaultInfo> {
    let (mut code, mut address, mut data) = (0u32, core::ptr::null_mut(), core::ptr::null_mut());
    unsafe { ffi::infinity_viewports_last_fault(&mut code, &mut address, &mut data) };
    (code != 0).then_some(FaultInfo {
        code,
        address: address as usize,
        data: data as usize,
    })
}

#[cfg(not(all(windows, target_env = "msvc")))]
pub fn last_fault() -> Option<FaultInfo> {
    None
}

/// Runs one guarded engine call unless calls are poisoned, and poisons them
/// if it faults.
#[cfg(all(windows, target_env = "msvc"))]
fn engine_call(call: impl FnOnce() -> i32) -> Guarded<()> {
    if engine_calls_poisoned() {
        return Err(Faulted);
    }
    if call() != 0 {
        Ok(())
    } else {
        CALLS_POISONED.store(true, core::sync::atomic::Ordering::Release);
        Err(Faulted)
    }
}

// A read or write through a stale pointer faults on purpose and is caught
// here. `expect_fault` keeps those out of the breadcrumb file's list of
// faults, which is for the ones nobody planned. A fault inside an engine
// call is not announced: that one belongs on the list.

#[cfg(all(windows, target_env = "msvc"))]
pub unsafe fn guarded_read(dst: &mut [u8], src: *const u8) -> Guarded<()> {
    let _expected = infinity_viewports_diag::fault::expect_fault();
    let ok = unsafe {
        ffi::infinity_viewports_guarded_read(dst.as_mut_ptr().cast(), src.cast(), dst.len())
    };
    if ok != 0 { Ok(()) } else { Err(Faulted) }
}

#[cfg(all(windows, target_env = "msvc"))]
pub unsafe fn guarded_read_ptr(src: *const u8) -> Guarded<usize> {
    let _expected = infinity_viewports_diag::fault::expect_fault();
    let mut out: *mut core::ffi::c_void = core::ptr::null_mut();
    let ok = unsafe { ffi::infinity_viewports_guarded_read_ptr(src.cast(), &mut out) };
    if ok != 0 {
        Ok(out as usize)
    } else {
        Err(Faulted)
    }
}

#[cfg(all(windows, target_env = "msvc"))]
pub unsafe fn guarded_call2(
    fn_: extern "C" fn(*mut core::ffi::c_void, *mut core::ffi::c_void),
    rcx: *mut core::ffi::c_void,
    rdx: *mut core::ffi::c_void,
) -> Guarded<()> {
    engine_call(|| unsafe { ffi::infinity_viewports_guarded_call2(fn_, rcx, rdx) })?;
    Ok(())
}

#[cfg(all(windows, target_env = "msvc"))]
pub unsafe fn guarded_call2_ret(
    fn_: extern "C" fn(*mut core::ffi::c_void, *mut core::ffi::c_void) -> u64,
    rcx: *mut core::ffi::c_void,
    rdx: *mut core::ffi::c_void,
) -> Guarded<u64> {
    let mut out = 0u64;
    engine_call(|| unsafe { ffi::infinity_viewports_guarded_call2_ret(fn_, rcx, rdx, &mut out) })?;
    Ok(out)
}

#[cfg(all(windows, target_env = "msvc"))]
pub unsafe fn guarded_write(dst: *mut u8, src: &[u8]) -> Guarded<()> {
    let _expected = infinity_viewports_diag::fault::expect_fault();
    let ok = unsafe {
        ffi::infinity_viewports_guarded_write(dst.cast(), src.as_ptr().cast(), src.len())
    };
    if ok != 0 { Ok(()) } else { Err(Faulted) }
}

#[cfg(all(windows, target_env = "msvc"))]
pub unsafe fn guarded_call1(
    fn_: extern "C" fn(*mut core::ffi::c_void),
    rcx: *mut core::ffi::c_void,
) -> Guarded<()> {
    engine_call(|| unsafe { ffi::infinity_viewports_guarded_call1(fn_, rcx) })?;
    Ok(())
}

#[cfg(all(windows, target_env = "msvc"))]
pub unsafe fn guarded_call1_ret(
    fn_: extern "C" fn(*mut core::ffi::c_void) -> *mut core::ffi::c_void,
    rcx: *mut core::ffi::c_void,
) -> Guarded<*mut core::ffi::c_void> {
    let mut out = core::ptr::null_mut();
    engine_call(|| unsafe { ffi::infinity_viewports_guarded_call1_ret(fn_, rcx, &mut out) })?;
    Ok(out)
}

#[cfg(all(windows, target_env = "msvc"))]
pub unsafe fn guarded_activate(
    fn_: extern "C" fn(*mut core::ffi::c_void, u64, i32),
    mgr: *mut core::ffi::c_void,
    id: u64,
    open: bool,
) -> Guarded<()> {
    engine_call(|| unsafe {
        ffi::infinity_viewports_guarded_activate(fn_, mgr, id, i32::from(open))
    })?;
    Ok(())
}

#[cfg(all(windows, target_env = "msvc"))]
pub unsafe fn guarded_set_fov(
    fn_: extern "C" fn(*mut core::ffi::c_void, f32),
    camera: *mut core::ffi::c_void,
    fov: f32,
) -> Guarded<()> {
    engine_call(|| unsafe { ffi::infinity_viewports_guarded_set_fov(fn_, camera, fov) })?;
    Ok(())
}

#[cfg(not(all(windows, target_env = "msvc")))]
mod fallback {
    use super::{Faulted, Guarded};
    use core::ffi::c_void;

    pub unsafe fn guarded_read(_dst: &mut [u8], _src: *const u8) -> Guarded<()> {
        Err(Faulted)
    }
    pub unsafe fn guarded_read_ptr(_src: *const u8) -> Guarded<usize> {
        Err(Faulted)
    }
    pub unsafe fn guarded_call2(
        _fn: extern "C" fn(*mut c_void, *mut c_void),
        _rcx: *mut c_void,
        _rdx: *mut c_void,
    ) -> Guarded<()> {
        Err(Faulted)
    }
    pub unsafe fn guarded_call2_ret(
        _fn: extern "C" fn(*mut c_void, *mut c_void) -> u64,
        _rcx: *mut c_void,
        _rdx: *mut c_void,
    ) -> Guarded<u64> {
        Err(Faulted)
    }
    pub unsafe fn guarded_write(_dst: *mut u8, _src: &[u8]) -> Guarded<()> {
        Err(Faulted)
    }
    pub unsafe fn guarded_call1(_fn: extern "C" fn(*mut c_void), _rcx: *mut c_void) -> Guarded<()> {
        Err(Faulted)
    }
    pub unsafe fn guarded_call1_ret(
        _fn: extern "C" fn(*mut c_void) -> *mut c_void,
        _rcx: *mut c_void,
    ) -> Guarded<*mut c_void> {
        Err(Faulted)
    }
    pub unsafe fn guarded_activate(
        _fn: extern "C" fn(*mut c_void, u64, i32),
        _mgr: *mut c_void,
        _id: u64,
        _open: bool,
    ) -> Guarded<()> {
        Err(Faulted)
    }
    pub unsafe fn guarded_set_fov(
        _fn: extern "C" fn(*mut c_void, f32),
        _camera: *mut c_void,
        _fov: f32,
    ) -> Guarded<()> {
        Err(Faulted)
    }
}

#[cfg(not(all(windows, target_env = "msvc")))]
pub use fallback::*;

#[cfg(all(test, windows, target_env = "msvc"))]
mod tests {
    use super::*;
    use core::ffi::c_void;

    const ACCESS_VIOLATION: u32 = 0xC000_0005;
    const STACK_OVERFLOW: u32 = 0xC000_00FD;
    const MEM_COMMIT: u32 = 0x1000;
    const MEM_RESERVE: u32 = 0x2000;
    const MEM_RELEASE: u32 = 0x8000;
    const PAGE_READWRITE: u32 = 0x04;
    const PAGE_GUARD: u32 = 0x100;

    #[repr(C)]
    struct MemoryBasicInformation {
        base_address: *mut c_void,
        allocation_base: *mut c_void,
        allocation_protect: u32,
        partition_id: u16,
        region_size: usize,
        state: u32,
        protect: u32,
        kind: u32,
    }

    unsafe extern "system" {
        fn VirtualAlloc(addr: *mut c_void, size: usize, kind: u32, protect: u32) -> *mut c_void;
        fn VirtualFree(addr: *mut c_void, size: usize, kind: u32) -> i32;
        fn VirtualQuery(
            addr: *const c_void,
            info: *mut MemoryBasicInformation,
            len: usize,
        ) -> usize;
        fn RaiseException(code: u32, flags: u32, count: u32, args: *const usize);
    }

    fn protection(page: *const c_void) -> u32 {
        let mut info = core::mem::MaybeUninit::<MemoryBasicInformation>::zeroed();
        let len = size_of::<MemoryBasicInformation>();
        assert_eq!(unsafe { VirtualQuery(page, info.as_mut_ptr(), len) }, len);
        unsafe { info.assume_init() }.protect
    }

    #[test]
    fn a_read_through_a_bad_pointer_fails_and_a_good_one_reads() {
        let value = 0x1122_3344_5566_7788u64;
        let mut got = [0u8; 8];
        unsafe { guarded_read(&mut got, (&raw const value).cast()) }.unwrap();
        assert_eq!(u64::from_ne_bytes(got), value);
        assert_eq!(
            unsafe { guarded_read(&mut got, 0x10 as *const u8) },
            Err(Faulted)
        );
        assert_eq!(unsafe { guarded_read_ptr(0x10 as *const u8) }, Err(Faulted));
        assert_eq!(
            unsafe { guarded_write(0x10 as *mut u8, &got) },
            Err(Faulted)
        );
        // A bad pointer is not the engine's fault: calls go on.
        assert!(!engine_calls_poisoned());
    }

    #[test]
    fn a_guard_page_read_by_mistake_is_set_again() {
        unsafe {
            let page = VirtualAlloc(
                core::ptr::null_mut(),
                4096,
                MEM_COMMIT | MEM_RESERVE,
                PAGE_READWRITE | PAGE_GUARD,
            );
            assert!(!page.is_null());
            let mut got = [0u8; 8];
            // Twice: the first touch would have used the guard up.
            for _ in 0..2 {
                assert_eq!(guarded_read(&mut got, page.cast()), Err(Faulted));
                assert_eq!(protection(page), PAGE_READWRITE | PAGE_GUARD);
            }
            assert_ne!(VirtualFree(page, 0, MEM_RELEASE), 0);
        }
    }

    extern "C" fn raise(code: *mut c_void) {
        unsafe { RaiseException(code as usize as u32, 0, 0, core::ptr::null()) };
    }

    /// Calls itself until the stack runs out.
    #[allow(unconditional_recursion)]
    extern "C" fn dive(depth: *mut c_void) {
        let mut frame = [depth as usize as u8; 1024];
        core::hint::black_box(&mut frame);
        dive(depth.wrapping_byte_add(1));
        // Used after the call, so the call is not turned into a jump.
        core::hint::black_box(&mut frame);
    }

    /// One test for everything that reads the shim's record of the last
    /// call fault: there is one record.
    ///
    /// These go to the C functions directly: the Rust wrappers stop every
    /// later call after the first fault, for the whole process.
    #[test]
    fn a_call_catches_whatever_the_callee_raises() {
        unsafe {
            // Not only access violations: an exception of the callee's own
            // (a C++ throw is one of these) cannot leave through the hook.
            let thrown = 0xE06D_7363u32;
            assert_eq!(
                ffi::infinity_viewports_guarded_call1(raise, thrown as usize as *mut c_void),
                0
            );
            assert_eq!(last_fault().map(|f| f.code), Some(thrown));

            extern "C" fn poke(at: *mut c_void) {
                unsafe { at.cast::<u8>().write_volatile(1) };
            }
            assert_eq!(
                ffi::infinity_viewports_guarded_call1(poke, 0x10 as *mut c_void),
                0
            );
            let fault = last_fault().unwrap();
            assert_eq!((fault.code, fault.data), (ACCESS_VIOLATION, 0x10));
        }

        // A stack overflow, twice on one thread. The second is only a
        // stack overflow again if the first left the guard page as it
        // found it; without that it is an access violation, or the end of
        // the process. The runtime prints that the thread overflowed its
        // stack each time: it did, and was caught.
        let codes = std::thread::Builder::new()
            .name("overflows-on-purpose".into())
            .stack_size(256 * 1024)
            .spawn(|| {
                let mut codes = Vec::new();
                for _ in 0..2 {
                    let caught = unsafe {
                        ffi::infinity_viewports_guarded_call1(dive, core::ptr::null_mut())
                    };
                    assert_eq!(caught, 0);
                    codes.push(last_fault().map(|f| f.code));
                }
                codes
            })
            .unwrap()
            .join()
            .unwrap();
        assert_eq!(codes, [Some(STACK_OVERFLOW), Some(STACK_OVERFLOW)]);
    }
}
