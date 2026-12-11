// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! Creation of the host↔bridge shared-memory block, bridge side.
//!
//! The bridge creates the named file mapping (`Local\InfinityViewports.{pid}`,
//! keyed on its own — i.e. the sim's — pid) that the host opens with
//! `OpenFileMappingW`. The mapping is pagefile-backed and OS-zero-filled, so
//! every atomic, seqlock and ring in [`SharedBlock`] starts at its zero value,
//! which is the correct initial state; the service thread stamps the header
//! (`Header::publish`) only once it is ready to serve, after which the host may
//! read it.
//!
//! A [`Mapping`] is closed when it is dropped, and the service thread drops
//! the bridge's two only on the way to unloading the DLL, with the hooks out
//! and nothing of the bridge left running. Until then they stay mapped,
//! whatever else has stopped: a hook still forwarding in a bridge that could
//! not unload must find the memory there. A bridge that never unloads keeps
//! them to the end of the process.
//!
//! The names outlive a bridge that left its mapping open (one that stayed
//! loaded, or a build from before mappings were closed), and for as long as
//! the host has not let go of its own view. A new bridge then gets that
//! section, not a fresh one, and clears it ([`Shared::reused`]).

use std::ffi::c_void;
use std::iter::once;

use windows::Win32::Foundation::{
    CloseHandle, ERROR_ALREADY_EXISTS, GetLastError, HANDLE, INVALID_HANDLE_VALUE,
};
use windows::Win32::System::Memory::{
    CreateFileMappingW, FILE_MAP_ALL_ACCESS, MEMORY_MAPPED_VIEW_ADDRESS, MapViewOfFile,
    PAGE_READWRITE, UnmapViewOfFile,
};
use windows::Win32::System::Threading::GetCurrentProcessId;
use windows::core::PCWSTR;

use infinity_viewports_protocol::{SharedBlock, VideoBlock};

/// A named section this bridge created (or found) and its view. Dropping it
/// unmaps the view and closes the handle.
pub struct Mapping {
    handle: HANDLE,
    view: *mut c_void,
    /// The section was already there under this name.
    existed: bool,
}

// SAFETY: a section handle and a view address are good on any thread of the
// process; what is done through the view is the user's to keep sound.
unsafe impl Send for Mapping {}

impl Mapping {
    /// Creates the pagefile-backed section `name` of `size` bytes, or opens
    /// the one already there, and maps all of it read/write. `None` when
    /// the OS refuses either step (a section left under the name that is
    /// smaller than `size` cannot be mapped).
    fn create(name: &str, size: usize) -> Option<Mapping> {
        let wide: Vec<u16> = name.encode_utf16().chain(once(0)).collect();
        let size_low = u32::try_from(size).ok()?;
        unsafe {
            let handle = CreateFileMappingW(
                INVALID_HANDLE_VALUE,
                None,
                PAGE_READWRITE,
                0,
                size_low,
                PCWSTR(wide.as_ptr()),
            )
            .ok()?;
            // Asked at once: a success leaves this as the only sign that
            // the handle is to an older section.
            let existed = GetLastError() == ERROR_ALREADY_EXISTS;
            let view = MapViewOfFile(handle, FILE_MAP_ALL_ACCESS, 0, 0, size);
            if view.Value.is_null() {
                let _ = CloseHandle(handle);
                return None;
            }
            Some(Mapping {
                handle,
                view: view.Value,
                existed,
            })
        }
    }

    /// Where the section is mapped.
    pub fn addr(&self) -> usize {
        self.view as usize
    }
}

impl Drop for Mapping {
    fn drop(&mut self) {
        unsafe {
            let _ = UnmapViewOfFile(MEMORY_MAPPED_VIEW_ADDRESS { Value: self.view });
            let _ = CloseHandle(self.handle);
        }
    }
}

/// The created, mapped shared block, owned by the bridge.
pub struct Shared {
    pub mapping: Mapping,
    pub pid: u32,
    /// The block was left by an earlier bridge in this sim, and was cleared
    /// to the state a fresh one starts in.
    pub reused: bool,
}

impl Shared {
    pub fn ptr(&self) -> *mut SharedBlock {
        self.mapping.view.cast()
    }
}

/// Create the shared block for this process. Returns `None` if the name could
/// not be formatted or the OS calls failed.
pub fn create() -> Option<Shared> {
    let pid = unsafe { GetCurrentProcessId() };
    let mut name_buf = [0u8; 64];
    let n = infinity_viewports_protocol::shared_name(pid, &mut name_buf)?;
    let name = std::str::from_utf8(&name_buf[..n]).ok()?;
    let mapping = Mapping::create(name, SharedBlock::SIZE as usize)?;
    let reused = mapping.existed;
    if reused {
        // An earlier bridge's header, rings and status: all zero is what a
        // new section holds, and what every reader takes for "not ready".
        // SAFETY: the view is `SharedBlock::SIZE` bytes, mapped read/write.
        unsafe { std::ptr::write_bytes(mapping.view.cast::<u8>(), 0, SharedBlock::SIZE as usize) };
    }
    Some(Shared {
        mapping,
        pid,
        reused,
    })
}

/// Create the larger, on-demand **video** mapping (`Local\InfinityViewports.{pid}
/// .vid`) for the live stream. Pagefile-backed and OS-zero-filled, so the
/// `VideoBlock` header starts zeroed (`seq == 0` = no frame yet); one left by
/// an earlier bridge is not cleared, because the stream stamps the header and
/// starts `seq` from zero each time it starts.
pub fn create_video(pid: u32) -> Option<Mapping> {
    let mut name_buf = [0u8; 80];
    let n = infinity_viewports_protocol::video_name(pid, &mut name_buf)?;
    let name = std::str::from_utf8(&name_buf[..n]).ok()?;
    Mapping::create(name, VideoBlock::SIZE)
}
