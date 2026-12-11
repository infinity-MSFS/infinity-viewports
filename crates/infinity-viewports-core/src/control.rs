// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! The core's side of the two blocks it shares with the host: the camera
//! block (the host's settings in, the view's status out) and the aircraft
//! pose.

use std::iter::once;

use infinity_viewports_protocol::{
    AircraftPose, CameraBlock, CameraControl, CameraStatus, PoseBlock,
};
use windows::Win32::Foundation::{CloseHandle, HANDLE, INVALID_HANDLE_VALUE};
use windows::Win32::System::Memory::{
    CreateFileMappingW, FILE_MAP_ALL_ACCESS, MEMORY_MAPPED_VIEW_ADDRESS, MapViewOfFile,
    PAGE_READWRITE, UnmapViewOfFile,
};
use windows::Win32::System::Threading::GetCurrentProcessId;
use windows::core::PCWSTR;

/// One mapped block: the section handle and the view, as addresses.
struct Mapping {
    section: usize,
    view: usize,
}

/// The blocks, mapped for as long as this lives.
///
/// They are given back when it drops, so a core that unloads leaves no
/// handle behind. With the host's own handle closed too (it closes it
/// before asking for the unload) the block then goes, and the next core
/// starts from an empty status rather than the last one's "stopped".
pub struct Share {
    camera: Option<Mapping>,
    pose: Option<Mapping>,
    last: CameraControl,
}

unsafe impl Send for Share {}

impl Share {
    pub fn create() -> Share {
        Share {
            camera: open_mapping(
                infinity_viewports_protocol::camera_block_name,
                CameraBlock::SIZE,
            ),
            pose: open_mapping(
                infinity_viewports_protocol::pose_block_name,
                PoseBlock::SIZE,
            ),
            last: CameraControl::stock(),
        }
    }

    pub fn read(&mut self) -> CameraControl {
        let Some(block) = self.block() else {
            return self.last;
        };
        let value = unsafe {
            let payload = core::ptr::addr_of!((*block).control);
            (*block).control_lock.read(payload, 8)
        };
        if let Some(value) = value.filter(|c| c.valid()) {
            self.last = value.sanitized();
        }
        self.last
    }

    pub fn read_pose(&self) -> AircraftPose {
        let Some(pose) = &self.pose else {
            return AircraftPose::absent();
        };
        let block = pose.view as *const PoseBlock;
        unsafe {
            let payload = core::ptr::addr_of!((*block).pose);
            (*block)
                .lock
                .read(payload, 8)
                .unwrap_or_else(AircraftPose::absent)
        }
    }

    pub fn publish(&self, status: CameraStatus) {
        let Some(block) = self.block() else {
            return;
        };
        unsafe {
            let payload = core::ptr::addr_of_mut!((*block).status);
            (*block).status_lock.write(payload, status);
        }
    }

    fn block(&self) -> Option<*mut CameraBlock> {
        self.camera.as_ref().map(|m| m.view as *mut CameraBlock)
    }
}

impl Drop for Share {
    fn drop(&mut self) {
        for mapping in [self.camera.take(), self.pose.take()].into_iter().flatten() {
            unsafe {
                let _ = UnmapViewOfFile(MEMORY_MAPPED_VIEW_ADDRESS {
                    Value: mapping.view as *mut _,
                });
                let _ = CloseHandle(HANDLE(mapping.section as *mut _));
            }
        }
    }
}

fn open_mapping(name_of: fn(u32, &mut [u8]) -> Option<usize>, size: u32) -> Option<Mapping> {
    let pid = unsafe { GetCurrentProcessId() };
    let mut name_buf = [0u8; 80];
    let n = name_of(pid, &mut name_buf)?;
    let wide: Vec<u16> = std::str::from_utf8(&name_buf[..n])
        .ok()?
        .encode_utf16()
        .chain(once(0))
        .collect();
    unsafe {
        let section = CreateFileMappingW(
            INVALID_HANDLE_VALUE,
            None,
            PAGE_READWRITE,
            0,
            size,
            PCWSTR(wide.as_ptr()),
        )
        .ok()?;
        let view = MapViewOfFile(section, FILE_MAP_ALL_ACCESS, 0, 0, size as usize);
        if view.Value.is_null() {
            let _ = CloseHandle(section);
            return None;
        }
        Some(Mapping {
            section: section.0 as usize,
            view: view.Value as usize,
        })
    }
}
