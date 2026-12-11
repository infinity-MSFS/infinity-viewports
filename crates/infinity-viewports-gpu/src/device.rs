// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! Whether the sim's D3D12 device is still alive.
//!
//! A removed device (a hung GPU, a driver fault, a reset) ends the sim a
//! moment later, and the reason the device gives is the first thing a crash
//! report needs: it says whether the GPU died, and how, where the sim itself
//! only shows a generic error. The copy helpers ask before each copy they
//! record and record nothing once the device is gone; the bridge's service
//! thread asks on its own clock and logs the answer.

use std::sync::Mutex;
use std::sync::atomic::{AtomicI32, Ordering};

use infinity_viewports_diag::event;
use windows::Win32::Graphics::Direct3D12::ID3D12Device;

/// The device the copies are recorded on, kept to be asked later. The sim
/// has one; the first one seen is kept.
static DEVICE: Mutex<Option<ID3D12Device>> = Mutex::new(None);
/// The removal reason (an `HRESULT`), 0 while the device is alive.
static REMOVED: AtomicI32 = AtomicI32::new(0);

/// Whether a device was found removed. One atomic load: the hooks ask on
/// every call.
pub fn removed() -> bool {
    REMOVED.load(Ordering::Relaxed) != 0
}

/// Asks `device` whether it is still alive, remembering it for
/// [`removed_reason`] and recording the reason when it is not.
///
/// Called from the sim's render threads: never blocks.
pub(crate) fn alive(device: &ID3D12Device) -> bool {
    if removed() {
        return false;
    }
    if let Ok(mut kept) = DEVICE.try_lock()
        && kept.is_none()
    {
        *kept = Some(device.clone());
    }
    check(device)
}

fn check(device: &ID3D12Device) -> bool {
    match unsafe { device.GetDeviceRemovedReason() } {
        Ok(()) => true,
        Err(err) => {
            let reason = err.code().0;
            // The first to notice leaves the breadcrumb.
            if REMOVED
                .compare_exchange(0, reason, Ordering::AcqRel, Ordering::Relaxed)
                .is_ok()
            {
                event!(
                    "the sim's D3D12 device was removed: {:#010x} {}",
                    reason as u32,
                    reason_name(reason)
                );
            }
            false
        }
    }
}

/// The reason the sim's device was removed, once it has been. Asks the
/// device again, so this notices a removal that happened while nothing was
/// being copied.
pub fn removed_reason() -> Option<i32> {
    if !removed() {
        // Cloned out so the device is not asked under the lock.
        let device = DEVICE.lock().ok().and_then(|kept| kept.clone())?;
        if check(&device) {
            return None;
        }
    }
    Some(REMOVED.load(Ordering::Acquire))
}

/// The name of a device-removal reason, as the DXGI headers spell it.
pub fn reason_name(reason: i32) -> &'static str {
    match reason as u32 {
        0x887A_0001 => "DXGI_ERROR_INVALID_CALL",
        0x887A_0005 => "DXGI_ERROR_DEVICE_REMOVED",
        0x887A_0006 => "DXGI_ERROR_DEVICE_HUNG",
        0x887A_0007 => "DXGI_ERROR_DEVICE_RESET",
        0x887A_0020 => "DXGI_ERROR_DRIVER_INTERNAL_ERROR",
        0x8007_000E => "E_OUTOFMEMORY",
        _ => "an unlisted reason",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn removal_reasons_are_named() {
        assert_eq!(
            reason_name(0x887A_0006_u32 as i32),
            "DXGI_ERROR_DEVICE_HUNG"
        );
        assert_eq!(
            reason_name(0x887A_0005_u32 as i32),
            "DXGI_ERROR_DEVICE_REMOVED"
        );
        assert_eq!(reason_name(-1), "an unlisted reason");
    }
}
