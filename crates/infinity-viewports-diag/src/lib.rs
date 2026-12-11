// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! What the injected DLLs leave behind for whoever has to explain a sim
//! crash: a log, a breadcrumb file and a record of the fault.
//!
//! Both DLLs run inside the sim, where the usual way of learning what went
//! wrong (the process's own last words) does not exist: the sim dies on some
//! instruction and takes every buffer with it. So everything here is built
//! to already be on disk at that moment.
//!
//! - [`log::LogFile`] writes each line straight to the OS, stamped with the
//!   UTC time and the thread.
//! - [`crumbs`] is a small file mapped into memory. A breadcrumb is one
//!   memory write, cheap enough for a render thread, and the OS writes the
//!   mapped pages out even when the process is killed.
//! - [`fault`] is a vectored exception handler that adds the faulting
//!   address to that same file without allocating.
//!
//! Each DLL links its own copy of this crate and so has its own files, next
//! to itself: `infinity_viewports_<component>.log` and `.crumbs`.

mod clock;
pub mod crumbs;
pub mod fault;
mod line;
pub mod log;

use std::ffi::c_void;
use std::os::windows::ffi::OsStringExt;
use std::path::PathBuf;

use windows::Win32::Foundation::HMODULE;
use windows::Win32::System::LibraryLoader::GetModuleFileNameW;
use windows::Win32::System::Threading::GetCurrentProcessId;

pub use clock::{Utc, now};

/// Crate version and the git revision the DLL was built from.
pub const BUILD: &str = concat!(
    env!("CARGO_PKG_VERSION"),
    "+",
    env!("INFINITY_VIEWPORTS_REV")
);

/// Path of the loaded module `module` (an `HMODULE` as an address).
pub fn module_path(module: usize) -> Option<PathBuf> {
    if module == 0 {
        return None;
    }
    let mut buf = [0u16; 1024];
    let n = unsafe { GetModuleFileNameW(Some(HMODULE(module as *mut c_void)), &mut buf) };
    let wide = buf.get(..n as usize).filter(|w| !w.is_empty())?;
    Some(PathBuf::from(std::ffi::OsString::from_wide(wide)))
}

/// `infinity_viewports_<component>.<extension>` next to the DLL `module`.
pub fn sibling(module: usize, component: &str, extension: &str) -> Option<PathBuf> {
    let mut path = module_path(module)?;
    path.set_file_name(format!("infinity_viewports_{component}.{extension}"));
    Some(path)
}

/// Opens the breadcrumb file for `component` next to the DLL `module` and
/// starts recording faults into it. Returns the file's path, or why there
/// are no breadcrumbs (the DLL works the same without them).
pub fn start(component: &str, module: usize) -> Result<PathBuf, String> {
    let path = sibling(module, component, "crumbs").ok_or("the module has no path")?;
    fault::locate(module);
    // Names the run: the same DLL injected again into the same sim.
    let owner = format!(
        "infinity-viewports {component} {BUILD} in pid {} ",
        unsafe { GetCurrentProcessId() }
    );
    let title = format!("{owner}started {}", now().date_time());
    crumbs::open(&path, &owner, [&title, &fault::describe_modules()])?;
    fault::install();
    Ok(path)
}

/// Stops recording faults and closes the breadcrumb file. Call before the
/// DLL unloads, once no sim thread runs its code, and leave a moment
/// between this and the unload (see [`fault`]). Safe to call twice.
pub fn stop() {
    fault::remove();
    crumbs::close();
}
