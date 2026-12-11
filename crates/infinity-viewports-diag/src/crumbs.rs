// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! Breadcrumbs: what the DLL was doing, written so it outlives the sim.
//!
//! The file is mapped into memory and a breadcrumb is one formatted line
//! copied into it: no system call, no lock, no allocation. The pages belong
//! to the OS's file cache, so they reach the disk even when the sim is
//! killed on the next instruction, and the manager reads the file as soon
//! as it sees the sim gone.
//!
//! The file is plain text with fixed-width lines, in three rings:
//!
//! - **faults**: what [`crate::fault`] caught.
//! - **events**: the rare things (a view created or erased, a stream
//!   started, a hook installed), kept for a long time.
//! - **hot**: the per-frame things (each engine call, each recorded copy),
//!   which would push the events out within a second if they shared a ring.
//!
//! Every line starts with a sequence number shared by all three rings, so a
//! reader sorts the lines to get them back in order; a ring's slots are not
//! in order once it has wrapped.

use std::fmt::{self, Write as _};
use std::fs::File;
use std::io::Read;
use std::os::windows::fs::OpenOptionsExt;
use std::os::windows::io::AsRawHandle;
use std::path::Path;
use std::sync::Mutex;
use std::sync::atomic::{AtomicPtr, AtomicU64, AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use windows::Win32::Foundation::{CloseHandle, HANDLE};
use windows::Win32::System::Memory::{
    CreateFileMappingW, FILE_MAP_ALL_ACCESS, MEMORY_MAPPED_VIEW_ADDRESS, MapViewOfFile,
    PAGE_READWRITE, UnmapViewOfFile,
};
use windows::Win32::System::Threading::GetCurrentThreadId;
use windows::core::PCWSTR;

use crate::line::{LINE, Line};

/// Which ring a breadcrumb goes to (module docs).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ring {
    Faults,
    Events,
    Hot,
}

/// Lines of the file's header: who wrote it, and where the images are.
pub(crate) const HEADER_LINES: usize = 2;
const FAULT_LINES: usize = 16;
const EVENT_LINES: usize = 256;
const HOT_LINES: usize = 256;
/// Header, then each ring under a one-line title.
const TOTAL_LINES: usize = HEADER_LINES + 1 + FAULT_LINES + 1 + EVENT_LINES + 1 + HOT_LINES;
const SIZE: usize = TOTAL_LINES * LINE;

impl Ring {
    const ALL: [Ring; 3] = [Ring::Faults, Ring::Events, Ring::Hot];

    fn title(self) -> &'static str {
        match self {
            Ring::Faults => "== faults ==",
            Ring::Events => "== events ==",
            Ring::Hot => "== hot ==",
        }
    }

    /// Line index of the ring's title; its slots follow.
    fn title_line(self) -> usize {
        match self {
            Ring::Faults => HEADER_LINES,
            Ring::Events => HEADER_LINES + 1 + FAULT_LINES,
            Ring::Hot => HEADER_LINES + 1 + FAULT_LINES + 1 + EVENT_LINES,
        }
    }

    fn slots(self) -> usize {
        match self {
            Ring::Faults => FAULT_LINES,
            Ring::Events => EVENT_LINES,
            Ring::Hot => HOT_LINES,
        }
    }

    /// How many lines the ring has been given; the next goes to this modulo
    /// [`slots`](Self::slots).
    fn cursor(self) -> &'static AtomicUsize {
        static CURSORS: [AtomicUsize; 3] = [
            AtomicUsize::new(0),
            AtomicUsize::new(0),
            AtomicUsize::new(0),
        ];
        &CURSORS[self as usize]
    }
}

/// The mapped file, or null while there is none.
static BASE: AtomicPtr<u8> = AtomicPtr::new(std::ptr::null_mut());
/// Threads inside [`write`]. [`close`] unmaps only once this is zero.
static WRITERS: AtomicUsize = AtomicUsize::new(0);
/// Orders the lines of all three rings.
static SEQ: AtomicU64 = AtomicU64::new(0);
/// What [`close`] has to give back.
static MAPPED: Mutex<Option<Mapped>> = Mutex::new(None);

struct Mapped {
    /// Keeps the file open under the mapping.
    _file: File,
    /// The section handle and the view, as addresses (neither is `Send`).
    section: usize,
    view: usize,
}

/// How long [`close`] waits for writers before leaving the file mapped.
const CLOSE_WAIT: Duration = Duration::from_secs(1);

/// Creates the breadcrumb file at `path` and maps it. `header` is the
/// file's first lines; the first one starts with `owner`, which names the
/// run that writes the file.
///
/// A file left by another run is kept beside the new one as `.prev.crumbs`:
/// it may be the one a crash report still wants. A file this same run wrote
/// (the DLL was unloaded and injected again into the same sim) is simply
/// started over, so that one keeps holding the previous sim's last moments.
pub(crate) fn open(path: &Path, owner: &str, header: [&str; HEADER_LINES]) -> Result<(), String> {
    let mut mapped = MAPPED.lock().map_err(|_| "breadcrumb state is poisoned")?;
    if mapped.is_some() {
        return Ok(());
    }
    if !written_by(path, owner) {
        let _ = std::fs::rename(path, path.with_extension("prev.crumbs"));
    }
    // Shared for read, write and delete: the manager reads the file while
    // the sim has it mapped, and a later run renames it aside.
    const SHARE_ALL: u32 = 0x7;
    // Not truncated: every line is rewritten below, and truncating a file
    // that is still mapped somewhere is refused by the OS.
    let file = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .create(true)
        .truncate(false)
        .share_mode(SHARE_ALL)
        .open(path)
        .map_err(|e| format!("create {}: {e}", path.display()))?;
    let _ = file.set_len(SIZE as u64);
    let (section, view) = unsafe {
        let section = CreateFileMappingW(
            HANDLE(file.as_raw_handle()),
            None,
            PAGE_READWRITE,
            0,
            SIZE as u32,
            PCWSTR::null(),
        )
        .map_err(|e| format!("map {}: {e}", path.display()))?;
        let view = MapViewOfFile(section, FILE_MAP_ALL_ACCESS, 0, 0, SIZE);
        if view.Value.is_null() {
            let _ = CloseHandle(section);
            return Err(format!("map view of {}", path.display()));
        }
        (section, view.Value.cast::<u8>())
    };
    // SAFETY: `view` is `SIZE` writable bytes no other thread knows of yet.
    let all = unsafe { std::slice::from_raw_parts_mut(view, SIZE) };
    for (index, slot) in all.chunks_exact_mut(LINE).enumerate() {
        let mut line = Line::new();
        if let Some(text) = header.get(index) {
            let _ = line.write_str(text);
        } else if let Some(ring) = Ring::ALL.iter().find(|r| r.title_line() == index) {
            let _ = line.write_str(ring.title());
        }
        slot.copy_from_slice(line.bytes());
    }
    for ring in Ring::ALL {
        ring.cursor().store(0, Ordering::Relaxed);
    }
    *mapped = Some(Mapped {
        _file: file,
        section: section.0 as usize,
        view: view as usize,
    });
    BASE.store(view, Ordering::SeqCst);
    Ok(())
}

/// Whether the file at `path` starts with `owner`.
fn written_by(path: &Path, owner: &str) -> bool {
    let mut start = vec![0u8; owner.len()];
    File::open(path)
        .and_then(|mut file| file.read_exact(&mut start))
        .is_ok_and(|()| start == owner.as_bytes())
}

/// Unmaps and closes the file. Writers that started before this are waited
/// for; later ones find no file and do nothing.
pub(crate) fn close() {
    let Some(mapped) = MAPPED.lock().ok().and_then(|mut m| m.take()) else {
        return;
    };
    BASE.store(std::ptr::null_mut(), Ordering::SeqCst);
    let deadline = Instant::now() + CLOSE_WAIT;
    while WRITERS.load(Ordering::SeqCst) != 0 {
        if Instant::now() >= deadline {
            // A writer is stuck mid-line (a thread suspended there). The
            // mapping stays: a leak is harmless, a write into unmapped
            // memory is a crash.
            std::mem::forget(mapped);
            return;
        }
        std::thread::sleep(Duration::from_millis(1));
    }
    unsafe {
        let _ = UnmapViewOfFile(MEMORY_MAPPED_VIEW_ADDRESS {
            Value: mapped.view as *mut _,
        });
        let _ = CloseHandle(HANDLE(mapped.section as *mut _));
    }
}

/// Writes one breadcrumb. Prefer the [`event!`](crate::event) and
/// [`hot!`](crate::hot) macros.
///
/// Callable from any thread, including a sim render thread and the fault
/// handler: it formats on the stack and copies one line. A no-op while
/// there is no file.
pub fn write(ring: Ring, args: fmt::Arguments<'_>) {
    /// Counts this thread as a writer for as long as it may touch the map.
    struct Writing;
    impl Drop for Writing {
        fn drop(&mut self) {
            WRITERS.fetch_sub(1, Ordering::SeqCst);
        }
    }
    WRITERS.fetch_add(1, Ordering::SeqCst);
    let _writing = Writing;
    // Read after the count went up: `close` clears the pointer and then
    // waits for the count, so a non-null pointer here stays mapped until
    // `_writing` drops.
    let base = BASE.load(Ordering::SeqCst);
    if base.is_null() {
        return;
    }
    let seq = SEQ.fetch_add(1, Ordering::Relaxed);
    let mut line = Line::new();
    let _ = write!(line, "{seq:08} {} t{:<6} ", crate::now().time(), unsafe {
        GetCurrentThreadId()
    });
    let _ = line.write_fmt(args);
    let slot = ring.cursor().fetch_add(1, Ordering::Relaxed) % ring.slots();
    let at = (ring.title_line() + 1 + slot) * LINE;
    // SAFETY: `at + LINE <= SIZE` by the layout constants, and the mapping
    // is held by `_writing`. Two writers only share a slot when one laps
    // the whole ring during the other's copy; the line is then garbled,
    // nothing else.
    unsafe { std::ptr::copy_nonoverlapping(line.bytes().as_ptr(), base.add(at), LINE) };
}

/// A breadcrumb for something rare: a lifecycle step, a decision, an error.
#[macro_export]
macro_rules! event {
    ($($arg:tt)*) => {
        $crate::crumbs::write($crate::crumbs::Ring::Events, ::core::format_args!($($arg)*))
    };
}

/// A breadcrumb for something that happens every frame: written just before
/// the action, so the last one names what was running when the sim died.
#[macro_export]
macro_rules! hot {
    ($($arg:tt)*) => {
        $crate::crumbs::write($crate::crumbs::Ring::Hot, ::core::format_args!($($arg)*))
    };
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One test: the file is process-wide state.
    #[test]
    fn crumbs_reach_the_file_in_their_rings_and_survive_a_wrap() {
        let dir = std::env::temp_dir().join(format!("iv-crumbs-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("infinity_viewports_test.crumbs");
        let prev = path.with_extension("prev.crumbs");

        // No file yet: a breadcrumb is a no-op.
        crate::event!("lost");
        std::fs::write(&path, b"another run's last moments").unwrap();
        open(&path, "run one", ["run one, title", "modules line"]).unwrap();
        assert_eq!(std::fs::read(&prev).unwrap(), b"another run's last moments");

        crate::event!("view created id={:#x}", 0x2a);
        for i in 0..HOT_LINES + 3 {
            crate::hot!("frame {i}");
        }
        write(Ring::Faults, format_args!("boom"));

        // Read through the file while it is still mapped, as the manager does.
        let text = String::from_utf8(std::fs::read(&path).unwrap()).unwrap();
        assert_eq!(text.len(), SIZE);
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len(), TOTAL_LINES);
        assert!(lines.iter().all(|l| l.len() == LINE - 1));
        assert!(lines[0].starts_with("run one, title"));
        assert!(lines[1].starts_with("modules line"));
        assert!(lines[Ring::Faults.title_line()].starts_with("== faults =="));
        assert!(lines[Ring::Faults.title_line() + 1].contains("boom"));
        assert!(lines[Ring::Events.title_line() + 1].contains("view created id=0x2a"));
        assert!(!text.contains("lost"));
        // The hot ring wrapped: its first slots hold the newest lines.
        let hot = Ring::Hot.title_line() + 1;
        assert!(
            lines[hot]
                .trim_end()
                .ends_with(&format!("frame {HOT_LINES}"))
        );
        assert!(lines[hot + 3].trim_end().ends_with("frame 3"));
        // Sequence numbers order the lines across rings.
        let seq = |l: &str| l[..8].parse::<u64>().unwrap();
        assert!(seq(lines[Ring::Events.title_line() + 1]) < seq(lines[hot + 3]));
        assert!(seq(lines[hot + 3]) < seq(lines[Ring::Faults.title_line() + 1]));

        close();
        crate::event!("after close");
        close();
        let closed = std::fs::read_to_string(&path).unwrap();
        assert!(closed.contains("boom") && !closed.contains("after close"));

        // The same run again starts its file over and leaves the other
        // run's alone; a new run moves this one aside.
        open(&path, "run one", ["run one, again", ""]).unwrap();
        close();
        assert_eq!(std::fs::read(&prev).unwrap(), b"another run's last moments");
        open(&path, "run two", ["run two", ""]).unwrap();
        close();
        assert!(
            std::fs::read_to_string(&prev)
                .unwrap()
                .starts_with("run one, again")
        );
        assert!(
            std::fs::read_to_string(&path)
                .unwrap()
                .starts_with("run two")
        );
        let _ = std::fs::remove_dir_all(&dir);
    }
}
