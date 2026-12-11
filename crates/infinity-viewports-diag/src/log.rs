// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

//! The DLL's own log file.

use std::fs::File;
use std::io::Write;
use std::path::Path;

use windows::Win32::System::Threading::{GetCurrentProcessId, GetCurrentThreadId};

/// A file this large when it is opened is moved aside (`.prev.log`) and a
/// new one started; a run that writes this much stops writing.
pub const MAX_BYTES: u64 = 4 * 1024 * 1024;

/// An append-only log, written unbuffered: each line is with the OS before
/// [`line`](Self::line) returns, so it survives the sim dying on the next
/// instruction.
///
/// The file is shared by every run of the DLL (a core is injected each time
/// the HUD is lowered), so each run starts with a header naming the build,
/// the sim's process id and the date, and each line carries the UTC time
/// and the thread that wrote it.
pub struct LogFile {
    file: File,
    written: u64,
    /// The last line given to [`line_once`](Self::line_once), and how many
    /// times it has come again since it was written.
    last: String,
    repeats: u64,
}

impl LogFile {
    /// Opens (or creates) the log at `path` and writes this run's header.
    pub fn open(path: &Path, component: &str) -> Option<LogFile> {
        if std::fs::metadata(path).is_ok_and(|m| m.len() >= MAX_BYTES) {
            let _ = std::fs::rename(path, path.with_extension("prev.log"));
        }
        let file = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(path)
            .ok()?;
        let mut log = LogFile {
            file,
            written: 0,
            last: String::new(),
            repeats: 0,
        };
        log.raw(&format!(
            "\r\n==== infinity-viewports {component} {} in pid {} at {} ====\r\n",
            crate::BUILD,
            unsafe { GetCurrentProcessId() },
            crate::now().date_time()
        ));
        Some(log)
    }

    /// Writes one line.
    pub fn line(&mut self, level: &str, tag: &str, msg: &str) {
        self.flush_repeats();
        self.last.clear();
        self.stamped(level, tag, msg);
    }

    /// Writes one line unless it is the same as the last one given here,
    /// and says whether it wrote it.
    ///
    /// For a state that is reported every frame: the line appears when it
    /// changes, and how often it came again is said when the next line is
    /// written (and at every tenfold on the way, so a stuck state shows
    /// its count without waiting for a change that may never come).
    pub fn line_once(&mut self, level: &str, tag: &str, msg: &str) -> bool {
        if self.last == msg {
            self.repeats += 1;
            if is_power_of_ten(self.repeats) {
                self.repeated(self.repeats, " so far");
            }
            return false;
        }
        self.flush_repeats();
        self.last.clear();
        self.last.push_str(msg);
        self.stamped(level, tag, msg);
        true
    }

    fn flush_repeats(&mut self) {
        let n = std::mem::take(&mut self.repeats);
        // A tenfold was already said when it was reached.
        if n > 0 && !is_power_of_ten(n) {
            self.repeated(n, "");
        }
    }

    fn stamped(&mut self, level: &str, tag: &str, msg: &str) {
        // A message of several lines keeps them, indented under the first.
        let msg = msg.replace('\n', "\r\n    ");
        self.raw(&format!("{} {level:<5} [{tag}] {msg}\r\n", stamp()));
    }

    fn repeated(&mut self, n: u64, so_far: &str) {
        self.raw(&format!(
            "{}       (the line above came {n} more times{so_far})\r\n",
            stamp()
        ));
    }

    fn raw(&mut self, text: &str) {
        if self.written >= MAX_BYTES {
            return;
        }
        self.written += text.len() as u64;
        let _ = self.file.write_all(text.as_bytes());
        if self.written >= MAX_BYTES {
            let _ = self
                .file
                .write_all(b"log size cap reached; nothing more is written this run\r\n");
        }
    }
}

/// When and on which thread: the start of every line.
fn stamp() -> String {
    format!("{} t{:<6}", crate::now().time(), unsafe {
        GetCurrentThreadId()
    })
}

fn is_power_of_ten(n: u64) -> bool {
    n >= 10 && 10u64.pow(n.ilog10()) == n
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines_are_stamped_and_repeats_are_counted() {
        let dir = std::env::temp_dir().join(format!("iv-log-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("infinity_viewports_test.log");
        {
            let mut log = LogFile::open(&path, "test").unwrap();
            log.line("INFO", "core", "hooked");
            for _ in 0..13 {
                log.line_once("WARN", "core", "error: read faulted");
            }
            log.line_once("INFO", "core", "phase ready -> live\nsecond line");
        }
        // A second run appends under its own header.
        drop(LogFile::open(&path, "test").unwrap());
        let text = std::fs::read_to_string(&path).unwrap();
        assert_eq!(text.matches("==== infinity-viewports test").count(), 2);
        assert!(text.contains(crate::BUILD));
        assert!(text.contains("INFO  [core] hooked"));
        assert_eq!(text.matches("error: read faulted").count(), 1);
        assert!(text.contains("(the line above came 10 more times so far)"));
        assert!(text.contains("(the line above came 12 more times)"));
        assert!(text.contains("phase ready -> live\r\n    second line"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn tenfolds() {
        assert!(!is_power_of_ten(1));
        assert!(is_power_of_ten(10));
        assert!(!is_power_of_ten(11));
        assert!(is_power_of_ten(1000));
    }
}
