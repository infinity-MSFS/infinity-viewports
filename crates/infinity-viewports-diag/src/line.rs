// Copyright (c) 2026 Infinity Simulations LLC.
// SPDX-License-Identifier: MIT

use std::fmt;

/// Width of every line in the breadcrumb file, newline included.
pub(crate) const LINE: usize = 160;

/// One fixed-width line of printable ASCII, built on the stack: text, then
/// spaces, then a newline. Formatting into it never allocates and never
/// fails; what does not fit is cut.
///
/// The file is fixed-width so a slot can be overwritten in place, and plain
/// text so a crash report can include it as it is.
pub(crate) struct Line {
    buf: [u8; LINE],
    len: usize,
}

impl Line {
    pub(crate) fn new() -> Line {
        let mut buf = [b' '; LINE];
        buf[LINE - 1] = b'\n';
        Line { buf, len: 0 }
    }

    pub(crate) fn bytes(&self) -> &[u8; LINE] {
        &self.buf
    }
}

impl fmt::Write for Line {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        // The last byte stays the newline.
        let room = &mut self.buf[self.len..LINE - 1];
        for (slot, b) in room.iter_mut().zip(s.bytes()) {
            // Anything else (a newline, a tab, UTF-8) would break the
            // one-slot-one-line layout.
            *slot = if (0x20..0x7F).contains(&b) { b } else { b' ' };
            self.len += 1;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fmt::Write;

    #[test]
    fn a_line_is_padded_cut_and_kept_on_one_line() {
        let mut line = Line::new();
        let _ = write!(line, "a\nb\u{e9}");
        assert_eq!(&line.bytes()[..6], b"a b   ");
        assert_eq!(line.bytes()[LINE - 1], b'\n');

        let mut long = Line::new();
        let _ = write!(long, "{}", "x".repeat(4 * LINE));
        let _ = write!(long, "more");
        assert!(long.bytes()[..LINE - 1].iter().all(|&b| b == b'x'));
        assert_eq!(long.bytes()[LINE - 1], b'\n');
    }
}
