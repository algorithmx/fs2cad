//! Source positions.

use std::fmt;

/// A `u32` byte offset as a `usize` index. A `u32` always fits in `usize` where
/// the parser runs, so the fallback is never taken.
pub(crate) fn widen(v: u32) -> usize {
    usize::try_from(v).unwrap_or(usize::MAX)
}

/// A `usize` byte offset as the `u32` of a [`Span`]. A source longer than `u32`
/// can address is cut off at its last byte.
pub(crate) fn narrow(v: usize) -> u32 {
    u32::try_from(v).unwrap_or(u32::MAX)
}

/// A byte range into the source text. `end` is exclusive.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Span {
    pub start: u32,
    pub end: u32,
}

impl Span {
    pub const fn new(start: u32, end: u32) -> Self {
        Span { start, end }
    }

    /// Smallest span covering both `self` and `other`.
    pub fn to(self, other: Span) -> Span {
        Span {
            start: self.start.min(other.start),
            end: self.end.max(other.end),
        }
    }

    pub fn len(self) -> usize {
        widen(self.end.saturating_sub(self.start))
    }

    pub fn is_empty(self) -> bool {
        self.start == self.end
    }

    /// The text of `src` that the span covers. `None` when the span does not
    /// lie on character boundaries of `src`, or reaches past its end.
    pub fn slice(self, src: &str) -> Option<&str> {
        src.get(widen(self.start)..widen(self.end))
    }
}

impl fmt::Display for Span {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}..{}", self.start, self.end)
    }
}

/// 1-based line and column, for diagnostics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LineCol {
    pub line: u32,
    pub col: u32,
}

impl fmt::Display for LineCol {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}:{}", self.line, self.col)
    }
}

/// Precomputed line-start table for converting byte offsets to line/column.
#[derive(Debug, Clone)]
pub struct LineIndex {
    line_starts: Vec<u32>,
}

impl LineIndex {
    pub fn new(src: &str) -> Self {
        let mut line_starts = vec![0u32];
        for (i, b) in src.bytes().enumerate() {
            if b == b'\n' {
                line_starts.push(narrow(i).saturating_add(1));
            }
        }
        LineIndex { line_starts }
    }

    /// Column is counted in bytes from the line start (1-based).
    pub fn line_col(&self, offset: u32) -> LineCol {
        let line = match self.line_starts.binary_search(&offset) {
            Ok(i) => i,
            Err(i) => i.saturating_sub(1),
        };
        LineCol {
            line: narrow(line).saturating_add(1),
            col: offset
                .saturating_sub(self.line_starts.get(line).copied().unwrap_or(0))
                .saturating_add(1),
        }
    }

    pub fn line_count(&self) -> usize {
        self.line_starts.len()
    }
}
