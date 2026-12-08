//! Numeric conversions that stable Rust has no checked form of.

/// `v` truncated toward zero as an `i64`. Values beyond `i64` saturate and NaN
/// reads as 0, exactly like the `as` cast it replaces.
#[allow(
    clippy::as_conversions,
    reason = "`as` is the only stable float-to-integer conversion"
)]
pub(crate) fn trunc_i64(v: f64) -> i64 {
    v as i64
}

/// `v` truncated toward zero as a `usize`. A negative value or NaN reads as 0;
/// beyond `i64` it stops at `i64::MAX`, which is past the end of any array.
pub(crate) fn trunc_usize(v: f64) -> usize {
    usize::try_from(trunc_i64(v)).unwrap_or(0)
}

/// A `usize` as an `f64`, rounded to nearest like the `as` cast.
pub(crate) fn to_f64(n: usize) -> f64 {
    // Split at 2^32 so each half converts exactly; the single final addition
    // rounds once.
    f64::from(u32::try_from(n.checked_shr(32).unwrap_or(0)).unwrap_or(0)) * 4294967296.0
        + f64::from(u32::try_from(n & 0xffff_ffff).unwrap_or(0))
}
