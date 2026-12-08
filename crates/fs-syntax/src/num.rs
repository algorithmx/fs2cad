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
