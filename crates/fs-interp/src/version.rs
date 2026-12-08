//! FeatureScript version numbers, as kernels see them.
//!
//! A context remembers the standard library version it was created at
//! (`context.fs`), a member of the `FeatureScriptVersionNumber` enum such as
//! `V740_PROPAGATE_PROPERTIES_IN_PATTERNS`. Those members are ordered as
//! declared and carry that leading number.

use crate::value::Value;

/// The version a `FeatureScriptVersionNumber` member names (`V740_...` is
/// 740), or the number itself. `None` for anything else.
pub fn version_number(value: &Value) -> Option<f64> {
    match value.untagged() {
        Value::Number(n) => Some(*n),
        Value::Enum(e) => member_version(e.name()),
        _ => None,
    }
}

/// The version a `FeatureScriptVersionNumber` member names: the number its
/// name starts with (`V740_PROPAGATE_PROPERTIES_IN_PATTERNS` is 740).
pub fn member_version(member: &str) -> Option<f64> {
    let digits = member.strip_prefix('V')?;
    let end = digits
        .find(|c: char| !c.is_ascii_digit())
        .unwrap_or(digits.len());
    digits.get(..end).and_then(|number| number.parse().ok())
}

/// `@isAtVersionOrLater(context, introduced [, asVersion])`: whether the
/// version `context` is running at is `introduced` or newer.
///
/// A feature regenerated at an older version reports that version instead
/// ("held back"); `as_version` is the holdback its definition carries, and
/// applies when it is older than the context. `None` if `introduced` is not a
/// version.
pub fn is_at_version_or_later(
    context_version: f64,
    introduced: &Value,
    as_version: Option<&Value>,
) -> Option<bool> {
    let introduced = version_number(introduced)?;
    let running = match as_version.and_then(version_number) {
        Some(holdback) => context_version.min(holdback),
        None => context_version,
    };
    Some(running >= introduced)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn member_numbers() {
        assert_eq!(member_version("V0_ORIGINAL_VERSION"), Some(0.0));
        assert_eq!(
            member_version("V2960_DELETE_FAILED_FLAT_BY_PART"),
            Some(2960.0)
        );
        assert_eq!(member_version("V1000_FEATURESCRIPT_V1K"), Some(1000.0));
        assert_eq!(member_version("PLAIN"), None);
        assert_eq!(member_version("V"), None);
        assert_eq!(member_version("V1_2_3"), Some(1.0));
    }

    #[test]
    fn holdback_lowers_the_running_version() {
        let (v740, v700, v2960) = (740.0, 700.0, 2960.0);
        assert_eq!(
            is_at_version_or_later(v2960, &Value::Number(v740), None),
            Some(true)
        );
        assert_eq!(
            is_at_version_or_later(v2960, &Value::Number(v740), Some(&Value::Number(v700))),
            Some(false)
        );
        // A holdback newer than the context leaves the context version.
        assert_eq!(
            is_at_version_or_later(v700, &Value::Number(v740), Some(&Value::Number(v2960))),
            Some(false)
        );
        // An undefined holdback (the usual case) is no holdback.
        assert_eq!(
            is_at_version_or_later(v2960, &Value::Number(v740), Some(&Value::Undefined)),
            Some(true)
        );
        assert_eq!(is_at_version_or_later(v2960, &Value::from("x"), None), None);
    }
}
