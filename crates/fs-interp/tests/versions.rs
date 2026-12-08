//! Context versions: `@isAtVersionOrLater`, `@getCurrentVersion`,
//! `@clampContextVersion` and the `asVersion` holdback, against the real
//! `FeatureScriptVersionNumber` enum.

// Test crate: helper functions may panic and index like the `#[test]` functions
// that `clippy.toml` exempts.
#![cfg_attr(
    test,
    allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

mod common;

use common::{eval_in, flags, num, std_interp};
use fs_interp::{Interp, MemoryLoader, StubKernel};

const CONTEXT: &str = "onshape/std/context.fs";
const V186: &str = "FeatureScriptVersionNumber.V186_PLANE_COORDINATES";
const V736: &str = "FeatureScriptVersionNumber.V736_SM_74";
const V740: &str = "FeatureScriptVersionNumber.V740_PROPAGATE_PROPERTIES_IN_PATTERNS";
const V2960: &str = "FeatureScriptVersionNumber.V2960_DELETE_FAILED_FLAT_BY_PART";

fn flag(i: &mut Interp, expr: &str) -> bool {
    eval_in(i, CONTEXT, expr)
        .as_bool()
        .unwrap_or_else(|| panic!("not a boolean: {expr}"))
}

#[test]
fn is_at_version_or_later_compares_ordinals() {
    let mut i = std_interp();
    assert!(flag(
        &mut i,
        &format!("@isAtVersionOrLater(newContext(), {V740})")
    ));
    // At the context's own version.
    assert!(flag(
        &mut i,
        &format!("@isAtVersionOrLater(newContext(), {V2960})")
    ));
    assert!(!flag(&mut i, "@isAtVersionOrLater(newContext(), 9999)"));
    // A context at an older version. (`newContext()` always makes one at the
    // current version, so this takes the builtin.)
    assert!(flag(
        &mut i,
        &format!("@isAtVersionOrLater(@newContext({V186}), {V186})")
    ));
    assert!(!flag(
        &mut i,
        &format!("@isAtVersionOrLater(@newContext({V186}), {V736})")
    ));
    // Through the std wrapper. Like all std code it takes a Context that went
    // through `as Context`: `is Context` reads the tag alone.
    let old = format!("@newContext({V186}) as Context");
    assert!(flag(&mut i, &format!("isAtVersionOrLater({old}, {V186})")));
    assert!(!flag(&mut i, &format!("isAtVersionOrLater({old}, {V736})")));
}

#[test]
fn third_argument_is_a_holdback() {
    let mut i = std_interp();
    assert!(!flag(
        &mut i,
        &format!("@isAtVersionOrLater(newContext(), {V740}, {V736})")
    ));
    assert!(flag(
        &mut i,
        &format!("@isAtVersionOrLater(newContext(), {V736}, {V736})")
    ));
    // No holdback (`value.asVersion` is usually undefined) changes nothing.
    assert!(flag(
        &mut i,
        &format!("@isAtVersionOrLater(newContext(), {V740}, undefined)")
    ));
    // A holdback never raises the version above the context's.
    assert!(!flag(
        &mut i,
        &format!("@isAtVersionOrLater(@newContext({V186}), {V740}, {V2960})")
    ));
}

#[test]
fn current_version_is_the_enum_member() {
    let mut i = std_interp();
    assert!(flag(
        &mut i,
        &format!("getCurrentVersion(newContext()) == {V2960}")
    ));
    assert!(flag(
        &mut i,
        "getCurrentVersion(newContext()) is FeatureScriptVersionNumber"
    ));
    assert!(flag(
        &mut i,
        &format!("@getCurrentVersion(newContext()) == {V2960}")
    ));
    // A context at an older version reports it.
    assert!(flag(
        &mut i,
        &format!("@getCurrentVersion(@newContext({V186})) == {V186}")
    ));

    // Without the std enum loaded there is no member to return.
    let mut loader = MemoryLoader::default();
    loader.modules.insert("test/main.fs".into(), String::new());
    let mut bare = Interp::new(Box::new(StubKernel::new()), Box::new(loader));
    let m = bare.load_module("test/main.fs").unwrap();
    assert_eq!(
        num(&bare
            .eval_in(&m, "@getCurrentVersion(@newContext())")
            .unwrap()),
        2960.0
    );
}

#[test]
fn a_started_feature_holds_the_context_back_until_it_ends() {
    let mut i = std_interp();
    for end in ["@endFeature", "@abortFeature"] {
        let run = format!(
            "(context, id) => {{
                const before = @isAtVersionOrLater(context, {V740});
                @startFeature(context, id, {{ \"asVersion\" : {V736} }});
                const during = @isAtVersionOrLater(context, {V740});
                const reached = @isAtVersionOrLater(context, {V736});
                const older = @isAtVersionOrLater(context, {V186});
                {end}(context, id);
                const after = @isAtVersionOrLater(context, {V740});
                return [before, during, reached, older, after];
            }}(newContext(), makeId(\"f\"))"
        );
        assert_eq!(
            flags(&eval_in(&mut i, CONTEXT, &run)),
            [true, false, true, true, true],
            "{end}"
        );
    }
}

#[test]
fn clamp_context_version_lowers_only_its_target() {
    let mut i = std_interp();
    let run = format!(
        "(() => {{
            const context = newContext();
            const loaded = @newContext({V186});
            @clampContextVersion(context, {{ \"loadedContext\" : loaded }});
            return [@isAtVersionOrLater(context, {V740}), @isAtVersionOrLater(context, {V186}), @isAtVersionOrLater(loaded, {V740})];
        }})()"
    );
    assert_eq!(flags(&eval_in(&mut i, CONTEXT, &run)), [false, true, false]);
}
