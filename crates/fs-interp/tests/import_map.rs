//! `ImportMapLoader`: the standard library, local studios, and imports of
//! other Onshape documents mapped to local copies.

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

use common::std_dir;
use fs_interp::{
    env::ModuleEnv, Error, ErrorKind, ImportError, ImportMapLoader, ImportRef, Interp,
    MemoryLoader, ModuleLoader, StudioSource,
};
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::rc::Rc;

/// The ids of the import examples in the Onshape documentation.
const EID: &str = "990d0d558752560035c1bc8e";
const DID: &str = "62bfa9d164ac3029984f7b53";
const WID: &str = "c28fe04f33cbfe2c69f4e894";
const LINKED: &str = "aa388ed6ebc848668b717010";
const VERSION: &str = "56c4b769218439ffa1a4699e";

const TWICE: &str = "FeatureScript 2960.0;\nexport function twice(x is number) { return x * 2; }\n";
const THRICE: &str = "export function thrice(x is number) { return x * 3; }\n";

/// An interpreter over `loader` whose `main` studio is `src`, plus the
/// loader's log of resolved imports.
fn build(
    mut loader: ImportMapLoader,
    src: &str,
) -> (Interp, Rc<RefCell<BTreeMap<String, String>>>) {
    loader.studio("main", StudioSource::Text(src.to_string()));
    let log = loader.resolved_log();
    let interp = Interp::new(Box::new(fs_interp::StubKernel::new()), Box::new(loader));
    (interp, log)
}

fn main(interp: &mut Interp) -> Rc<ModuleEnv> {
    interp
        .load_module("main")
        .unwrap_or_else(|e| panic!("load main: {e}"))
}

/// The error of loading `main`, which must fail.
fn load_err(interp: &mut Interp) -> Error {
    match interp.load_module("main") {
        Ok(_) => panic!("loading `main` should have failed"),
        Err(e) => e,
    }
}

/// `main` importing the linked document and returning `twice(x)`.
fn linked_user(version: &str) -> String {
    format!(
        "import(path : \"{DID}/{WID}/{LINKED}\", version : \"{version}\");\n\
         export function f(x is number) {{ return twice(x); }}\n"
    )
}

fn linked_library(version: Option<&str>) -> ImportMapLoader {
    let mut loader = ImportMapLoader::new();
    loader.studio("lib", StudioSource::Text(TWICE.to_string()));
    let target = format!("{DID}/{WID}/{LINKED}");
    match version {
        Some(version) => {
            loader.map_import_at_version(target, "lib", version);
        }
        None => {
            loader.map_import(target, "lib");
        }
    }
    loader
}

#[test]
fn workspace_and_linked_document_imports_resolve_through_the_map() {
    let mut loader = ImportMapLoader::new();
    loader.studio("workspace", StudioSource::Text(TWICE.to_string()));
    loader.studio("linked", StudioSource::Text(THRICE.to_string()));
    loader.map_import(EID, "workspace");
    loader.map_import_at_version(format!("{DID}/{WID}/{LINKED}"), "linked", VERSION);
    let (mut i, log) = build(
        loader,
        &format!(
            "import(path : \"{EID}\", version : \"\");\n\
             import(path : \"{DID}/{WID}/{LINKED}\", version : \"{VERSION}\");\n\
             export function f(x is number) {{ return twice(x) + thrice(x); }}\n"
        ),
    );
    let m = main(&mut i);
    assert_eq!(i.eval_in(&m, "f(1)").unwrap().as_number(), Some(5.0));
    assert_eq!(
        *log.borrow(),
        BTreeMap::from([
            (format!("{DID}/{WID}/{LINKED}"), "linked".to_string()),
            (EID.to_string(), "workspace".to_string()),
        ])
    );
}

#[test]
fn a_document_import_is_looked_up_most_specific_first() {
    // The full `did/wid/eid`, then `did/eid`, then the element id alone.
    for key in [
        format!("{DID}/{WID}/{LINKED}"),
        format!("{DID}/{LINKED}"),
        LINKED.to_string(),
    ] {
        let mut loader = ImportMapLoader::new();
        loader.studio("lib", StudioSource::Text(TWICE.to_string()));
        loader.map_import(key, "lib");
        let (mut i, _) = build(loader, &linked_user(VERSION));
        assert_eq!(
            {
                let m = main(&mut i);
                i.eval_in(&m, "f(3)")
            }
            .unwrap()
            .as_number(),
            Some(6.0)
        );
    }
}

#[test]
fn an_unmapped_cross_document_import_is_reported_at_the_import() {
    let (mut i, _) = build(
        ImportMapLoader::new(),
        "import(path : \"000000000000000000000001\", version : \"v\");\n",
    );
    let err = load_err(&mut i);
    assert!(matches!(err.kind, ErrorKind::Load(_)));
    // Not something a FeatureScript `try` could hide.
    assert!(!err.is_catchable());
    let msg = err.to_string();
    assert!(
        msg.contains("unresolved import `000000000000000000000001` (version `v`)"),
        "{msg}"
    );
    assert!(msg.contains("import map"), "{msg}");
    assert_eq!(
        err.position.as_ref().map(|p| (p.line, p.column)),
        Some((1, 1))
    );

    // A plain path nothing supplies is simply not found.
    let (mut i, _) = build(
        ImportMapLoader::new(),
        "import(path : \"nope.fs\", version : \"\");\n",
    );
    let err = load_err(&mut i);
    assert!(
        err.to_string().contains("module not found: nope.fs"),
        "{err}"
    );
}

#[test]
fn version_pins_are_enforced() {
    // The pinned version loads.
    let (mut i, _) = build(linked_library(Some(VERSION)), &linked_user(VERSION));
    assert_eq!(
        {
            let m = main(&mut i);
            i.eval_in(&m, "f(3)")
        }
        .unwrap()
        .as_number(),
        Some(6.0)
    );
    // So does any version, without a pin.
    let (mut i, _) = build(linked_library(None), &linked_user("another"));
    assert_eq!(
        {
            let m = main(&mut i);
            i.eval_in(&m, "f(3)")
        }
        .unwrap()
        .as_number(),
        Some(6.0)
    );
    // Another version is refused when one is pinned.
    let (mut i, _) = build(linked_library(Some(VERSION)), &linked_user("another"));
    let err = load_err(&mut i);
    let msg = err.to_string();
    assert!(
        msg.contains("asks for version `another`") && msg.contains(&format!("pins `{VERSION}`")),
        "{msg}"
    );
}

#[test]
fn one_studio_imported_two_ways_is_one_module() {
    // Two spellings of one import share the studio's enums and types.
    let mut loader = ImportMapLoader::new();
    loader.studio("lib", StudioSource::Text(TWICE.to_string()));
    loader.map_import(EID, "lib");
    loader.map_import(LINKED, "lib");
    let (mut i, _) = build(
        loader,
        &format!(
            "import(path : \"{EID}\", version : \"\");\n\
             import(path : \"{DID}/{WID}/{LINKED}\", version : \"\");\n\
             export function f(x is number) {{ return twice(x) * twice(x); }}\n"
        ),
    );
    let m = main(&mut i);
    assert_eq!(i.eval_in(&m, "f(3)").unwrap().as_number(), Some(36.0));
    assert_eq!(i.modules().len(), 2);
    assert!(i.module("studio:lib").is_some());
}

#[test]
fn std_local_studios_and_fallback() {
    let dir = std::env::temp_dir().join(format!("fs2cad-import-map-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("ondisk.fs"), THRICE).unwrap();

    let mut fallback = MemoryLoader::default();
    fallback
        .modules
        .insert("legacy.fs".into(), TWICE.to_string());
    let mut loader = ImportMapLoader::with_std_dir(std_dir());
    loader.local_root(&dir);
    loader.studio("lib/tools.fs", StudioSource::Text(TWICE.to_string()));
    loader.fallback(Box::new(fallback));
    let (mut i, _) = build(
        loader,
        "import(path : \"lib/tools.fs\", version : \"\");\n\
         import(path : \"ondisk.fs\", version : \"\");\n\
         import(path : \"legacy.fs\", version : \"\");\n\
         import(path : \"onshape/std/math.fs\", version : \"\");\n\
         export function f(x is number) { return twice(x) + thrice(x) + floor(x); }\n",
    );
    let m = main(&mut i);
    assert_eq!(
        i.eval_in(&m, "f(1)").unwrap().as_number(),
        Some(2.0 + 3.0 + 1.0)
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn an_unreadable_studio_is_reported() {
    let mut loader = ImportMapLoader::new();
    loader.map_import(EID, "missing");
    let (mut i, _) = build(
        loader,
        &format!("import(path : \"{EID}\", version : \"\");\n"),
    );
    let err = load_err(&mut i);
    assert!(
        err.to_string()
            .contains("studio `missing` is not registered"),
        "{err}"
    );

    let mut loader = ImportMapLoader::new();
    loader.studio(
        "lib",
        StudioSource::File(std::env::temp_dir().join("fs2cad-import-map-no-such-file.fs")),
    );
    loader.map_import(EID, "lib");
    let (mut i, _) = build(
        loader,
        &format!("import(path : \"{EID}\", version : \"\");\n"),
    );
    let err = load_err(&mut i);
    assert!(err.to_string().contains("which cannot be read"), "{err}");
}

#[test]
fn a_mapped_library_can_use_the_std_library() {
    const VEC_LIB: &str = "import(path : \"onshape/std/vector.fs\", version : \"\");\n\
                           export function scaled(x is number) returns Vector { return vector(x, x, x); }\n";
    let mut loader = ImportMapLoader::with_std_dir(std_dir());
    loader.studio("lib", StudioSource::Text(VEC_LIB.to_string()));
    loader.map_import(EID, "lib");
    let (mut i, _) = build(
        loader,
        &format!(
            "import(path : \"onshape/std/geometry.fs\", version : \"\");\n\
             import(path : \"{EID}\", version : \"\");\n\
             export function f(x is number) {{ return norm(scaled(x)); }}\n"
        ),
    );
    let got = {
        let m = main(&mut i);
        i.eval_in(&m, "f(2)")
    }
    .unwrap()
    .as_number()
    .unwrap();
    assert!((got - 12f64.sqrt()).abs() < 1e-12, "{got}");
}

#[test]
fn resolve_reports_typed_errors() {
    let loader = ImportMapLoader::new();
    let ask = |path: &str, version: &str| ImportRef {
        path: path.to_string(),
        version: Some(version.to_string()),
        ..Default::default()
    };
    assert_eq!(
        loader.resolve(&ImportRef::new("nope.fs")),
        Err(ImportError::not_found("nope.fs"))
    );
    assert_eq!(
        loader.resolve(&ask(EID, "v")),
        Err(ImportError::UnresolvedExternal {
            path: EID.to_string(),
            version: Some("v".to_string()),
        })
    );
    let loader = linked_library(Some(VERSION));
    assert_eq!(
        loader.resolve(&ask(&format!("{DID}/{WID}/{LINKED}"), "another")),
        Err(ImportError::VersionMismatch {
            path: format!("{DID}/{WID}/{LINKED}"),
            requested: "another".to_string(),
            pinned: VERSION.to_string(),
        })
    );
    let resolved = loader
        .resolve(&ask(&format!("{DID}/{WID}/{LINKED}"), VERSION))
        .unwrap();
    assert_eq!(resolved.canonical_path.as_deref(), Some("studio:lib"));
    assert_eq!(resolved.source, TWICE);
}
