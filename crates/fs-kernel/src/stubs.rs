//! Answers this kernel gives before the feature behind them is built.
//!
//! A stub is never a fall-through: each one is listed here by name, with the
//! answer it gives, the stage that builds the real thing, and why the answer
//! holds until then. Every use is counted in [`crate::CadKernel::stubs_used`],
//! so that a build can say which of its results rested on a stub.
//!
//! Two kinds are kept apart in the tracker (`work/BUILTIN_TRACKER.md`):
//!
//! * **Stubs** (`STUB`) answer for something the context cannot hold at all
//!   yet: a mesh, a sheet-metal flatten, a composite part. Nothing is built
//!   that could put one there, so "there is none" is true of every context
//!   this kernel makes. The stage named in `until` changes that, and replaces
//!   the stub.
//!   A fixed answer goes by the same rule: an empty array for what the
//!   context cannot hold yet is a stub too (`@getAttributes`), and is
//!   counted like one.

use std::collections::BTreeMap;
use std::sync::OnceLock;

/// What a stub answers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Answer {
    /// `undefined`: there was nothing to do.
    Nothing,
    /// `false`: the thing asked about is not there.
    No,
    /// No entity of the kind this query tells apart can be in a context. A
    /// query for them is empty; one without them is the subquery. With a
    /// `flag`, the query's own YES / NO member says which is asked.
    Absent,
    /// Every entity is on the side this filter lets through: the subquery.
    Pass,
    /// The transform that changes nothing, unitless, as the pattern
    /// transforms are returned for the standard library to make a `Transform`.
    IdentityTransform,
    /// `[]`: there is nothing of the kind asked for.
    EmptyArray,
    /// `{}`: there is nothing of the kind asked for.
    EmptyMap,
}

/// A builtin, or a query type, answered without the feature behind it.
#[derive(Debug)]
pub struct Stub {
    pub name: &'static str,
    pub answer: Answer,
    /// For a query with a YES / NO member: the key it is under.
    pub flag: Option<&'static str>,
    /// The stage that builds the feature.
    pub until: &'static str,
    /// Why the answer holds until then.
    pub because: &'static str,
}

const BUILTINS: &[Stub] = &[
    Stub {
        name: "@addManipulators",
        answer: Answer::Nothing,
        flag: None,
        until: "M4.1",
        because: "Manipulators are what the UI shows to drag a feature's values by. A \
            headless build has nothing to show.",
    },
    Stub {
        name: "@addDebugEntities",
        answer: Answer::Nothing,
        flag: None,
        until: "M4.1",
        because: "Debug entities are viewer overlays and have no effect on modeled geometry.",
    },
    Stub {
        name: "@addAuxiliaryEntities",
        answer: Answer::Nothing,
        flag: None,
        until: "M4.1",
        because: "Auxiliary entities are feature-dialog overlays, not context geometry.",
    },
    Stub {
        name: "@addReferenceCSysFrame",
        answer: Answer::Nothing,
        flag: None,
        until: "M4.1",
        because: "A reference coordinate-system frame is a viewer overlay only.",
    },
    Stub {
        name: "@setHighlightedEntities",
        answer: Answer::Nothing,
        flag: None,
        until: "M4.1",
        because: "Highlighting changes feature-dialog display, not geometry or feature status.",
    },
    Stub {
        name: "@setDimensionedEntities",
        answer: Answer::Nothing,
        flag: None,
        until: "M4.1",
        because: "Dimension display and tolerance metadata do not change the quantity values \
            used by this headless kernel.",
    },
    Stub {
        name: "@setFeatureHiddenParameters",
        answer: Answer::Nothing,
        flag: None,
        until: "M4.1",
        because: "Hidden parameters affect only the feature dialog.",
    },
    Stub {
        name: "@transferSubfeatureErrorDisplay",
        answer: Answer::Nothing,
        flag: None,
        until: "M4.1",
        because: "Subfeature error graphics are display-only; feature status records remain \
            independently available for diagnostics.",
    },
    Stub {
        name: "@printTimer",
        answer: Answer::Nothing,
        flag: None,
        until: "M1.6",
        because: "Batch diagnostics do not print interactive timer output; timer state is \
            introduced with `@startTimer`.",
    },
    Stub {
        name: "@clearFeatureStatus",
        answer: Answer::Nothing,
        flag: None,
        until: "M4.1",
        because: "The kernel clears its status and error-entity display data; other viewer \
            display data is not held in batch mode.",
    },
    Stub {
        name: "@getFeatureName",
        answer: Answer::Nothing,
        flag: None,
        until: "M4.1",
        because: "Feature names are supplied by interactive tables and editing logic; std's \
            sole batch-reachable consumer accepts `undefined` and chooses a fallback title.",
    },
    Stub {
        name: "@setExternalDisambiguation",
        answer: Answer::Nothing,
        flag: None,
        until: "M4.1",
        because: "External disambiguation supports interactive edit-stable naming, while this \
            runtime guarantees deterministic names within one run.",
    },
    Stub {
        name: "@skipOrderDisambiguation",
        answer: Answer::Nothing,
        flag: None,
        until: "M4.1",
        because: "Order-disambiguation suppression is an interactive edit-stability control \
            and does not alter one-run geometry.",
    },
    Stub {
        name: "@validateToleranceSchema",
        answer: Answer::EmptyArray,
        flag: None,
        until: "M4.1",
        because: "No tolerance schema is installed in a headless context, so there are no \
            schema validation problems to return.",
    },
    Stub {
        name: "@isInSheetMetalFeature",
        answer: Answer::No,
        flag: None,
        until: "M3.2",
        because: "No sheet-metal feature operation is built, so no feature or subfeature can \
            be running in sheet-metal state.",
    },
    Stub {
        name: "@queryContainsFlattenedSheetMetal",
        answer: Answer::No,
        flag: None,
        until: "M3.2",
        because: "No sheet metal can be in a context: no operation is built that makes any.",
    },
    Stub {
        name: "@getAttributes",
        answer: Answer::EmptyArray,
        flag: None,
        until: "M1.6",
        because: "`@setAttribute` is not built, so no attribute can be on a context to get.",
    },
    Stub {
        name: "@getTolerantParameterIds",
        answer: Answer::EmptyMap,
        flag: None,
        until: "M4.1",
        because: "No parameter is taken for tolerant: `@setTolerantParameter` is not built, \
            so a quantity is built at the value it is given.",
    },
    Stub {
        name: "@isInFeaturePattern",
        answer: Answer::No,
        flag: None,
        until: "M1.6",
        because: "`@opPattern` is not built, so no feature is in a pattern.",
    },
    Stub {
        name: "@getFullPatternTransform",
        answer: Answer::IdentityTransform,
        flag: None,
        until: "M1.6",
        because: "`@opPattern` is not built, so outside a pattern there is no transform \
            but the one that changes nothing.",
    },
    Stub {
        name: "@getRemainderPatternTransform",
        answer: Answer::IdentityTransform,
        flag: None,
        until: "M1.6",
        because: "`@opPattern` is not built, so outside a pattern there is no transform \
            left over but the one that changes nothing.",
    },
];

const QUERIES: &[Stub] = &[
    Stub {
        name: "MESH_GEOMETRY_FILTER",
        answer: Answer::Absent,
        flag: Some("meshGeometryFilter"),
        until: "M4.1",
        because: "Only `@opImportForeign` brings a mesh into a context, and it is not built.",
    },
    Stub {
        name: "SM_FLAT_FILTER",
        answer: Answer::Absent,
        flag: Some("flatFilter"),
        until: "M3.2",
        because: "No sheet metal can be in a context, so nothing is in its flat view.",
    },
    Stub {
        name: "CONTAINED_IN_COMPOSITE",
        answer: Answer::Absent,
        flag: None,
        until: "M1.4",
        because: "`@opCreateCompositePart` is not built, so no body is in a composite part.",
    },
    Stub {
        name: "MODIFIABLE_ENTITY_FILTER",
        answer: Answer::Pass,
        flag: None,
        until: "M3.3",
        because: "A body stops being modifiable when it is imported from another context \
            (`@convert`), which is not built.",
    },
];

fn builtins() -> &'static BTreeMap<&'static str, &'static Stub> {
    static BY_NAME: OnceLock<BTreeMap<&'static str, &'static Stub>> = OnceLock::new();
    BY_NAME.get_or_init(|| BUILTINS.iter().map(|stub| (stub.name, stub)).collect())
}

fn queries() -> &'static BTreeMap<&'static str, &'static Stub> {
    static BY_NAME: OnceLock<BTreeMap<&'static str, &'static Stub>> = OnceLock::new();
    BY_NAME.get_or_init(|| QUERIES.iter().map(|stub| (stub.name, stub)).collect())
}

/// Every stub, by name: the builtins with their `@`, the query types without.
pub fn all() -> impl Iterator<Item = &'static Stub> {
    BUILTINS.iter().chain(QUERIES.iter())
}

/// Whether `name` (with its `@`) is a stubbed builtin.
pub fn is_builtin(name: &str) -> bool {
    builtins().contains_key(name)
}

/// The stub answering the builtin `name` (with its `@`).
pub fn builtin(name: &str) -> Option<&'static Stub> {
    builtins().get(name).copied()
}

/// The stub answering the query type `name` (a `QueryType` member's name).
pub fn query(name: &str) -> Option<&'static Stub> {
    queries().get(name).copied()
}
