//! `fs-verify` — differential verification harness (`fscript diff`).
//!
//! Enforces the 12 acceptance tolerances defined in `PLAN.md` §5: volume, area,
//! centroid, inertia, tight bbox, part count, seam-normalized F/E/V, analytic
//! face histogram, two-sided Hausdorff distance, feature status/`ErrorStringEnum`,
//! OCCT STEP round-trip, and 3-run byte-identical determinism.
