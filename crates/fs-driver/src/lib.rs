//! `fs-driver` — headless batch driver for `fs-oneshot/1` JSON manifests and FS `build(context)` scripts.
//!
//! Handles studio + `importMap` resolution, configuration matrix expansion,
//! selector compilation to std `Query` expressions, precondition `"Default"`
//! extraction, and 1-process-per-job worker isolation (exit codes `0/2/3/4`).
