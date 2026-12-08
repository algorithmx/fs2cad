//! `fs-export` — geometry and diagnostic exporters (`STEP AP242`, `STL`, `glTF/GLB`, `report.json`).
//!
//! Per ADR-003, STEP AP242 bypasses the broken `usd-brep` USD->OCCT bridge and
//! routes `.smb` through an out-of-process `smlib2step` helper (M0–M1), with an
//! M2.7 decision gate for an optional LGPL-free pure-Rust AP242 writer.
