# AGENTS.md (feature-script-parser — FS2CAD Primary Workspace)

This repository is the primary Rust development workspace for **FS2CAD**.

**Before making any edits, read the workspace-level operating manual and live stage state:**
- [`../AGENTS.md`](../AGENTS.md) — Mandatory session start/resume protocol, multi-agent claiming/locking, invariants, and handoff rules
- [`../PLAN.md`](../PLAN.md) — Full architecture & milestone roadmap (M0–M4)
- [`../work/STAGE_REGISTRY.md`](../work/STAGE_REGISTRY.md) — Stage statuses, active locks, and parallelism matrix
- [`../work/WORKLOG.md`](../work/WORKLOG.md) — Recent cross-session handoff notes
- [`../work/DECISIONS.md`](../work/DECISIONS.md) — Locked ADRs

## Repo-Specific Reminders
- Keep upstream `main` (`b25068a`) untouched; integrate all FS2CAD work into branch **`fs2cad`** (using per-stage branches `stage/<id>-<slug>` when agents run concurrently).
- Never edit `../onshape-std-library-mirror/` (strictly read-only).
- Treat `Cargo.toml`, `Cargo.lock`, `crates/fs-interp/src/kernel.rs`, `crates/fs-interp/src/interp/mod.rs`, and `crates/smlib-sys/csrc/smlib_shim.h` as serialized chokepoint files.
- Always run `cargo test --release --workspace` before releasing a stage lock.
