---
name: wasm-safe-bevy
description: Configures Trunk WASM bundling from scratch and enforces wasm32-unknown-unknown compatibility across dependencies, timing, file I/O, and solver concurrency. Use whenever modifying Cargo.toml, build files, threading, or platform-specific code.
---

# WASM Setup & Portability Rules

## 1. Scaffolding WASM From Scratch (Trunk)
The existing Bevy project has no WASM setup yet. Add and maintain:
- Root `index.html` configured for `trunk` (`<link data-trunk rel="rust" data-wasm-opt="z" />` and `<link data-trunk rel="copy-dir" href="assets" />` if assets exist) with full-viewport canvas CSS (`margin: 0; overflow: hidden;`).
- Root `Trunk.toml` configured so `trunk build` and `trunk serve` compile cleanly for `wasm32-unknown-unknown`.
- If `getrandom` is pulled in transitively by any crate, enable its WASM JS backend feature (`wasm_js` / `js` matching the crate version) under `[target.'cfg(target_arch = "wasm32")'.dependencies]`.

## 2. Forbidden APIs & Cross-Platform Replacements
- **Time:** Never call `std::time::Instant::now()` (panics on `wasm32`). Use `web_time::Instant` or Bevy's `Time` resource.
- **Threads:** `std::thread::spawn` panics on `wasm32`. Gate TRAC-IK's parallel thread race behind `#[cfg(not(target_arch = "wasm32"))]`, and provide a `#[cfg(target_arch = "wasm32")]` fallback that interleaves KDL-RR and Optimizer iterations in small time-sliced batches within the timeout budget.
- **Filesystem:** Never use `std::fs::read` or `std::env::current_dir` in runtime app code. Use `rfd::AsyncFileDialog` for user uploads and in-memory strings/JSON for exporting/importing robot DH presets and MELFA scripts.