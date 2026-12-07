# `sm_car` Batch Simulation Toolkit — Handoff (`DESKTOP-DRAGOS`)

> **Generated:** 2026-12-07 | **Branch:** `main` (fork `origin` = `https://github.com/ProNoob1029/MATLAB-Vehicle-Model.git`, `upstream` = `https://github.com/ARTTU-Software/MATLAB-Vehicle-Model.git`)
> **Workspace Path (identical on both machines):** `C:\Users\Dragos\Documents\Formula\Vehicle Dynamics\Vehicle Model\Models\MATLAB-Vehicle-Model`

---

## 1. First Step When Resuming on `DESKTOP-DRAGOS`

`DESKTOP-DRAGOS` was last synced at commit `acd8c56`. Pull latest `origin/main` first to pick up the `mu*_out` friction fix (`923d1ee`), updated Word docs (`43df0d0`), and this file:

```powershell
git pull --ff-only origin main
git status -s
```

---

## 2. Non-Negotiable Constraints

- **Never modify** `sm_car.slx` or `SSVT_FSAE.prj`.
- **Discard stray MATLAB-touched binaries** before every commit:
  ```powershell
  git checkout -- Libraries/Vehicle/Utilities/Custom_lib.slx Libraries/Event/Scene/Double_Lane_Change/Double_Lane_Change_trajectory_default.mat
  ```
- **Line endings & encoding:**
  - `run_batch_headless.bat`: **strict ASCII + CRLF** (no UTF-8 dashes/arrows, no bare LF).
  - `run_batch_headless.sh`: **strict Unix LF** (no CRLF).
- **Word `.docx` updates:** Preserve exact original `<?xml ...><w:document ...>` prefix (including `xmlns:w14`/`xmlns:w15` referenced by `mc:Ignorable`) and `</w:document>` suffix verbatim — splice only `<w:body>...</w:body>`, and always verify with bounded-timeout Microsoft Word COM `Documents.Open` + `ComputeStatistics`.
- **Branching:** Work directly on `main` (user prefers no git worktrees unless explicitly requested).
- **PowerShell 5.1:** Do not use `&&` / `||` command chaining; check `$LASTEXITCODE` explicitly.

---

## 3. Hardware Profiles & Measured Environments

| Machine | CPU / TDP | RAM & Pagefile (Commit Limit) | MATLAB & Compiler | Notes |
|---|---|---|---|---|
| **`DESKTOP-DRAGOS`** (primary target) | Intel Core i3-8100 (4c/4t @ 3.60 GHz, **65 W desktop**) | 15.87 GB RAM + 5.75 GB pagefile (**21.62 GB** commit) | R2026b Update 1 + MSVC 2026 (`MSVC180` 18.0) | **No thermal throttling** under 3 concurrent Rapid Accel workers. Recommend bumping Windows pagefile to 12–16 GB for overnight 3w margin. |
| **`DESKTOP-KQLHE20`** (laptop) | Intel Core i7-7700HQ (4c/8t, **45 W laptop**) | 15.9 GB RAM + 6.4 GB pagefile (~22.1 GB commit) | R2026b + MSVC 2026 (`MSVC180`) | Laptop 45 W TDP caps multi-worker scaling at ~2.0× regardless of worker count; 2w `Normal + FastRestart` is optimal here. |

---

## 4. Current Toolkit Architecture

Everything is auto-discovered by MATLAB from repo root via the `+batch_sim/` namespace package (zero `addpath` / `.prj` changes required):

| File | Lines | Responsibility |
|---|---:|---|
| `sm_car_batch_sim.m` | 188 | Public entry point: config load, lightweight/full bootstrap, baseline snapshot & `onCleanup` restore, serial/parallel dispatch, manifest/ZIP, summary return. |
| `+batch_sim/Config.m` | 245 | Defaults (`simulationMode`, `rapidTargetCacheDir`, `rebuildRapidTarget`, `rapidFallbackToNormal`, `staggerLoadSec`, `staggerCompile`, `minFreeCommitGB`, `enableBatchLog`, `persistentWorkerCache`, etc.), `makeRun`, JSON merge, mode normalization, run normalization, result schema (`simMode`). |
| `+batch_sim/Workspace.m` | 232 | Full & lightweight `evalc`-collapsed project bootstrap (using `~isfile(Custom_lib.slx)` so `Custom_lib.slx` is never spuriously rebuilt -> ~14.5 s boot), baseline capture/restore (including all 8 `mu*_in`/`mu*_out` params, `SimulationMode`, `StartFcn`), `prepareModel`, `disableFastRestart`. |
| `+batch_sim/Maneuvers.m` | 382 | Native maneuver configuration, aliases, automatic `MFEval`/`MFMbody` tire class switching (CRG tracks), and ISO3888 / Low Speed Steer / Mallory Park fallbacks. |
| `+batch_sim/Tweaks.m` | 215 | Per-run hooks (`muScale` across all 8 `mu*_in`/`mu*_out`, mass, controller/TV + Achilles `TireA1`/`TireA2` shim, `stopTime`, `customHook`/`customHookExpr`) and Fast Restart tunable reset. |
| `+batch_sim/Execution.m` | 651 | Worker sizing, Fast Restart & Rapid Accelerator structural grouping with balanced proportional chunking (`6->[2,2,2]`, `12->[4,4,4]`), cold/warm `[FR]` loop with `ResourceGate` compile gate, and dedicated `[RA]` Rapid Accelerator RTP loop with automatic Normal fallback. |
| `+batch_sim/Parallel.m` | 128 | Client `WorkerCache.prepareClient` + `ResourceGate.prepareClient`, `captureWorkerEnv`, `parpool('Processes')` lifecycle, `DataQueue` streaming, `parfeval` dispatch, crash handling, clean pool teardown (`releaseAllOnPool` -> `delete(pool)`). |
| `+batch_sim/WorkerCache.m` | 636 | `handle` lease class for persistent `work/par_worker_slot_1..N` caches: atomic `mkdir` `.slot_lock`, `<1 ms` live-PID staleness checks (`.NET Process.GetProcessById` / `/proc`), release/arch mismatch reset, donor-slot seeding, legacy `par_worker_<PID>` pruning, `cleanAll(root)`. |
| `+batch_sim/ResourceGate.m` | 310 | Cross-worker RAM protection: auto/explicit `staggerLoadSec` (`0/5/8 s`), `minFreeCommitGB` headroom guard, and atomic PID-safe `compile_gate.lock` automatically released via Simulink `StartFcn` the instant compilation ends. |
| `+batch_sim/RapidAccel.m` | 675 | Persistent Rapid Accelerator target cache (`work/rapid_targets/<key>/` with real `sm_car.slx` SHA-256 fingerprint), isolated 1-worker cold builds, dynamic `<mdl>_targ_data_map.m` RTP parser & baseline verifier, runtime-only slot sync (`~138 MB`), `build_rtp.mat` patching, and mixed-batch Normal fallback. |
| `+batch_sim/workerRunGroup.m` | 123 | Standalone `@batch_sim.workerRunGroup` `parfeval` worker entry point; maintains persistent slot lease, staggered `load_system`, stable `[W1]/[W2]` labels, and `__release_cache__` teardown hook. |
| `+batch_sim/workerBuildRapidTarget.m` | 30 | Standalone `@batch_sim.workerBuildRapidTarget` isolated 1-worker cold build entry point (keeps ~10 GB build heap off client and frees it to OS before N-worker sweep). |
| `+batch_sim/Progress.m` | 415 | Live TUI queue preview banner (`[RA group]`/`[FR group]`), real-time `[W1]/[W2]` timestamped events via `DataQueue` (`[RA]`/`[FR]`/`[RAM]`/`BUILD`/`READY`), progress bar + ETA, smart ANSI color detection, aligned summary table (`Mode` column). |
| `+batch_sim/BatchLog.m` | 487 | Crash-resilient line-flushed overnight logging into `<outputDir>`: `batch.log` (host/git/live `proc`/`free`/`commitFree` RAM + `RAMGuard` header), `batch_events.jsonl`, `batch_config_snapshot.json`, atomic `batch_manifest.csv` checkpoints (`PENDING`->`RUNNING`->`OK`/`SKIPPED`/`FAILED`), and `errors/run_<idx>_<tag>_error.txt`. |
| `+batch_sim/Logging.m` | 333 | Prefers typed root outport `out.yout` (`OutBus`) with legacy `out.logsout_sm_car` fallback; OutBus-aware `logBuses`/`logElements`/`logSignalPaths` (`*` wildcards) preserving `sm_car_plot_data(data)` compatibility; `extractEndTime`. |
| `+batch_sim/IO.m` | 108 | `-v7` (auto-upgrading to `-v7.3` >2 GB) MAT export, filename slugging, manifest CSV, ZIP (bundling `batch.log`, `batch_events.jsonl`, `batch_config_snapshot.json`), SDI cleanup. |
| `run_batch_headless.bat` / `.sh` | 302 / 314 | Headless `-batch` launchers with colorized pre-flight host/RAM/JSON dashboard and CLI flags (`--default`, `--workers N`, `--rapid`, `--rebuild-rapid`, `--no-zip`, `--clean-cache`, `--log <file>`, `--no-color`, `--no-pause`, `-h`). |
| `sm_car_batch_ui.html` | 1,580 | Standalone zero-dependency browser config builder (synced with Rapid Accel, RAM stagger/guard, `enableBatchLog`, `persistentWorkerCache`, `cleanWorkerCache`, `PostBus`, and all CLI flags). |
| `Batch_Simulation_User_Guide.docx` | 10 pp | Team usage tutorial (updated for Phase 11 Rapid Accelerator & RAM staggering). |
| `Batch_Simulation_Technical_Reference.docx` | 16 pp | Architecture, memory dynamics, `OutBus` migration, Rapid Accelerator research & production engine, Phases 1–11 timeline, quirks, TODO roadmap (updated for Phase 11). |

---

## 5. Completed Commit History (Latest First)

- `43df0d0` — Document `DESKTOP-DRAGOS` Rapid Accel benchmark & `mu*_out` fix in both Word docs.
- `923d1ee` — Fix `muScale` bug: apply, snapshot, and restore **both** `mu*_in` and `mu*_out` in `Tweaks.m` & `Workspace.m` (verified in 2w Fast Restart: `RdBus.TyreScaling` = `1.00`, `0.45`, `[1.0, 0.5]`, `0.65` with zero fallback).
- `acd8c56` — Add persistent lock-protected worker cache slots (`+batch_sim/WorkerCache.m`, `--clean-cache` CLI flag); verified E2E with 2w cold vs. warm runs (`-48` to `-50 s/worker`, `-12.3%` on fresh pool startup) and full `BatchLog` E2E verification (`batch.log`, `batch_events.jsonl`, error dump, manifest, 6-file ZIP).
- `3f24308` — Add crash-resilient overnight logging (`+batch_sim/BatchLog.m`).
- `f9505c1` — Add live `DataQueue` parallel progress streaming (`+batch_sim/Progress.m`) and upgraded colorized headless TUI launchers.
- `61758a0` — Refactor monolithic `sm_car_batch_sim.m` into `+batch_sim/` package.
- `2b61e74` — Migrate output extraction & filtering to upstream `out.yout` (`OutBus`) and split docs into User Guide + Technical Reference.
- `0b427d1` — Initial batch simulation toolkit, Web UI, headless launchers, and docs.

---

## 6. Key Benchmark & Rapid Accelerator Findings (`DESKTOP-DRAGOS`)

Apples-to-apples **12-run 6 s `WOT Braking` (`MFEval`, `Default`, `-v7` MAT export)** measured on `DESKTOP-DRAGOS` (i3-8100 65 W, 15.87 GB RAM, 21.62 GB commit limit, MSVC 2026):

| Mode | Core Batch / Sweep Wall | End-to-End Launcher Wall | Warm Run Avg | Steady Throughput | Peak Worker `proc` / System Commit | Upfront Build |
|---|---:|---:|---:|---:|---:|---:|
| **2w Normal + FastRestart** | `1,106.8 s` (`18m 27s`) | `1,201.5 s` (`20m 02s`) | `128.2 s` (`323.7 s` cold) | `63.9 s/run` | `8.4 GB/w` / `19.30 GB` (`2.32 GB` free) | `0 min` |
| **3w Rapid Accel (Cached)** | **`702.2 s` (`11m 42s`, 1.58×)** | **`724.9 s` (`12m 05s`, 1.66×)** | **`121.5 s`** (`153.6 s` 1st) | **`40.5 s/run`** | **`6.7 GB/w`** / `20.13 GB` (`1.49 GB` free) | `21m 15s` once |
| **3w Rapid Accel (1st Build + Sweep)** | `1,977.2 s` (`32m 57s`) | `2,390.2 s` (`39m 50s`) | — | `40.5 s/run` | `10.9 GB` / `15.93 GB` (build) | `1,275.0 s` |

- **Desktop conclusion:** Unlike the 45 W laptop, `DESKTOP-DRAGOS` did **not** throttle at 3 workers (`121.5 s/run` warm vs. `127.7 s/run` on 2w Normal+FR).
  - **Cached reuse:** Wins immediately from Run #1 (**1.58×–1.66× faster**).
  - **Cold build + single sweep break-even:** **`~49 runs`** (~58 min; saves ~20 min at 100 runs, or ~41 min cached).
  - **Exact solver parity:** On `mu100`, Normal vs. Rapid Accel matched to `|Δmax(vx)| = 7.25e-7 m/s` (`15.893953 m/s`) and `|Δyaw| = 5.8e-9 rad`.
- **Critical Rapid Accelerator implementation details (`sm_car.slx`):**
  1. `Simulink.BlockDiagram.buildRapidAcceleratorTarget('sm_car')` builds cleanly with MSVC 2026 (`sm_car.dll` ~62–65 MB, `sm_car.slxc` ~33–34 MB, `build_rtp.mat` ~150 KB).
  2. Runtime-only worker seed (skipping `*.c`, `*.h`, `*.obj`, `tlc`) is only `~138 MB/worker` (`0.71 s` to copy to 3 workers).
  3. `setBlockParameter` fails under `RapidAcceleratorUpToDateCheck = 'off'`, and in-memory `RapidAcceleratorParameterSets` is silently ignored because `parameters(2).map` is empty (`Visual` is the only `VariableId`).
  4. **Working zero-rebuild injection:** `build_rtp.mat` stores **`parameters` directly as a top-level MAT variable** (not nested under `rtp.parameters`). Patching each worker's isolated `slprj/raccel/sm_car/build_rtp.mat` (from a clean `build_rtp_bak.mat` loaded with `-mat`) before `sim()` overrides any runtime `rtP` value cleanly!
  5. Verified 1-based indices in `parameters(2).values` (`WOT Braking`, `MFEval`, `Default`, `numel = 2077`):
     - `545:552` — `MuScalingbyPosition` (`muFL_in`, `muFL_out`, `muFR_in`, `muFR_out`, `muRL_in`, `muRL_out`, `muRR_in`, `muRR_out`)
     - `48:49` — `PedalAbstractDiscDisc_brk_max_p_a1/a2`
     - `557:562` / `563:568` / `569:574` — Steer / Accel / Brake 6-pt sequence values (`642:647`, `657:662`, `786:791` time breakpoints)
     - `606` — `PowerControl_trq_ratio_front`
     - `parameters([5:8, 16:19, 27:30, 38:41]).values` — 16 MFeval CPI tire `parameterStruct` entries (`.LMUX`, `.LMUY`)
  6. **Requires separate cached build (cannot patch post-compile):** Maneuver/Driver/Scene/Road variants, Tire class (`MFEval`/`MFMbody`), Controller variants, compile-time Simscape params (`Vehicle.Chassis.Body.m`), lookup-table array lengths, `OutBus` schema.

---

## 7. Known Quirks & Gotchas

- **R2026b serial `-batch` exit hang:** When `sm_car.slx` is loaded on the client (`numWorkers = 1`), MATLAB R2026b can hang at shutdown trying to close the dirty model. Parallel mode (`numWorkers >= 2` + `lowMemoryMode = true` + `delete(gcp)`) exits cleanly with code `0`.
- **`Mu Scaling by Position` Ice Patch box:** `mu*_in` applies *only* inside `X ∈ [60, 90] m, Y ∈ [-30, 0] m`; `mu*_out` governs the rest of the track. Fixed in `923d1ee` so `muScale` sets all 8 parameters. Note that default `WOT Braking` uses `0.70` throttle (`~0.33 g` at `t ≤ 3 s`), so low-`mu` differences become pronounced during full `1.0` throttle, braking, or cornering maneuvers.
- **CRG tracks:** Require `MFMbody` tire class (handled automatically by `Maneuvers.resolveTireClass`).
- **Torque Vector 4 Motor:** Needs Achilles `Vehicle.Chassis.TireA1`/`TireA2` shim (handled automatically by `Tweaks.applyAll`).

---

## 8. Prioritized Next Steps (Roadmap)

1. **[DONE — Phase 11]** Optional Rapid Accelerator Mode (`cfg.simulationMode = 'rapid-accelerator'`), `ResourceGate` RAM staggering (`staggerLoadSec`, `minFreeCommitGB`, `StartFcn`-released `staggerCompile`), balanced proportional group chunking (`6->[2,2,2]`, `12->[4,4,4]`), Web UI sync (`sm_car_batch_ui.html`), `~isfile(Custom_lib.slx)` lightweight boot fix, and `923d1ee` 4-run verification on `DESKTOP-DRAGOS`.
2. **Dynamic Per-Run Work-Stealing:** Dispatch individual runs dynamically to idle workers (in Rapid Accelerator) so heterogeneous run durations (e.g., long wet-wheelspin integration) don't leave workers idle during the end-of-batch tail.
3. **Serial Headless R2026b Exit Guard:** Avoid the shutdown deadlock when `numWorkers == 1` in `matlab -batch` (e.g., `bdclose('all')` / `Simulink.sdi.clear` testing or single-worker `parpool(1)` option).

---

## 9. Reference Threads

- Earlier desktop foundation thread: `[sm_car Batch Simulation Toolkit](t3-thread://v2/e78738fb-2c39-40cf-9483-4965a47e6916/mcp:77a4be0a-d518-42bb-a42c-51131663e520)`
- `DESKTOP-DRAGOS` 12-sim benchmark thread: `[Benchmark 3w Rapid Accel vs 2w Normal+FR on DESKTOP-DRAGOS](t3-thread://v2/e78738fb-2c39-40cf-9483-4965a47e6916/mcp:launch:aba253f6717a46ec9ccc796545f932c4bfe10d8d9e8a250cf873592aee0c444e)`
