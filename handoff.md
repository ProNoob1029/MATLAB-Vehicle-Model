# `sm_car` Batch Simulation Toolkit — Handoff (`DESKTOP-DRAGOS` on `D:\Formula`)

> **Generated:** 2026-12-07 | **Branch:** `main` (fork `origin` = `https://github.com/ProNoob1029/MATLAB-Vehicle-Model.git`, `upstream` = `https://github.com/ARTTU-Software/MATLAB-Vehicle-Model.git`)
> **New Primary Workspace Path (`DESKTOP-DRAGOS`, separate SSD):** `D:\Formula\Vehicle Dynamics\Vehicle Model\Models\MATLAB-Vehicle-Model`
> **Laptop Path (`DESKTOP-KQLHE20`):** `C:\Users\Dragos\Documents\Formula\Vehicle Dynamics\Vehicle Model\Models\MATLAB-Vehicle-Model`

---

## 1. First Steps When Resuming in the New `D:\Formula` Thread

1. **Verify repo is synced on `D:`:**
   ```powershell
   git status -s
   git log -n 5 --oneline
   ```
   *(If behind `origin/main`, run `git pull --ff-only origin main`.)*
2. **Optional cleanup of old `C:` copy** (once you confirm this new thread is running inside `D:\Formula\...`):
   ```powershell
   Remove-Item -Recurse -Force "C:\Users\Dragos\Documents\Formula"
   ```
3. **Optional one-time worker cache reset on `D:`:**
   If Simulink complains about old `C:` paths inside `work/par_worker_slot_1..3` on the first run from `D:`, pass `--clean-cache` once (this clears worker slots while preserving `work/rapid_targets/`!).
4. **Immediate Next Task — Run the `CRG Balkans` Rapid Accelerator E2E Test:**
   - With `dd6f514` (`%TEMP%\smr_<pid>` short temp staging) + `c7ffc63` (`MFMbody` OutBus/SignalLogging shim), **`CRG Balkans` (`MFMbody` + 3D OpenCRG) is now proven to build cleanly in Rapid Accelerator mode** (`161 .c` files -> `Successfully built the rapid accelerator target`).
   - Run an E2E `CRG Balkans` Rapid Accelerator test (`simulationMode = 'rapid-accelerator'`, `numWorkers = 3`, e.g., 3–6 runs of `CRG Balkans` `stopTime = 15` s) to:
     1. Build & cache `work/rapid_targets/CRG_Balkans_MFMbody_Default_<hash>/` via the isolated 1-worker builder pool (now using short temp staging — no 260-char `MAX_PATH` error!).
     2. Verify `runRapidSim(..., useSignalLogging=true)` collects `out.logsout_sm_car` cleanly across 3 workers and matches our Normal+FR `CRG Balkans` baseline (`t_end = 14.99–15.00 s`, `maxVx = 14.5976 m/s`, `maxGy = 21.5847 m/s^2`, `endXY = (131.8, -30.9) m`).
     3. Measure 3w cached Rapid Accelerator speed & RAM on `CRG Balkans` vs Normal+FR (`~32.5 min/run` warm FR on 3w, `8.45 GB/w` -> Rapid should cut RAM by `~1.7–2 GB/w` and avoid pagefile pressure!).
   - *(Optional `D:` SSD optimization)*: Consider placing Rapid Accelerator's short staging dir on `D:` (e.g. `D:\Formula\.tmp_smr_<pid>` or `fullfile(projectRoot, 'work', 'rt_b_<pid>')` — now 22 chars shorter on `D:\Formula`) so C-codegen/MSVC `.obj` writes also stay off the Windows `C:` SSD!

---

## 2. Non-Negotiable Constraints

- **Never modify** `sm_car.slx` or `SSVT_FSAE.prj`.
- **Discard stray MATLAB-touched binaries** before every commit:
  ```powershell
  git checkout -- Libraries/Vehicle/Utilities/Custom_lib.slx Libraries/Event/Scene/Double_Lane_Change/Double_Lane_Change_trajectory_default.mat
  ```
  *(Note: `Workspace.ensureProjectLoaded` now uses `~isfile(customLibPath)`, so `Custom_lib.slx` is no longer touched during lightweight headless boots; `Double_Lane_Change_trajectory_default.mat` may still be touched when `sm_car_import_maneuver_data` runs.)*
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
| **`DESKTOP-DRAGOS`** (primary target) | Intel Core i3-8100 (4c/4t @ 3.60 GHz, **65 W desktop**) | 15.87 GB RAM + dynamic pagefile (~21.6+ GB commit) | R2026b Update 1 + MSVC 2026 (`MSVC180` 18.0) | **No thermal throttling** under 3 concurrent workers. Repo moved to separate **`D:\Formula`** SSD (`55+ GB` free) to separate simulation/cache I/O from Windows on `C:`. |
| **`DESKTOP-KQLHE20`** (laptop) | Intel Core i7-7700HQ (4c/8t, **45 W laptop**) | 15.9 GB RAM + 6.4 GB pagefile (~22.1 GB commit) | R2026b + MSVC 2026 (`MSVC180`) | Laptop 45 W TDP caps multi-worker scaling at ~2.0× regardless of worker count; 2w `Normal + FastRestart` is optimal here. |

---

## 4. Current Toolkit Architecture

Everything is auto-discovered by MATLAB from repo root via the `+batch_sim/` namespace package (zero `addpath` / `.prj` changes required):

| File | Lines | Responsibility |
|---|---:|---|
| `sm_car_batch_sim.m` | 210 | Public entry point: config load, lightweight/full bootstrap, baseline snapshot & `onCleanup` restore, Rapid target preparation, serial/parallel dispatch, manifest/ZIP, summary return. |
| `+batch_sim/Config.m` | 245 | Defaults (`simulationMode`, `rapidTargetCacheDir`, `rebuildRapidTarget`, `rapidFallbackToNormal`, `staggerLoadSec`, `staggerCompile`, `minFreeCommitGB`, `enableBatchLog`, `persistentWorkerCache`, etc.), `makeRun`, JSON merge, mode normalization, run normalization, result schema (`simMode`). |
| `+batch_sim/Workspace.m` | 260 | Full & lightweight `evalc`-collapsed project bootstrap (`~isfile(Custom_lib.slx)` -> ~14.5 s boot), baseline capture/restore (all 8 `mu*_in`/`mu*_out`, `SimulationMode`, `StartFcn`, `Rate Transition/Commented`, `SaveOutput`, `SignalLogging`, `SignalLoggingName`), `prepareModel`, `disableFastRestart`. |
| `+batch_sim/Maneuvers.m` | 400 | Native maneuver configuration, aliases, automatic `MFEval`/`MFMbody` tire class switching (CRG tracks), in-memory `MFMbody` `OutBus`/`SignalLogging` compatibility shim (`Rate Transition` commented + `logsout_sm_car`), and ISO3888 / Low Speed Steer / Mallory Park fallbacks. |
| `+batch_sim/Tweaks.m` | 215 | Per-run hooks (`muScale` across all 8 `mu*_in`/`mu*_out`, mass, controller/TV + Achilles `TireA1`/`TireA2` shim, `stopTime`, `customHook`/`customHookExpr`) and Fast Restart tunable reset. |
| `+batch_sim/Execution.m` | 660 | Worker sizing, Fast Restart & Rapid Accelerator structural grouping with balanced proportional chunking (`6->[2,2,2]`, `12->[4,4,4]`), cold/warm `[FR]` loop with `ResourceGate` compile gate, and dedicated `[RA]` Rapid Accelerator RTP loop (`runRapidSim` supporting `SaveOutput='off'`/`SignalLogging='on'` for `MFMbody`) with automatic Normal fallback. |
| `+batch_sim/Parallel.m` | 128 | Client `WorkerCache.prepareClient` + `ResourceGate.prepareClient`, `captureWorkerEnv`, `parpool('Processes')` lifecycle, `DataQueue` streaming, `parfeval` dispatch, crash handling, clean pool teardown (`releaseAllOnPool` -> `delete(pool)`). |
| `+batch_sim/WorkerCache.m` | 636 | `handle` lease class for persistent `work/par_worker_slot_1..N` caches: atomic `mkdir` `.slot_lock`, `<1 ms` live-PID staleness checks (`.NET Process.GetProcessById` / `/proc`), release/arch mismatch reset, donor-slot seeding, legacy `par_worker_<PID>` pruning, `cleanAll(root)`. |
| `+batch_sim/ResourceGate.m` | 310 | Cross-worker RAM protection: auto/explicit `staggerLoadSec` (`0/5/8 s`), `minFreeCommitGB` headroom guard, and atomic PID-safe `compile_gate.lock` automatically released via Simulink `StartFcn` the instant compilation ends. |
| `+batch_sim/RapidAccel.m` | 720 | Persistent Rapid Accelerator target cache (`work/rapid_targets/<key>/` with real `sm_car.slx` SHA-256 `b7f8dd96bd9dbb54`), isolated 1-worker cold builds staged in short `%TEMP%\smr_<pid>` dirs (avoids Windows 260-char `MAX_PATH`), dynamic `<mdl>_targ_data_map.m` RTP parser & baseline verifier, short per-slot `r/<hash10>` runtime sync (`~138 MB`), `build_rtp.mat` patching, nested-cause error reporting, and mixed-batch Normal fallback. |
| `+batch_sim/workerRunGroup.m` | 123 | Standalone `@batch_sim.workerRunGroup` `parfeval` worker entry point; maintains persistent slot lease, staggered `load_system`, stable `[W1]/[W2]` labels, and `__release_cache__` teardown hook. |
| `+batch_sim/workerBuildRapidTarget.m` | 30 | Standalone `@batch_sim.workerBuildRapidTarget` isolated 1-worker cold build entry point (keeps ~10 GB build heap off client and frees it to OS before N-worker sweep). |
| `+batch_sim/Progress.m` | 415 | Live TUI queue preview banner (`[RA group]`/`[FR group]`), real-time `[W1]/[W2]` timestamped events via `DataQueue` (`[RA]`/`[FR]`/`[RAM]`/`BUILD`/`READY`), progress bar + ETA, smart ANSI color detection, aligned summary table (`Mode` column). |
| `+batch_sim/BatchLog.m` | 487 | Crash-resilient line-flushed overnight logging into `<outputDir>`: `batch.log` (host/git/live `proc`/`free`/`commitFree` RAM + `RAMGuard` header), `batch_events.jsonl`, `batch_config_snapshot.json`, atomic `batch_manifest.csv` checkpoints, and `errors/run_<idx>_<tag>_error.txt`. |
| `+batch_sim/Logging.m` | 333 | Prefers typed root outport `out.yout` (`OutBus`) with legacy/MFMbody `out.logsout_sm_car` fallback; OutBus-aware `logBuses`/`logElements`/`logSignalPaths` (`*` wildcards) preserving `sm_car_plot_data(data)` compatibility; `extractEndTime`. |
| `+batch_sim/IO.m` | 108 | `-v7` (auto-upgrading to `-v7.3` >2 GB) MAT export, filename slugging, manifest CSV, ZIP (bundling `batch.log`, `batch_events.jsonl`, `batch_config_snapshot.json`), SDI cleanup. |
| `run_batch_headless.bat` / `.sh` | 302 / 314 | Headless `-batch` launchers with colorized pre-flight host/RAM/JSON dashboard and CLI flags (`--default`, `--workers N`, `--rapid`, `--rebuild-rapid`, `--no-zip`, `--clean-cache`, `--log <file>`, `--no-color`, `--no-pause`, `-h`). |
| `sm_car_batch_ui.html` | 1,580 | Standalone zero-dependency browser config builder (synced with Rapid Accel, RAM stagger/guard, `enableBatchLog`, `persistentWorkerCache`, `cleanWorkerCache`, `PostBus`, and all CLI flags). |
| `Batch_Simulation_User_Guide.docx` | 10 pp | Team usage tutorial (Word COM verified, up to date through Phase 11 + MFMbody/MAX_PATH fixes). |
| `Batch_Simulation_Technical_Reference.docx` | 16 pp | Architecture, memory dynamics, `OutBus` migration, Rapid Accelerator engine & benchmarks, Phases 1–11 timeline, quirks, TODO roadmap (Word COM verified, up to date). |

---

## 5. Recent Completed Commits & Verified Results (`DESKTOP-DRAGOS`)

- **`dd6f514`** — Fix Windows 260-char `MAX_PATH` failure in Rapid Accelerator builds (`%TEMP%\smr_<pid>` staging, `slotDir/r/<hash10>` worker slot paths, `extractDeepestCause`).
- **`c7ffc63`** — Fix `MFMbody` CRG `OutBus` mismatch via in-memory `Rate Transition` comment + `SignalLogging` (`logsout_sm_car`) shim; verified with 3-worker `CRG Balkans` 6 × 15 s stress test (**6/6 OK**, `8.41–8.47 GB/w` on 16 GB RAM with zero OOMs, `60 s` RAM headroom pause freed `+1.2 GB` before `[W3]` compile, `31.37 MB` 10-file ZIP) + confirmed `CRG Balkans` Rapid build succeeds (`161 .c` files -> `sm_car.dll`).
- **`023d244`** — Add Rapid Accelerator mode (`RapidAccel.m`, `workerBuildRapidTarget.m`), RAM staggering & `StartFcn`-released compile gate (`ResourceGate.m`), balanced proportional chunking (`6->[2,2,2]`, `12->[4,4,4]`), `~isfile(Custom_lib.slx)` lightweight boot fix (`14.5 s` boot), `--rapid`/`--rebuild-rapid` CLI flags, Web UI sync, and Word doc updates. Verified E2E:
  - **2w Normal+FR + Compile Gate (`WOT Braking`, 4 × 6 s):** 4/4 OK (`10m 59s`), `[W1]` released compile gate at `77.5 s` via `StartFcn`, `commitFree >= 2.86 GB`, exact physics parity (`mu100`: `15.893953 m/s`, `mu055`: `15.887435 m/s`, `split_lr`: `+0.0020535 rad`, `split_rl`: `-0.0020318 rad`).
  - **3w Rapid Accel Cold Build + Sweep (`WOT Braking`, 6 × 6 s):** 6/6 OK (build `1258.5 s` once -> cached `work/rapid_targets/WOT_Braking_MFEval_Default_6eb1ba9eb2/`, 6-run sweep `6m 48s`, `mu=545:552` dynamically mapped, `commitFree >= 1.68 GB`, exact `~1e-6` parity).
  - **2w Cached Hit + Mixed `+25 kg` Normal Fallback (`--rapid --workers 2`):** 3/3 OK (`6m 53s`), `0 s` build cache hit, `#01`/`#02` `[RA]` (`1m43s` / `1m28s`) + `#03 heavy25` `Norm` (`4m51s`, `14.998672 m/s`).

---

## 6. Known Quirks & Key Technical Notes

- **`MFMbody` (`CRG Balkans`, `CRG Balkans End`, `CRG Germania`) vs `MFEval`:**
  - `MFMbody` emits a different tire bus schema than `sm_car/OutBus` (`MFEval`-only), so `Maneuvers.configure` switches to `logsout_sm_car` automatically in memory and `Workspace.restoreBaseline` restores `OutBus` afterward.
  - **`muScale` applies to `MFEval` maneuvers only:** `MFMbody` tires do not consume `sm_car/Road/Mu Scaling by Position`; friction scaling on `MFMbody` CRG tracks would require scaling `.tir` / `Vehicle.Chassis.Tire` `LMUX`/`LMUY` (good future feature if needed).
- **Pre-cached Rapid Accelerator target already on `D:`:** `work/rapid_targets/WOT_Braking_MFEval_Default_6eb1ba9eb2/` (`138 MB`, real `sm_car.slx` SHA-256 `b7f8dd96bd9dbb54`) is ready for instant reuse.
- **R2026b serial `-batch` exit hang:** Parallel mode (`numWorkers >= 2` + `lowMemoryMode = true` + `delete(gcp)`) exits cleanly with code `0`.

---

## 7. Prioritized Next Steps (New Thread on `D:\Formula`)

1. **Test `CRG Balkans` Rapid Accelerator E2E on `D:\Formula`** (`dd6f514` + `c7ffc63`): Verify isolated cold build (`%TEMP%\smr_<pid>`), `useSignalLogging = true` (`logsout_sm_car`) collection in `runRapidSim`, 3w cached speed/RAM vs Normal+FR (`~32.5 min/run` FR), and exact physics match (`maxVx = 14.5976 m/s`, `maxGy = 21.5847 m/s^2`, `endXY = (131.8, -30.9) m`).
2. *(Optional)* Move Rapid staging dir onto `D:` (or make `rapidStageDir` configurable / short on `projectRoot` drive when path length allows) so MSVC `.obj` build I/O also stays off `C:`.
3. *(Optional)* Add `MFMbody` tire friction scaling (`LMUX`/`LMUY`) so `muScale` works on CRG tracks too.
4. **Dynamic Per-Run Work-Stealing** for Rapid Accelerator heterogeneous-duration sweeps.
5. **Serial Headless R2026b Exit Guard** for `numWorkers == 1` `-batch` runs.
