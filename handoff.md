# `sm_car` Batch Simulation Toolkit — Handoff (`DESKTOP-DRAGOS` on `D:\Formula`)

> **Generated:** 2026-12-07 | **Branch:** `main` (fork `origin` = `https://github.com/ProNoob1029/MATLAB-Vehicle-Model.git`, `upstream` = `https://github.com/ARTTU-Software/MATLAB-Vehicle-Model.git`)
> **New Primary Workspace Path (`DESKTOP-DRAGOS`, separate SSD):** `D:\Formula\Vehicle Dynamics\Vehicle Model\Models\MATLAB-Vehicle-Model`
> **Laptop Path (`DESKTOP-KQLHE20`):** `C:\Users\Dragos\Documents\Formula\Vehicle Dynamics\Vehicle Model\Models\MATLAB-Vehicle-Model`

---

## 1. Current State on `D:\Formula`

- **Both flagship Rapid Accelerator targets are compiled & cached on `D:`** under `work/rapid_targets/`:
  1. `WOT_Braking_MFEval_Default_6eb1ba9eb2/` (`138 MB`, `MFEval`, `mu=545:552`)
  2. `CRG_Balkans_MFMbody_Default_18fc838536/` (`129.4 MB`, `MFMbody` + 3D OpenCRG, `mu=560:567`, `useSignalLogging=true`)
- **Live TUI Build & Simulation Progress is active:**
  - Isolated `[RB]` Rapid builds stream live phases (`Model update` -> `Codegen: N .c` -> `[####...] XX% | Compiling C -> OBJ` -> `Linking & RTP`) by polling the short staging dir from the idle client.
  - Normal / FastRestart runs stream exact `[####...] XX% | t=x/T | elapsed | ETA` via a lightweight 15 s worker `timer` polling `SimulationStatus` + `SimulationTime` (excluding compile time from ETA).
  - Rapid Accelerator runs stream 30 s heartbeats and automatically display `[####...] ~XX% | Rapid est | ETA` once any run of the same maneuver completes.
- **Optional cleanup of old `C:` copy** (if still present):
  ```powershell
  Remove-Item -Recurse -Force "C:\Users\Dragos\Documents\Formula"
  ```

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
| `+batch_sim/Execution.m` | 739 | Worker sizing, Fast Restart & Rapid Accelerator structural grouping with balanced proportional chunking (`6->[2,2,2]`, `12->[4,4,4]`), cold/warm `[FR]` & `[RA]` loops, unified output/failure post-processing, and worker `timer` live sim progress monitor. |
| `+batch_sim/Parallel.m` | 128 | Client `WorkerCache.prepareClient` + `ResourceGate.prepareClient`, `captureWorkerEnv`, `parpool('Processes')` lifecycle, `DataQueue` streaming, `parfeval` dispatch, crash handling, clean pool teardown (`releaseAllOnPool` -> `delete(pool)`). |
| `+batch_sim/Util.m` | 176 | Shared process (`currentPid`, `currentHost`), safe JSON I/O (`readJsonSafe`, `writeJsonSafe`), filesystem (`releaseDirSafe`, `restoreFileGenControlSafe`), and atomic PID-validated directory lock helpers used across `WorkerCache`, `ResourceGate`, `RapidAccel`, and `Execution`. |
| `+batch_sim/WorkerCache.m` | 505 | `handle` lease class for persistent `work/par_worker_slot_1..N` caches: atomic `mkdir` `.slot_lock`, `<1 ms` live-PID staleness checks (`.NET Process.GetProcessById` / `/proc`), release/arch mismatch reset, donor-slot seeding, legacy `par_worker_<PID>` pruning, `cleanAll(root)`. |
| `+batch_sim/ResourceGate.m` | 515 | Dynamic live-RAM K-slot counting semaphore (`evaluateRamPolicy`/`attachSessionRamPolicy`: computes safe concurrency `K = 1..W` from `min(sysFreeGB, commitAvailGB)` for both `load_gate_1..K.lock` and `StartFcn`-released `compile_gate_1..K.lock`, e.g. `auto:4/8w` on 32 GB, `auto:off` on 64 GB, `auto:serial` on 16 GB) + `minFreeCommitGB` headroom guard. |
| `+batch_sim/RapidAccel.m` | 1,227 | Persistent Rapid Accelerator target cache (`work/rapid_targets/<key>/` with real `sm_car.slx` SHA-256 `b7f8dd96bd9dbb54`), isolated 1-worker cold builds staged in short `%TEMP%\smr_<pid>_<k>` dirs with live client-side build phase/`.obj` progress polling, dynamic `<mdl>_targ_data_map.m` RTP parser & baseline verifier, short per-slot `r/<hash10>` runtime sync, `build_rtp.mat` patching, nested-cause error reporting, and mixed-batch Normal fallback. |
| `+batch_sim/workerRunGroup.m` | 123 | Standalone `@batch_sim.workerRunGroup` `parfeval` worker entry point; maintains persistent slot lease, staggered `load_system`, stable `[W1]/[W2]` labels, and `__release_cache__` teardown hook. |
| `+batch_sim/workerBuildRapidTarget.m` | 32 | Standalone `@batch_sim.workerBuildRapidTarget` isolated 1-worker cold build entry point (keeps ~10 GB build heap off client and frees it to OS before N-worker sweep). |
| `+batch_sim/Progress.m` | 509 | Live TUI queue preview banner (`[RA group]`/`[FR group]`), real-time `[W1]/[W2]` timestamped events via `DataQueue` (`[RA]`/`[FR]`/`[RAM]`/`BUILD`/`READY`/`PROG` bars + ETA), progress bar + ETA, smart ANSI color detection, aligned summary table (`Mode` column). |
| `+batch_sim/BatchLog.m` | 506 | Crash-resilient line-flushed overnight logging into `<outputDir>`: `batch.log` (host/git/live `proc`/`free`/`commitFree` RAM + `RAMGuard` header + `BUILD_PROG`/`RUN_PROG`), `batch_events.jsonl`, `batch_config_snapshot.json`, atomic `batch_manifest.csv` checkpoints, and `errors/run_<idx>_<tag>_error.txt`. |
| `+batch_sim/Logging.m` | 333 | Prefers typed root outport `out.yout` (`OutBus`) with legacy/MFMbody `out.logsout_sm_car` fallback; OutBus-aware `logBuses`/`logElements`/`logSignalPaths` (`*` wildcards) preserving `sm_car_plot_data(data)` compatibility; `extractEndTime`. |
| `+batch_sim/IO.m` | 108 | `-v7` (auto-upgrading to `-v7.3` >2 GB) MAT export, filename slugging, manifest CSV, ZIP (bundling `batch.log`, `batch_events.jsonl`, `batch_config_snapshot.json`), SDI cleanup. |
| `run_batch_headless.bat` / `.sh` | 302 / 314 | Headless `-batch` launchers with colorized pre-flight host/RAM/JSON dashboard and CLI flags (`--default`, `--workers N`, `--rapid`, `--rebuild-rapid`, `--no-zip`, `--clean-cache`, `--log <file>`, `--no-color`, `--no-pause`, `-h`). |
| `sm_car_batch_ui.html` | 1,580 | Standalone zero-dependency browser config builder (synced with Rapid Accel, RAM stagger/guard, `enableBatchLog`, `persistentWorkerCache`, `cleanWorkerCache`, `PostBus`, and all CLI flags). |
| `Batch_Simulation_User_Guide.docx` | 10 pp | Team usage tutorial (Word COM verified: 10 pp, 2,823 words, up to date through Phase 13). |
| `Batch_Simulation_Technical_Reference.docx` | 21 pp | Architecture, memory dynamics, `OutBus` migration, Rapid Accelerator engine & benchmarks, Phases 1–13 timeline, quirks, completed roadmap (Word COM verified: 21 pp, 5,712 words, up to date). |

---

## 5. Recent Completed Commits & Verified Results (`DESKTOP-DRAGOS`)

- **`78dd50b` / `5af39c6`** — Dynamic live-RAM budget & K-slot counting semaphore (`ResourceGate.evaluateRamPolicy` / `attachSessionRamPolicy`): calculates required RAM (`loadNeed = W*(4.5+crg)+2.0 GB`, `compileNeed = W*(6.0+crg)+2.5 GB`) vs live `min(sysFreeGB, commitAvailGB)` to compute partial concurrency `K = 1..W` (`load_gate_1..K.lock`, `StartFcn`-released `compile_gate_1..K.lock`). Both `staggerLoadSec` and `staggerCompile` now default to `[]` (Auto), and `sm_car_batch_ui.html` exports zero hardcoded RAM flags by default. Verified:
  - **Multi-profile & semaphore unit tests:** `[PASS]` (`8w`/32 GB -> `auto:4/8w` load & `auto:3/8w` compile; `8w`/64 GB -> `auto:off` load & `auto:7/8w` compile; `8w`/16 GB -> `auto:serial` & `auto:on`; busy slot-skip + stale `*_gate*.lock` cleanup).
  - **Live 2w E2E (`WOT Braking`, 2 × 2 s Rapid, zero hardcoded RAM flags):** 2/2 OK (`5m 11s`, exit code `0`), auto-selected `loadGate=auto:serial` + `compileGate=auto:on` from live `8.0 GB` free RAM.
- **`18b9a95`** — Serialize parallel worker `load_system('sm_car')` via atomic PID-validated `load_gate.lock` (superseded by K-slot auto semaphore in `78dd50b`); verified 2w E2E (2/2 OK, `free >= 2.04 GB`).
- **`fb05382`** — Extracted `+batch_sim/Util.m` (PID/host/JSON/atomic dir-lock/fileGen helpers) and unified `finalizeRunOutput`/`recordRunFailure` in `Execution.m`, removing `~407` duplicated lines (`net -230` lines) with zero behavior change; passed `checkcode` + MATLAB functional unit tests.
- **`cd77271`** — Add live Rapid build (`[RB] BUILD` phases + `.obj/.c` %) and simulation (`[W#] PROG` exact Normal/FR `simTime %` + Rapid learned-rate `~XX%` ETA) progress updates to TUI and `batch.log`. Verified E2E:
  - **2w Mixed Rapid + Normal Progress Test (`WOT Braking`, 3 × 6 s):** 3/3 OK (`8m 43s`, exit code `0`), live `PROG` bars confirmed on both `[W1]` Rapid (`~26%` -> `~52%` -> `~78%` ETA) and `[W2]` Normal (`Compiling / initializing...` -> `1%` -> `79%`).
- **`cf64557` / `dd6f514` / `c7ffc63`** — `CRG Balkans` Rapid Accelerator E2E verified on `D:\Formula`:
  - **3w Rapid Accel Cold Build + 6-Run Sweep (`CRG Balkans`, 3 × 15 s + 3 × 5 s):** **6/6 OK** (exit code `0`, `19.45 MB` ZIP, zero fallbacks). Cold build `1127.7 s` (`18m 48s`) -> permanently cached at `work/rapid_targets/CRG_Balkans_MFMbody_Default_18fc838536/` (`129.4 MB`, `mu=560:567`, `useSignalLogging=true`).
  - **Physics parity:** Bit-exact across all 3 workers (`dW1 = 0.00e+00`, `23` elements via `logsout_sm_car`, `maxVx = 16.206059 m/s`, `maxGy = 21.333606 m/s^2`, `endXY = (131.6933, -30.7654) m`), closely matching Normal+FR baseline (`maxVx = 16.197820 m/s` `+0.05%`, `endXY = (131.7558, -30.9484) m` `0.19 m`).
  - **Speed & RAM vs 3w Normal+FR:** `15 s` wall `35m38s–37m25s` (C++ Simscape/OpenCRG-bound, comparable to `32m17s–32m51s` warm FR), while cutting per-worker `proc` RAM from `8.45 GB` -> **`6.04–6.34 GB`** (`~0.18 GB` active MATLAB WS + `0.07 GB` `matlab_sim_host` WS), keeping `commitFree >= 1.37 GB` and `free = 5.4–7.8 GB` with **zero RAM-guard stalls**.
- **`023d244`** — Add Rapid Accelerator mode (`RapidAccel.m`, `workerBuildRapidTarget.m`), RAM staggering & `StartFcn`-released compile gate (`ResourceGate.m`), balanced proportional chunking (`6->[2,2,2]`, `12->[4,4,4]`), `~isfile(Custom_lib.slx)` lightweight boot fix (`14.5 s` boot), `--rapid`/`--rebuild-rapid` CLI flags, Web UI sync, and Word doc updates. Verified E2E:
  - **2w Normal+FR + Compile Gate (`WOT Braking`, 4 × 6 s):** 4/4 OK (`10m 59s`), `[W1]` released compile gate at `77.5 s` via `StartFcn`, `commitFree >= 2.86 GB`, exact physics parity (`mu100`: `15.893953 m/s`, `mu055`: `15.887435 m/s`, `split_lr`: `+0.0020535 rad`, `split_rl`: `-0.0020318 rad`).
  - **3w Rapid Accel Cold Build + Sweep (`WOT Braking`, 6 × 6 s):** 6/6 OK (build `1258.5 s` once -> cached `work/rapid_targets/WOT_Braking_MFEval_Default_6eb1ba9eb2/`, 6-run sweep `6m 48s`, `mu=545:552` dynamically mapped, `commitFree >= 1.68 GB`, exact `~1e-6` parity).
  - **2w Cached Hit + Mixed `+25 kg` Normal Fallback (`--rapid --workers 2`):** 3/3 OK (`6m 53s`), `0 s` build cache hit, `#01`/`#02` `[RA]` (`1m43s` / `1m28s`) + `#03 heavy25` `Norm` (`4m51s`, `14.998672 m/s`).

---

## 6. Known Quirks & Key Technical Notes

- **`MFMbody` (`CRG Balkans`, `CRG Balkans End`, `CRG Germania`) vs `MFEval`:**
  - `MFMbody` emits a different tire bus schema than `sm_car/OutBus` (`MFEval`-only), so `Maneuvers.configure` switches to `logsout_sm_car` automatically in memory and `Workspace.restoreBaseline` restores `OutBus` afterward.
  - **`muScale` on `MFMbody`:** Because `MFMbody` tires ignore `Mu Scaling by Position`, `Tweaks.applyMfmbodyMuScaling` generates cached `.tir` files under `work/tir_cache/` with scaled `LMUX`/`LMUY` and points `Vehicle.Chassis.Tire*.tirFile.Value` to them. Distinct non-unit `MFMbody` `muScale` values are isolated structurally in Fast Restart and Rapid target keys while keeping existing baseline target hashes intact when `muScale` is empty or `1.0`.
- **Pre-cached Rapid Accelerator targets already on `D:`:**
  - `work/rapid_targets/WOT_Braking_MFEval_Default_6eb1ba9eb2/` (`138 MB`, `MFEval`, `sm_car.slx` SHA-256 `b7f8dd96bd9dbb54`)
  - `work/rapid_targets/CRG_Balkans_MFMbody_Default_18fc838536/` (`129.4 MB`, `MFMbody`, `useSignalLogging=true`, `mu=560:567`, 15 `setupParams` RTP slots mapped)
  - `work/rapid_targets/CRG_Balkans_MFMbody_FLC_DYC_V3_3b46100fff/` (`MFMbody`, `FLC_DYC_V3`, `useSignalLogging=true`, 15 `setupParams` RTP slots mapped)
- **`CRG Balkans` lap counter quirk (`sm_car/Check`):** `Count Lap` starts at `nLap = 0` and `Check` stops on strict `nLap > Final_lap` (`Final_lap = 1` default, enabled at `t = 20 s`), so native `CRG Balkans` runs **2 full laps** (standing-start out-lap + flying lap). `rtP.Check_Final_lap` is already in `build_rtp.mat` (setting `0` stops cleanly after Lap 1 with zero rebuild).
- **R2026b serial `-batch` exit guard:** `cfg.headlessSerialExitGuard = true` (default) automatically restores baseline, flushes logs/stdout/stderr, and exits cleanly with exact exit code `0` (or `1` on unhandled error) in top-level serial `matlab -batch` sessions with `sm_car` loaded (`nargout == 0`, `numel(dbstack) == 2`). On Windows it uses `.NET` P/Invoke `kernel32.dll!TerminateProcess(IntPtr(-1), exitCode)` to bypass `DllMain(DLL_PROCESS_DETACH)` (which deadlocks in R2026b once `sm_car` + `MATLABWebUI` are loaded, even under `java.lang.Runtime.halt(0)` via UCRT `ExitProcess`); POSIX falls back to `Runtime.halt`. Never triggers in MATLAB Desktop or wrapper scripts.

---

## 7. Phase 13 Completed & Verified (`DESKTOP-DRAGOS`)

All 5 Phase 13 items + code-review compaction are implemented and verified (`checkcode` 0 warnings across 12 files, `7/7` unit tests, and `3/3` live E2E runs):
1. **Persisted Rapid `secPerSimSec` rate in `rapid_meta.json`** (`RapidAccel.saveLearnedRate` + `Progress.seedRapidRates`) — verified live (`WOT_Braking` updated to `secPerSimSec=59.5964`, `rateSamples=6`; Run #1 immediately displays `[######...] ~28% | Rapid est | ETA`).
2. **Repo-relative Rapid build staging dir** (`<repo>/work/.rb_<pid>_<k>`, `86` chars on `DESKTOP-DRAGOS`, falling back to `%TEMP%\smr_*` only when Windows path length `> 115` chars).
3. **`MFMbody` tire friction scaling (`LMUX`/`LMUY`)** via atomic cached `.tir` files in `work/tir_cache/` — verified live E2E on `2w` Normal `CRG Balkans` (`3.0s`, `2/2 OK`, `13m 4s`, exit code `0`): `dry_mu100` `maxAbsGy = 19.2415 m/s^2` (`1.96 g`) vs `wet_mu055` `maxAbsGy = 11.1425 m/s^2` (`1.14 g`, `-42.1%`, matching `0.55x` tire grip scaling).
4. **Dynamic Per-Run Work-Stealing** (`Execution.expandRapidGroupsForWorkStealing` LPT rate-weighted 1-run tasks + bounded sliding-window `Parallel.executeGroups` dispatcher with crash-safe errored-future removal) — verified live E2E on `2w` Rapid heterogeneous `WOT Braking` (`[1.5s, 4.0s, 1.5s, 3.0s]`, `4/4 OK`, `8m 0s`, exit code `0`, LPT order `#02 4s -> #04 3s -> #01 1.5s -> #03 1.5s`, zero reload/sync overhead on stolen tasks).
5. **Serial Headless R2026b Exit Guard** (`cfg.headlessSerialExitGuard = true` in `sm_car_batch_sim.m`) — verified live E2E on `1w` Rapid `WOT Braking` (`2.0s`, `1/1 OK`, `3m 42s`, clean `exit code 0` via `TerminateProcess`).

**Recent additions (`02111c4`, `fc0949e`):**
- Added runtime-tunable `setupParams` (`springK_F/R`, `springPreload_F/R`, `arbK_F/R`, `aeroCL`, `aeroCD`, `airDensity`, `brakeMaxBar_F/R`, `windForceN` + `windDelay`/`windDuration`, `vGain`) across `Config.m`, `Workspace.m`, `Tweaks.m`, and `RapidAccel.m` (dynamic `targ_data_map` + `rtp_registry.xml` parser with lazy cache migration; verified live Rapid vs. Normal parity on `CRG Balkans` `FLC_DYC_V3`: `0.05%` `maxVx`, `0.096 mm` `meanZ`, `0.010 m` `endXY`).
- Added `cd(stageDir)` / `cd(rapidSlotDir)` guards in `RapidAccel.m` and `Execution.m` to prevent R2026b `CacheFolder` shadowing errors when stray `sm_car.slxc`/`slprj` exist in repo root.
- Added `+batch_sim/MonteCarlo.m` (`batch_sim.MonteCarlo.generateBalkans(opts)`): constrained Maximin LHS generator outputting `batch_config.json` + ML feature matrix `design.csv` with anti-atrocious-setup guardrails.

---

## 8. Next TODO (Phase 14 Roadmap)

1. **In-memory Rapid Accelerator progress hook (`coder.ceval`, zero `.slx` save):**
   - Programmatically inject a tiny in-memory MATLAB Function (`coder.ceval`) block during `RapidAccel.buildTargetInCurrentProcess` (never saving `sm_car.slx`) tapping `Clock` (`t`), `Reference.dist`, and `Reference.nLap`.
   - Every `0.5 s` of sim time, atomically write `progress.json` (`{"t":..., "dist":..., "nLap":...}`) into `rapidSlotDir`, and poll it from the 15 s worker timer in `Execution.startSimProgressMonitor` for exact Rapid `%`, track meters, lap #, and ETA.
2. **In-memory external stop flag (`stop_now.flag` / `stop_lap.flag`):**
   - Wire the same in-memory `coder.ceval` block's boolean output into `sm_car/Check`'s `Stop Simulation` OR-gate.
   - Dropping `stop_now.flag` (immediate stop at next `0.5 s` tick) or `stop_lap.flag` (stop as soon as `nLap` increments) in `rapidSlotDir` / batch dir cleanly triggers `ssSetStopRequested`, so `matlab_sim_host.exe` exits normally and flushes 100% of `logsout_sm_car` to `.mat` + `batch_manifest.csv`.
3. **Optional `LoggingToFile = 'on'` + `-v7` post-compression:**
   - Support Simulink HDF5 (`-v7.3`) `LoggingToFile` into a per-slot temp file to keep worker RAM flat on very long endurance runs (`< 1%` SSD overhead at `~20 MB/hr`).
   - After `sim()` exits cleanly, load the temp `-v7.3` file, filter via `Logging.filterDataset`, compress to `-v7` via `IO.saveDatasetMat` (~90–95% smaller), and delete the raw temp file. *(Note: HDF5 is not crash-safe on hard kill, so pair with item #2 for graceful early stops.)*
4. **Expose `finalLap` in `setupParams` (`rtP.Check_Final_lap`):**
   - Map `rtP.Check_Final_lap` (zero rebuild) so runs can select `finalLap = 0` (stop right after Lap 1) vs `finalLap = 1` (out-lap + flying lap).

### Big Future Improvement — Upstream / Model-Side Refactor (If `sm_car.slx` / `Libraries/` Edits Are Permitted)

Landing a small set of surgical PRs upstream in `ARTTU-Software/MATLAB-Vehicle-Model` (avoiding binary `.slx` fork drift) would shrink `+batch_sim/` by ~50–60%, unlock **all** setup + track parameters inside a single Rapid target, and speed up both batch and teammate UI workflows:

1. **Mark ~10–15 Scalar Setup Parameters as Simscape Run-time + Bind `Simulink.Parameter` / `TunableVars`:**
   - Switch `Body.m`, `Body.sCG`, `Aero.sPressureCentre`, damper scale, and `Upright.aCamber`/`aToe` (plus springs/ARBs/aero/brakes) from Compile-time to **Run-time** (keep all suspension hardpoint coordinates and visual geometry Compile-time so Simscape constant-folding stays intact).
   - **Impact:** `< 1%` runtime difference (`sm_car.slx` already has 535 Simscape `RTP_*` run-time params), unlocks **zero-rebuild Rapid Accelerator sweeps for every setup parameter**, replaces ~700+ lines of custom `build_rtp.mat` / XML patching with native `Simulink.SimulationInput` / `RapidAcceleratorParameterSets`, and makes **MATLAB UI Fast Restart** skip 2–3 min recompiles for teammates iterating on setups.
2. **Native Runtime `muScale` on `MFMbody`:**
   - Wire runtime `LMUX`/`LMUY` scaling directly into `Libraries/Vehicle/Tire/MFMbody/` so continuous track grip sweeps (`0.55–1.05`) share one Rapid target with zero `.tir` cloning or rebuilds.
3. **Pre-Baked `FLC_DYC_V3` Lookup Table (~2× Speedup):**
   - Replace per-step live `FIS_DYC_3` inference in `TV_FLC_V3.slx` with an equivalent dense `n-D Lookup Table` to bring `FLC_DYC_V3` Rapid speed (`~5.0 min/sim-s`) down closer to `Default` (`~2.4 min/sim-s`), cutting full-lap wall time roughly in half.
4. **Native `Batch Control` Block in `sm_car/Check` + `>=` Lap Check:**
   - Add a clean team-visible block inside `sm_car/Check` for live `progress.json` + `stop_now.flag`/`stop_lap.flag` and change `nLap > Final_lap` to `>=` (so `Final_lap = 1` = 1 lap) without in-memory graph surgery.
5. **Upstream Compatibility Cleanup:**
   - Unify `MFMbody` tire bus into `sm_car_outbus.sldd` (removes `Rate Transition` / `logsout_sm_car` shim), fix `TireA1`/`TireA2` in `Torque Vector 4 Motor`, and add a headless flag to `startup_sm_car.m` (removes mirrored bootstrap & stray `Double_Lane_Change_trajectory_default.mat` touches).
