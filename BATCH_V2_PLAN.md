# `sm_car` Batch Simulation Toolkit — v2 Rewrite Plan

> **Branch:** `batch-v2` (branched from clean `upstream/main` at `2436b43`)
> **Legacy Archive:** `legacy/batch-v1` (pushed to `origin/legacy/batch-v1` at `15628f9`)
> **Target Environment:** MATLAB **R2026b** (team-wide) + MSVC 2026 (`MSVC180`), primary workstation `DESKTOP-DRAGOS` (4c/4t i3-8100, 16 GB RAM, `D:\Formula` SSD)

---

## 1. Objectives & Design Principles

The v1 toolkit grew organically to **~10,250 LOC across 22 files** because `sm_car.slx` and `Libraries/` were treated as read-only. That forced ~1,655 lines of reverse-engineered RTP/XML patching, ~1,000 lines of worker cache/RAM semaphore gymnastics to survive ~6 GB/worker MATLAB processes, `.tir` cloning for `MFMbody` friction, and in-memory `OutBus` workarounds.

**v2 is a clean-slate rewrite (zero v1 backward compatibility)** that uses minimal, strictly behavior-preserving upstream edits (safe because the entire team is on R2026b) and lives inside a single `batch/` directory.

### Core Targets
1. **Maximum compiled-simulation throughput (`Default` controller):**
   - Bounded multi-process Rapid Accelerator (`raccel.tlc`) workers with RAM-aware concurrency (`Config.defaultWorkers()`, defaulting to `3` on 4c/16 GB machines) and `BelowNormal` priority (`rsim.tlc` was benchmarked and disqualified in Phase 0).
   - Attack per-run wall time (`SimCompilerOptimization = 'on'`, `SimscapeLogType = 'none'`, minimal output logging in `metrics` mode).
   - Eliminate cold rebuilds by exposing all vehicle setup, alignment, friction, and lap-limit parameters as native run-time parameters in a single compiled target.
2. **Ease of use:**
   - Single `batch/` folder (repo root stays identical to upstream), registered on the MATLAB Project path.
   - Minimal v2 config schema (13 top-level fields with strict key validation instead of ~35), ergonomic MATLAB API, slim `.bat`/`.sh` CLI launchers, trimmed `batch/ui.html`, and first-class `MonteCarlo` LHS + ML `metrics.csv` export.
3. **Aggressive bloat reduction:**
   - ~66% smaller runtime/CLI/UI/docs footprint than v1 (`~3,490 LOC` projected vs ~10,250 LOC + 2 `.docx` in v1, plus 735 LOC of automated patch & self-test tooling).
   - Drop v1 compatibility, `FLC_DYC_V3` custom plumbing (deferred to Future Enhancements), legacy Normal+FastRestart orchestration, `WorkerCache`, `ResourceGate` K-slot semaphores, custom non-native fallback maneuvers, and Word `.docx` maintenance.
4. **Zero behavior change for teammates:**
   - Every upstream edit defaults to the exact existing behavior when teammates open `SSVT_FSAE.prj` / `sm_car.slx` in MATLAB Desktop and run normal simulations.
   - Upstream model/library edits live in clean, isolated commits separate from `batch/` commits so they can be PR'd upstream cleanly.

---

## 2. Git & Workspace Strategy

| Branch | Base / State | Purpose |
|---|---|---|
| `legacy/batch-v1` | `15628f9` (`origin/legacy/batch-v1`) | Complete frozen archive of v1 toolkit & docs |
| `main` | `2436b43` (`origin/main` = `upstream/main`) | Clean upstream mirror |
| `batch-v2` | `2436b43` (current working branch) | Plan, isolated upstream commits, and v2 `batch/` implementation |

- **Clean `work/` layout (gitignored):**
  - `work/targets/` — persistent compiled targets keyed by structural state (maneuver, tire class, model hash, MATLAB/compiler)
  - `work/runs/` — batch export folders (`<timestamp>_<name>/`)
- **Commit discipline:**
  1. Upstream-safe commits first (one logical change per commit: `startup_sm_car.m`, runtime params, `MFMbody` `muScale`, `Batch Control` hook, `OutBus` cleanup, `SSVT_FSAE.prj` path).
  2. `batch/` rewrite commits second, keeping `git diff main..batch-v2` easy to audit.

---

## 3. Phase 0: Execution Engine Spike — **COMPLETED (Engine Locked: Rapid Accelerator `raccel.tlc`)**

Benchmarked on `DESKTOP-DRAGOS` (R2026b + MSVC 2026) on `WOT Braking` (`MFEval`, `Default`, `6 s`, `ode23t` unless noted):

| Candidate / Mode | Build Time | Runtime (6 s) | Rate (`s/sim-s`) | `maxVx` Parity | Verdict |
|---|---:|---:|---:|---:|---|
| `rsim.tlc` (`/O2` + `Jpattern`) | `15m 57s` | `19.3 s` for `0.1 s` (`~193 s/sim-s`) | `~193` | Drops `OutBus` (`rt_tout` only) | **Disqualified** — ~10× slower (missing `limitDerivativePerturbations()`), no `daessc`, drops `Dataset` bus logging, deprecated by MathWorks |
| Normal warm (`ode23t`) | ~116 s (in-session) | `97.30 s` | `16.22` | Baseline (`15.894170 m/s`) | Baseline reference |
| Rapid Accel `OFF` (`/Od /Oy-`) | `20m 17s` (`1,217 s`) | `98.97 s` cold / `97.42 s` warm | `16.24` | `-0.00014%` (`15.894147 m/s`) | **LOCKED ENGINE** (`raccel.tlc`) |
| Rapid Accel `ON` (`/O2 /Oy- /Og-`) | `20m 58s` (`1,258 s`) | `104.75 s` cold / `96.49 s` warm | `16.08` | `-0.00014%` (`15.894147 m/s`) | Only `1.01×` faster (`~1%`); 95%+ of `ode23t` time is inside precompiled Simscape C++ libs |
| *(Reference, deferred)* Normal `fixed step` (`2 ms BE + ode1`) | `100.8 s` cold | `34.9 s` warm | `5.81` (**2.8×**) | `+0.056%` (`15.903139 m/s`) | Deferred (sticking to `ode23t` default; strong future opt-in lever) |

### Locked Phase 0 Decisions
- **Engine:** **Lean Rapid Accelerator (`raccel.tlc`)** with `Simulink.BlockDiagram.buildRapidAcceleratorTarget`, `RapidAcceleratorUpToDateCheck = 'off'`, native `Simulink.BlockDiagram.modifyTunableParameters` / `RapidAcceleratorParameterSets`, and **`SimCompilerOptimization = 'on'`** set in memory during target builds (1 line: `set_param(mdl, 'SimCompilerOptimization', 'on')`; only `+41 s` / `+3.4%` one-time build cost, bit-identical physics, immediate break-even on long runs and heavier Simulink/MFEval C blocks, while keeping `sm_car.slx` saved as `'off'` for teammates).
- **RAM & Concurrency:** Already proven on `DESKTOP-DRAGOS` (3w Rapid Accel cuts active working set to `~0.18 GB` MATLAB + `~0.07 GB` `matlab_sim_host.exe` vs `8.45 GB` Normal+FR, keeping `5.4–7.8 GB` free RAM). Default `workers = 3` on 4-core machines (`N - 1`, leaving 1 core free for Windows + editor); spawn/configure worker execution with OS responsiveness in mind (`BelowNormal` priority where applicable).
- **Primary performance wins in v2:** Eliminating `~20 min` cold rebuilds across setup/alignment/friction sweeps via Phase 1 native Run-time parameters, removing v1 bloat (~80% LOC cut), and keeping worker setup lean (`TransferBaseWorkspaceVariables = 'off'`, optional `LoggingToFile = 'on'`, `metrics`-only mode).

---

## 4. Phase 1: Minimal, Behavior-Preserving Upstream Edits — **COMPLETED**

All 6 isolated upstream commits + idempotent re-patch helper are committed on `batch-v2` and verified with **zero behavior change** and **0% solver slowdown** for teammates running normal MATLAB Desktop simulations:

| Commit | Scope | Key Result / Verification |
|---|---|---|
| `790546d` (**1A**) | `Scripts_Data/startup_sm_car.m` | Headless guard (`batchStartupOptionUsed \|\| SM_CAR_HEADLESS=1`), skips `clc`/`clear` & GUI when headless, skips `ssc_build` when `Custom_lib.slx` exists (`~20.6 s` headless boot, `Custom_lib.slx` untouched). |
| `decab2a` (**1B**) | `batch/README.md`, `resources/project/` | Registered `batch/` on the `SSVT_FSAE.prj` MATLAB Project path via Project API. |
| `8302860` / `fe2ac09` (**1C**) | `sm_car.slx`, `Libraries/Vehicle/Utilities/Body_Utilities.slx`, `batch/apply_model_patches.m` | Exposed Body `mass`, `inertia`, `sCG`, and Aero `sPressureCentre` as Simscape Run-time (0% overhead; 1-by-1 bisect proved `mass` `-1.3%`, `sCG` `-0.7%`, `CoP` `~0%`, while making `Damper_Nonlinear` 101-pt TLU runtime added `+17.6%`, so `Damper_Nonlinear.slx` was kept Compile-time and treated as a structural key / Normal fallback). Commit `fe2ac09` refined 1C for R2026b Rapid Accelerator: kept `Body Mass and Inertia` (`Spherical Solid`) as zero-mass CG visual graphic and added sibling `Chassis Inertia` (`sm_lib/Body Elements/Inertia`, where `Mass.Tunable='on'` and `MomentsOfInertia.Tunable='on'`). Camber, toe, springs, preload, ARBs, aero `CL`/`CD`/`rho`, brakes, wind, `vGain`, and `Final_lap` were already Run-time. |
| `017a660` (**1D**) | `Libraries/Vehicle/Tire/MFMbody/MFMbody/Tire_MFMbody.slx` | Wired existing `RdBus.TyreScaling` (`[muX, muY] * [tire_lmux, tire_lmuy]`) into `Magic Formula Tire Force and Torque` `LMUX`/`LMUY` PS inputs + case-insensitive `TYRESIDE` normalization (`'RIGHT'`/`'LEFT'` -> `'Right'`/`'Left'` for v3 `.tir`). Verified `CRG Balkans` zero-recompile `mu=0.45` tuning (`init=3.92 s`, `0%` exec overhead). |
| `551e6ea` (**1E**) | `sm_car.slx` (`sm_car/Check`) | Added opt-in `Batch Control` subsystem (`batchCtrlEnable = 0` default, discrete `0.5 s` ZOH + C-codegen-safe `MATLAB Function` using `fopen`/`fprintf`/`fclose`). Verified zero file I/O when `0`, `progress.json` every `0.5 s` when `1`, and clean early stop via `stop_now.flag` / `../stop_now.flag` (and `stop_lap.flag` / `../stop_lap.flag`). |
| `bf107de` (**1F**) | `Libraries/Vehicle/Tire/MFMbody/MFMbody/Tire_MFMbody.slx` | Aligned `MFMbody` OutBus elements with `Tire_MFEval` / `sm_car_outbus.sldd` (`mLR->r_l`, `mER->r_eff`; disabled unused `FreeRadius`/`RadialDeflection`). Verified `CRG Balkans` runs cleanly with stock `out.yout` (`Rate Transition` uncommented, `SaveOutput=on`, `SignalLogging=off`). |
| `8df25a8` (**Helper**) | `batch/apply_model_patches.m`, `resources/project/` | Idempotent script re-applying (or verifying via `verifyOnly=true`, 10/10 PASS) all Phase 1 `.slx` edits after any future `upstream/main` `.slx` pull without 3-way binary merges. |

### Phase 1 Exit Verification Results (`DESKTOP-DRAGOS`, R2026b + MSVC 2026)
- **Normal mode (native `out.yout`, `batchCtrlEnable = 0`):**
  - `WOT Braking` (`6 s`, `MFEval`): `maxVx = 15.894170 m/s` vs `15.894170 m/s` (`diff = -4e-7`, 8-digit parity), `endXY = (48.3511, 0.0003)`, `N = 601`.
  - `Skidpad` (`3 s`, `MFEval`): `maxVx = 2.1206 m/s`, `N = 301`, zero `progress.json`.
  - `CRG Balkans` (`1 s`, `MFMbody`, `Rate Transition` ON): `maxVx = 4.8417 m/s`, `r_l = 0.2634 m`, `r_eff = 0.2606 m`, `N = 101`, zero `progress.json`.
- **Rapid Accelerator (`SimCompilerOptimization = 'on'`):**
  - Build: `21.1 min` (`1,268 s`, identical to Phase 0 `20m 58s`; `BatchControlFcn` compiled to C cleanly).
  - Baseline (`6 s`): `maxVx = 15.894134 m/s` vs `15.894147 m/s` (`diff = -1.25e-5`), `N = 601`, zero `progress.json`.
- **`apply_model_patches(struct('verifyOnly', true))`:** 10/10 `[PASS]`, `checkcode` 0 warnings.

---

## 5. Phase 2: Slim `batch/` Architecture — **COMPLETED**

Everything lives in a single `batch/` directory so the repository root remains identical to upstream.

```text
batch/
├── sm_car_batch.m              (61 LOC)    Public entry point: struct, JSON file, or run table
├── run_tests.m                 (228 LOC)   Fast zero-build self-test suite (checkcode + patches + unit tests)
├── apply_model_patches.m       (507 LOC)   Idempotent .slx patch re-applier & verifier (10/10 checks)
├── run_headless.bat            (~110 LOC)  Slim Windows CLI launcher (strict ASCII + CRLF) [Phase 3]
├── run_headless.sh             (~110 LOC)  Slim Linux/macOS CLI launcher (strict Unix LF) [Phase 3]
├── ui.html                     (~480 LOC)  Zero-dependency browser config builder (v2 schema) [Phase 3]
├── README.md                   (~150 lines) Concise user + developer docs (replaces .docx) [Phase 3]
└── +batch_sim/
    ├── Config.m                (395 LOC)   v2 schema, strict key validation, defaults, sweeps/table, JSON I/O, project bootstrap
    ├── Params.m                (494 LOC)   Single source of truth for 27 params, bounds, dynamic bp_* binding
    ├── Engine.m                (465 LOC)   Target cache/build, native RTP patch, serial/Normal execution, resume
    ├── WorkerPool.m            (354 LOC)   Multi-process worker pool, atomic file queue, stall/timeout watchdog, exit guard
    ├── Outputs.m               (461 LOC)   SDI .mat export, 19 KPIs (incl. FSAE), wildcard signal filter, opt-in ZIP
    ├── Monitor.m               (213 LOC)   Live progress.json polling, stop_now/stop_lap, batch.log, manifest.csv, errors/
    └── MonteCarlo.m            (~200 LOC)  Constrained Maximin LHS across all 3 param groups -> v2 JSON + design.csv [Phase 3]
```

### Codebase Reduction Summary (v1 vs. v2)

| Area | v1 (`legacy/batch-v1`) | v2 (`batch-v2`) | How Bloat Is Eliminated |
|---|---:|---:|---|
| Core MATLAB (`+batch_sim/` + entry) | ~8,010 LOC (18 files) | 2,443 LOC (7 files) + ~200 LOC `MonteCarlo.m` | Native RTP + lean Rapid Accel + upstream runtime params + `Default` controller focus; dropped `WorkerCache`, `ResourceGate`, FR grouping, fallback maneuvers, custom XML/map parser (while adding pause/resume, stall/wall watchdog, and 5 FSAE KPIs) |
| Headless Launchers (`.bat` + `.sh`) | 616 LOC | ~220 LOC [Phase 3] | Thin wrappers forwarding clean v2 CLI flags |
| Browser Config UI | 1,601 LOC | ~480 LOC [Phase 3] | Synced to 13 v2 config fields + dynamic 27-param table |
| Documentation | 31 pp Word `.docx` (binary XML) | ~150 lines `batch/README.md` [Phase 3] | Plain Markdown, trivial to keep current |
| **Runtime / CLI / UI / Docs Subtotal** | **~10,250 LOC + 2 `.docx`** | **~3,490 LOC** | **~66% reduction** *(plus 735 LOC new `apply_model_patches.m` + `run_tests.m` tooling not present in v1)* |

### Explicitly Dropped from v1
- All v1 backward compatibility (JSON schema, `work/rapid_targets/` layout, legacy CLI flags).
- `FLC_DYC_V3` / `FLC_DYC_V3_LUT` and custom controller gain plumbing (moved to Section 9 Future Enhancements; v2 focuses on the stock `Default` controller).
- Custom non-native fallback maneuvers (`ISO3888`, `Low Speed Steer`, `Mallory Park` fallbacks) — only native `sm_car_config_maneuver` events are supported.
- Legacy Normal+FastRestart multi-worker grouping, `WorkerCache` slot leases, and `ResourceGate` K-slot RAM semaphores (replaced by bounded headless Rapid Accelerator workers with RAM-aware `defaultWorkers()` + a slim Normal fallback for custom hooks).
- Word `.docx` maintenance (`Batch_Simulation_User_Guide.docx`, `Batch_Simulation_Technical_Reference.docx`).

---

## 6. v2 Config Schema, Outputs & MATLAB API (Implemented in Phase 2; Consumed by Phase 3)

### Minimal v2 JSON Schema (13 Top-Level Fields, Strict Key Validation)
```json
{
  "outputDir": "work/runs/balkans_mc_01",
  "workers": 3,
  "mode": "compiled",
  "rebuild": false,
  "resume": false,
  "outputMode": "metrics",
  "signals": [],
  "zipOutput": false,
  "continueOnError": true,
  "stallTimeoutS": 300,
  "runTimeoutS": 0,
  "defaults": {
    "maneuver": "CRG Balkans",
    "stopTime": 120,
    "params": {
      "finalLap": 0
    }
  },
  "runs": [
    {
      "tag": "dry_baseline",
      "params": { "muScale": 1.0, "mass": 320 }
    },
    {
      "tag": "wet_stiff_rear",
      "params": {
        "muScale": 0.70,
        "mass": 335,
        "arbK_R": 450,
        "damperScale_R": 1.15,
        "camber_F": -2.5
      }
    }
  ]
}
```

### Output Modes (`outputMode`)
1. **`"full"`** — Saves SDI-compatible `Simulink.SimulationData.Dataset` (`data` variable, `-v7` auto-upgrading to `-v7.3` > 2 GB, compatible with `sm_car_plot_data(data)`), optionally filtered by `signals` wildcards, **plus** appends summary metrics to `metrics.csv`.
2. **`"metrics"`** (lightweight ML / Monte Carlo mode) — Extracts **19 scalar KPIs** in memory immediately after each run (`lapTime`, `endTime`, `distance`, `nLap`, `maxVx`, `maxAx`, `minAx`, `maxAbsGy`, `rmsRoll`, `rmsPitch`, `maxSlipAngle`, `energyWh`, `maxLatDev`, `rmsLatDev`, `meanUndersteerGrad`, `minWheelFz`, `maxTireUsage`, `completed`, `stopReason`), appends a row to `metrics.csv` joined with run `params`, and discards raw time-series (keeping a 500-run Monte Carlo sweep to `< 5 MB` on disk).

### Ergonomic MATLAB API
```matlab
% 1. Run from JSON
res = sm_car_batch('my_sweep.json');

% 2. Quick inline parameter sweep
cfg = batch_sim.Config.new('CRG Balkans', 'workers', 3);
cfg = batch_sim.Config.addSweep(cfg, 'muScale', [0.70 0.85 1.00], 'arbK_R', [300 450]);
res = sm_car_batch(cfg);

% 3. Monte Carlo LHS sweep -> v2 JSON + design.csv -> run -> metrics.csv [Phase 3]
mc = batch_sim.MonteCarlo.generate('CRG Balkans', 'nSamples', 200, 'outputMode', 'metrics');
res = sm_car_batch(mc.configPath);
```

### Live Progress & Graceful Early Stop
- Every active compiled run updates `<runDir>/progress.json` every `0.5 s` of sim time; `Monitor.m` displays a clean single-line status per worker (`[W1] #04 wet_stiff_rear | t=28.5/120s | 412m | Lap 1 | ETA 04:12`) and logs milestones to `batch.log` + incremental `manifest.csv`.
- Dropping `stop_now.flag` or `stop_lap.flag` in the batch output directory (or via `batch/run_headless.bat --stop-lap <dir>`) cleanly triggers graceful early termination on active runs and flushes all logged data + metrics.

---

## 7. Implementation Roadmap & Verification Matrix

| Phase | Status | Deliverable | Verification Gate |
|---|---|---|---|
| **Phase 0** | **Done** | `rsim.tlc` vs `raccel.tlc` spike benchmark | `WOT Braking` compiled, `< 0.1%` physics parity, RAM & wall time measured; locked `raccel.tlc` |
| **Phase 1** | **Done** | Isolated upstream commits (`startup_sm_car.m`, `sm_car.slx` runtime params & `Batch Control`, `Tire_MFMbody.slx` `muScale`, `OutBus`, `SSVT_FSAE.prj`, `apply_model_patches.m`) | Normal MATLAB Desktop runs (`WOT Braking`, `Skidpad`, `CRG Balkans`) match unmodified `main` (`2436b43`); every new runtime param changes physics accurately with zero rebuild |
| **Phase 2** | **Done** | Core `batch/` package (`Config`, `Params`, `Engine`, `WorkerPool`, `Outputs`, `Monitor`, `sm_car_batch.m`, `run_tests.m`) | `checkcode` 0 warnings across 9 files; unit tests green; live 3-worker `WOT Braking` + `CRG Balkans` E2E sweeps; `stop_lap.flag`, `stop_now.flag`, pause/resume, and Normal fallback verified |
| **Phase 3** | **Next** | `MonteCarlo.m`, `run_headless.bat`/`.sh`, `ui.html`, `batch/README.md`, `targetKeyHash` expansion | End-to-end headless CLI run from UI-exported v2 JSON; 8-run `MonteCarlo` LHS sweep in `metrics` mode produces joined `design.csv` + `metrics.csv`; ASCII+CRLF / Unix LF line-ending checks pass |
| **Phase 4** | **Pending** | Final benchmark & docs | Document v1 vs. v2 wall-time, RAM, concurrency, and LOC numbers in `batch/README.md` |

---

## 8. Key Risks & Mitigations (Resolved Status)

| Risk | Resolution / Current Mitigation |
|---|---|
| **`rsim.tlc` incompatible with OpenCRG / Simscape variable-step** | **Resolved (Phase 0):** `rsim.tlc` disqualified (~10× slower, drops `OutBus`); locked `raccel.tlc` + native `modifyTunableParameters`. |
| **Alignment/geometry params fail Simscape Run-time conversion or hurt step speed** | **Resolved (Phases 1–2):** Bisected 1-by-1; `Damper_Nonlinear.slx` kept compile-time (structural target key), `Chassis Inertia` (`sm_lib/Body Elements/Inertia`) used for runtime `bp_mass`/`bp_inertia`, and `bp_alignL1/R1/L2/R2` bound directly to `Transform Toe Camber`. |
| **Windows 260-char `MAX_PATH` during C codegen** | **Mitigated:** Targets build under short `work/targets/<12hex>/` paths (`~85` chars on `D:\Formula`). |
| **R2026b headless `-batch` shutdown deadlock** | **Mitigated:** `WorkerPool.haltIfHeadless(exitCode)` flushes streams and calls `kernel32.dll!TerminateProcess(IntPtr(-1), exitCode)` (with JVM `Runtime.halt` fallback on non-Windows) for both top-level runs and worker processes. |
| **Stray MATLAB binary touches (`Custom_lib.slx`, `Double_Lane_Change_trajectory_default.mat`)** | **Mitigated:** `startup_sm_car.m` skips `ssc_build` if `Custom_lib.slx` exists; never run `git add -A` and `git checkout --` `Double_Lane_Change_trajectory_default.mat` before committing. |

---

## 9. Future Enhancements (Deferred / Out of Scope for v2)

- **Custom Torque Vectoring / `FLC_DYC_V3` Support & Fast LUT Variant (`FLC_DYC_V3_LUT`):**
  - If the team later adopts `FLC_DYC_V3` for batch sweeps, add a separate pre-baked `n-D Lookup Table` variant (`FLC_DYC_V3_LUT`, ~2× speedup with `< 0.1–0.2%` parity while leaving stock `FLC_DYC_V3` untouched) and expose `Kp_Yaw`, `Kp_beta`, PID gains, `UndersteerGradient`, and `Control.TrqVec.*` as runtime-tunable parameters.
  - Fix the `Vehicle.Chassis.TireA1`/`TireA2` alias in `Torque Vector 4 Motor` if that variant is ever needed.
- **Fixed-Step Local Solver Opt-In:**
  - Phase 0B showed stock `2 ms` Backward Euler + `ode1` ran `2.8×` faster on an earlier vehicle config, but Phase 2 live testing on `Achilles_DWishbone` showed explicit `ode1` and `ode3` at `2 ms` both hit Simscape Multibody kinematic constraint violations on the stiff pushrod suspension (and upstream `sm_car_config_solver` calls `switchTarget`, re-enabling Mechanics Explorer). Keep `ode23t` (`variable step`) as default; any future opt-in study should evaluate implicit `ode14x` or smaller step sizes (`<= 0.5–1 ms`) with `SimMechanicsOpenEditorOnUpdate = 'off'` on both `WOT Braking` and `CRG Balkans`.
- **Optional Live Terminal Dashboard (TUI):**
  - Currently `Monitor.m` streams plain timestamped console lines mirrored to `batch.log`. Since active workers already flush `.run_NNN/progress.json` every `0.5 s` alongside `manifest.csv` and `metrics.csv`, an optional ANSI-refreshed TUI status dashboard (worker progress bars, ETA, RAM/CPU, interactive `stop_lap` / `stop_now` controls) can be layered on later without touching the simulation engine if deemed worth the extra LOC.

---

## 10. Historical Phase 2 Implementation Reference (`bp_*` Binding & Runtime Rules)

*(Original Phase 2 handoff — updated below to match the actual implemented Phase 2 behavior so there are no contradictions with Section 11.)*

### Implemented Technical Rules (`Engine.m`, `WorkerPool.m` & `Params.m`)
1. **In-Memory `bp_*` Variable Binding (Eliminates ALL v1 RTP/XML Parsing!):**
   - Simulink Rapid Accelerator with `RapidAcceleratorUpToDateCheck = 'off'` rejects struct tuning of `Vehicle` (mixed char/numeric fields), forbids `setBlockParameter`, and hangs on raw `rtp.parameters` index hacks.
   - **Implemented v2 solution (never saved to `sm_car.slx`):** Right before `Simulink.BlockDiagram.buildRapidAcceleratorTarget('sm_car')`, `Params.bindToModel('sm_car')` seeds 30 plain scalar/vector `double` base-workspace variables `bp_*` from the configured baseline and dynamically discovers & rebinds active-variant block masks **in memory only**:

| v2 Param Name | Workspace Var (`double`) | In-Memory Target Block & Mask Param(s) (Dynamic Active Variant) | Baseline Source |
|---|---|---|---|
| `mass` | `bp_mass` (1×1) | `sm_car/Vehicle/Vehicle/Chassis/Body` → `chassis_mass` (drives `Chassis Inertia`) | `Vehicle.Chassis.Body.m.Value` |
| `inertia` | `bp_inertia` (1×3) | `sm_car/Vehicle/Vehicle/Chassis/Body` → `chassis_inertia` | `Vehicle.Chassis.Body.J.Value` |
| `cgPos` | `bp_cgPos` (1×3) | `sm_car/Vehicle/Vehicle/Chassis/Body` → `hp_chassis_cg`; active `Body Sensor` → `offset_body_sensor` | `Vehicle.Chassis.Body.sCG.Value` |
| `copPos` | `bp_copPos` (1×3) | `sm_car/Vehicle/Vehicle/Chassis/Aero` → `sCentreOfPressure` | `Vehicle.Chassis.Aero.sPressureCentre.Value` |
| `aeroCL` | `bp_aeroCL` (1×1) | `sm_car/Vehicle/Vehicle/Chassis/Aero` → `CL` | `Vehicle.Chassis.Aero.CL.Value` |
| `aeroCD` | `bp_aeroCD` (1×1) | `sm_car/Vehicle/Vehicle/Chassis/Aero` → `CD` | `Vehicle.Chassis.Aero.CD.Value` |
| `airDensity` | `bp_airDensity` (1×1) | `sm_car/Vehicle/Vehicle/Chassis/Aero` → `rho` | `Vehicle.Chassis.Aero.rho_air.Value` |
| `springK_F` | `bp_springK_F` (1×1) | Active `Spring L1` & `R1` → `spr_k` | `Vehicle.Chassis.Spring.Axle1.K.Value` |
| `springK_R` | `bp_springK_R` (1×1) | Active `Spring L2` & `R2` → `spr_k` | `Vehicle.Chassis.Spring.Axle2.K.Value` |
| `springPreload_F` | `bp_springPreload_F` (1×1) | Active `Spring L1` & `R1` → `spr_def0` | `Vehicle.Chassis.Spring.Axle1.xPreload.Value` |
| `springPreload_R` | `bp_springPreload_R` (1×1) | Active `Spring L2` & `R2` → `spr_def0` | `Vehicle.Chassis.Spring.Axle2.xPreload.Value` |
| `arbK_F` | `bp_arbK_F` (1×1) | Active `SuspA1/.../Anti Roll Bar` → `k` | `Vehicle.Chassis.SuspA1.AntiRollBar.k.Value` |
| `arbK_R` | `bp_arbK_R` (1×1) | Active `SuspA2/.../Anti Roll Bar` → `k` | `Vehicle.Chassis.SuspA2.AntiRollBar.k.Value` |
| `camber_F`, `toe_F` | `bp_alignL1`, `bp_alignR1` (1×3 each) | Active `SuspA1` L/R `Transform Toe Camber` → `RotationSequenceAngles` (`[toe,-camber,0]` / `[-toe,camber,0]`) | `Vehicle.Chassis.SuspA1.Linkage.Upright.aCamber/aToe.Value` |
| `camber_R`, `toe_R` | `bp_alignL2`, `bp_alignR2` (1×3 each) | Active `SuspA2` L/R `Transform Toe Camber` → `RotationSequenceAngles` (`[toe,-camber,0]` / `[-toe,camber,0]`) | `Vehicle.Chassis.SuspA2.Linkage.Upright.aCamber/aToe.Value` |
| `brakeMaxBar_F` | `bp_brakeMaxBar_F` (1×1) | Active `Brakes` variant → `brk_max_p_a1` | `Vehicle.Brakes.Axle1.Caliper.pMax.Value` |
| `brakeMaxBar_R` | `bp_brakeMaxBar_R` (1×1) | Active `Brakes` variant → `brk_max_p_a2` | `Vehicle.Brakes.Axle2.Caliper.pMax.Value` |
| `muScale` (`[FL FR RL RR]`) | `bp_muFL/FR/RL/RR` (1×1 each) | `sm_car/Road/Mu Scaling by Position` → `muFL_in/out`, `muFR_in/out`, `muRL_in/out`, `muRR_in/out` (scales BOTH `MFEval` & `MFMbody`!) | `1` each |
| `windForceN` | `bp_windForceN` (1×3) | `sm_car/Road/Input fWindCar` → `fWind` | `[0 0 0]` |
| `windDelay` | `bp_windDelay` (1×1) | `sm_car/Road/Input fWindCar` → `dWind` | `30000` |
| `windDuration` | `bp_windDuration` (1×1) | `sm_car/Road/Input fWindCar` → `tWind` | `2` |
| `vGain` | `bp_vGain` (1×1) | `sm_car/Driver/Closed Loop/Maneuver/Target Speed Gain` → `Value` (when closed-loop) | `Maneuver.vGain.Value` |
| `finalLap` | `bp_finalLap` (1×1) | `sm_car/Check` → `Final_lap` (plus `bp_timeLapFinal` → `Time_Lap_Final`) | maneuver default |
| *(internal)* | `bp_batchCtrlEnable` (1×1) | `sm_car/Check` → `batchCtrlEnable` | `0` at build, `1` during batch runs |

   - **Note on `damperScale_F/R`:** Kept compile-time (`Damper_Nonlinear.slx` 101-pt TLU) to preserve 0% solver overhead; included in `Engine.targetKeyHash`.
   - After `buildRapidAcceleratorTarget('sm_car')`, every `bp_*` variable appears natively by name in `rtp` and tunes cleanly via `Simulink.BlockDiagram.modifyTunableParameters(rtp, ...)` with `RapidAcceleratorUpToDateCheck = 'off'`.

2. **Rapid Accelerator Staging & Working Directory Rules:**
   - Set `Simulink.fileGenControl('set', 'CacheFolder', targetDir, 'CodeGenFolder', targetDir, 'createDir', true)` **and `cd(targetDir)`** before calling `Simulink.BlockDiagram.buildRapidAcceleratorTarget('sm_car')`.
   - Set `SimCompilerOptimization = 'on'`, `SimscapeLogType = 'none'`, `SignalLogging = 'off'`, and `SimMechanicsOpenEditorOnUpdate = 'off'` in memory before building (never save `sm_car.slx`).
   - During worker execution, keep `CacheFolder`/`CodeGenFolder` pointed at `targetDir`, `cd(runWorkDir)` so `BatchControlFcn` writes `<runWorkDir>/progress.json` and checks `stop_now.flag` / `../stop_now.flag` / `stop_lap.flag` / `../stop_lap.flag`, and run `sim('sm_car', 'SimulationMode', 'rapid', 'RapidAcceleratorUpToDateCheck', 'off', 'RapidAcceleratorParameterSets', rtpRun, 'SimscapeLogType', 'none', 'StopTime', ...)`.
   - Use targeted `Engine.quietSimWarnings()` (never blanket `warning('off', 'all')`) and fail hard if Rapid Accelerator emits `"Unable to tune"`.

3. **Unified `OutBus` Everywhere:**
   - Because Commit **1F** aligned `Tire_MFMbody.slx` with `sm_car_outbus.sldd`, **both `MFEval` and `MFMbody` output native `out.yout{1}.Values.VehBus` / `.DrvBus` / `.CtrlBus` / `.RdBus` / `.PostBus`**. Zero `Rate Transition` commenting or `logsout_sm_car` fallback needed.

4. **Practical Gotchas (Carry Forward):**
   - **R2026b headless `-batch` shutdown deadlock:** Handled centrally by `WorkerPool.haltIfHeadless(exitCode)` (`kernel32.dll!TerminateProcess(IntPtr(-1), exitCode)` via `System.Reflection.Emit.AssemblyBuilderAccess.Run`).
   - **PowerShell 5.1 shell:** Never use `&&` / `||`; use `;` and `$LASTEXITCODE`.
   - **Git cleanliness:** Never `git add -A` (upstream `2436b43` tracks stale `work/slprj/*` and `Libraries/Vehicle/Tire/MFMbody/MFMbody/Tire_MFMbody.slx.r2025a`); `sm_car_import_maneuver_data` may touch `Double_Lane_Change_trajectory_default.mat` (`git checkout --` before committing).
   - **Multi-core spawning:** `WorkerPool` spawns independent `BelowNormal` headless `matlab -batch` processes sharing the read-only compiled `work/targets/<hash>/` directory (default RAM-bounded `Config.defaultWorkers()`, `3` on 4c/16 GB) while writing to isolated `.run_NNN` working directories under `outputDir`.

---

## 11. Phase 2 Completion Summary & Phase 3 Handoff Notes

### Phase 2 Deliverables (All Completed, Registered in `SSVT_FSAE.prj`, 0 `checkcode` Warnings)
- **`batch/+batch_sim/Config.m`** — Minimal v2 JSON schema, `Config.new`, `Config.addRun`, `Config.addSweep` (Cartesian product), `Config.fromTable`, `Config.load`/`save`, `Config.ensureProjectLoaded`, validation & relative `outputDir` resolution.
- **`batch/+batch_sim/Params.m`** — Single source of truth for all 27 parameters (25 runtime-tunable via 30 `bp_*` base variables + 2 compile-time `damperScale_F/R` structural keys), unified `vehFieldMap()`, dynamic active-variant `bp_*` binding, RTP patching, and Normal-mode overrides.
- **`batch/+batch_sim/Outputs.m`** — Unified `out.yout` extraction (`MFEval` & `MFMbody`), 19 scalar KPIs (`metrics.csv` joined with run params), recursive wildcard signal pruning preserving `OutBus` (`sm_car_plot_data` compatible), `-v7`/`-v7.3` SDI `.mat` export, optional ZIP.
- **`batch/+batch_sim/Monitor.m`** — Live `progress.json` polling (`[W1] #01 ... | t=... | ETA ...`), `batch.log`, atomic incremental `manifest.csv` & `metrics.csv`, `errors/`, `stop_now.flag` / `stop_lap.flag` helpers.
- **`batch/+batch_sim/Engine.m`** — SHA-256 structural target cache (`work/targets/<12hex>/`, hashing maneuver, damper scales, `.slx` & `sm_car_ARTTU_*.xlsx` bytes, MATLAB release, C compiler), `SimCompilerOptimization='on'` + `SimscapeLogType='none'` in-memory Rapid build, single-worker compiled runner, slim Normal fallback (`mode='normal'` / `preSimHook`), and pause/resume record restoration.
- **`batch/+batch_sim/WorkerPool.m`** — Multi-process `BelowNormal` headless worker pool, atomic file queue, fast `bootstrapWorker`, per-run stall/wall-time watchdog (`TIMEOUT` + single-worker kill & respawn), graceful worker-exit drain, and R2026b `TerminateProcess` headless exit guard.
- **`batch/sm_car_batch.m`** — Thin (61 LOC) public entry point accepting struct, JSON path, or MATLAB `table` + top-level Name-Value overrides.

### Key R2026b Discoveries Resolved in Phase 2
1. **`sm_lib/Body Elements/Inertia` for runtime `bp_mass`:** R2026b's built-in `Spherical Solid` leaves `Mass.Tunable = 'off'` even when `Mass_conf = 'runtime'`, causing `rapid_accel_target_utils` to ignore tuned `bp_mass`. Updated Patch 1C in `sm_car.slx` and `batch/apply_model_patches.m` (10/10 PASS) to keep `Body Mass and Inertia` as a zero-mass CG visual graphic and add sibling `Chassis Inertia` (`sm_lib/Body Elements/Inertia`, the only body element where `Mass.Tunable = 'on'` and `MomentsOfInertia.Tunable = 'on'`).
2. **Direct `bp_alignL1/R1/L2/R2` binding for camber & toe:** Bound `[toe, -camber, 0]` / `[-toe, camber, 0]` directly onto the 4 `Transform Toe Camber` blocks' `RotationSequenceAngles` in memory during build so `camber_F/R` and `toe_F/R` compile natively into `rtp` without modifying `DWPUSH.slx`.
3. **`SimscapeLogType = 'none'` at build & run time:** Prevents `matlab_sim_host` crashes when running compiled Rapid targets from isolated `.run_NNN` working directories and removes unnecessary Simscape logging overhead.
4. **R2026b compiled target filename:** Rapid Accelerator builds `slprj/raccel/sm_car/sm_car.dll` on Windows (not `.exe`); `Engine.isValidTarget` checks `.dll`/`.exe`/`.so`/`.dylib`.

### Phase 2 Exit Verification Results (`DESKTOP-DRAGOS`, R2026b + MSVC 2026)
- **`checkcode`:** 0 warnings across all 9 `.m` files in `batch/`.
- **`apply_model_patches(struct('verifyOnly', true))`:** 10/10 `[PASS]`.
- **Unit tests:** `Config`, `Params`, `Outputs`, `Monitor`, `Engine.targetKeyHash` all PASS.
- **Normal fallback E2E (`WOT Braking`, 3 s, 2 runs):** 2/2 OK (`base maxVx = 7.0248 m/s` vs `heavy 320 kg maxVx = 6.0806 m/s`), `preSimHook`, wildcard signal filter, `sm_car_plot_data`, `metrics.csv`, and ZIP verified.
- **Rapid Accelerator E2E (`WOT Braking`, 6 s, 3 workers, `metrics` mode):** Target `9bf60de8f869` built in `1316.9 s` (**29 tunable `bp_*` vars**); 3/3 OK (`base = 15.8937 m/s` matching Phase 1 `15.8941 m/s`, `heavy_320 = 13.7571 m/s`, `wet_mu02 = 11.0660 m/s`), live `progress.json` polling logged, zero `.mat` files, `metrics.csv` verified. Cache-hit `stop_now.flag` cleanly stopped at `t = 2.00 s / 20.0 s` (`stopReason = 'stop_now'`, `1.29 MB` SDI `.mat` flushed).
- **Rapid Accelerator E2E (`CRG Balkans` `MFMbody` + OpenCRG + Closed-Loop, 4 s, 3 workers):** Target `4ab7ef8d3db9` built in `1397.9 s` (**all 30 tunable `bp_*` vars** including `bp_vGain`); 3/3 OK (`dry_base = 14.6814 m/s`, `wet_mu045 = 14.7318 m/s` zero-rebuild `MFMbody` friction, `camber_heavy = 12.4572 m/s` with `mass=310, camber_F=-3, vGain=0.75`). Cache-hit `stop_lap.flag` mid-lap check completed cleanly and saved `MFMbody` `OutBus` passed `sm_car_plot_data` with `r_l` and `r_eff`.

### Phase 2 Polish & Reliability Enhancements (`cac4f3d` + follow-up)
- **`Outputs.m`:** Guarded `lapTime` against `< 5 s` start-line crossings on closed circuits; added 5 FSAE setup/stability KPIs (`maxLatDev`, `rmsLatDev`, `meanUndersteerGrad`, `minWheelFz`, `maxTireUsage`) to `computeMetrics` and `metrics.csv`.
- **`Monitor.m`:** Anchored live ETA to simulation-stepping wall time (eliminating `matlab_sim_host` startup skew) and rendered open-loop `10000` distance/lap sentinels as `--` / `0`.
- **`Config.m`:** Added `resume`, `stallTimeoutS` (default `300 s`), `runTimeoutS` (default `0` = off), RAM-bounded `defaultWorkers()` (`min(numCores-1, floor((ramGB-4)/2.5))`), and strict top-level/override/run field validation (`batch_sim:UnknownOption` / `batch_sim:UnknownRunField`).
- **`Params.m`:** Replaced blanket warning suppression with targeted link-override suppression and upgraded `maskBindings` to dynamic active-variant discovery (`activeChild` / `findChildByName` for springs, ARBs, linkages, `Transform Toe Camber`, brakes, and `Body Sensor`).
- **`Engine.m`, `WorkerPool.m` & `sm_car_batch.m`:** Split process orchestration, atomic file queue, stall/wall-time watchdog (`TIMEOUT` + single-worker kill & respawn), and R2026b `TerminateProcess` exit guard out of `Engine.m` (928 → 465 LOC) into dedicated `WorkerPool.m` (354 LOC); centralized project loading in `Config.ensureProjectLoaded()`, `vehFieldMap()` in `Params.m`, and `kpiFields` derivation in `Outputs.m`; targeted `quietSimWarnings` + hard error if Rapid Accelerator emits `"Unable to tune"`, fast `bootstrapWorker`, 2 s worker launch stagger, pause/resume (`loadResumedRecords`), Normal-mode model reuse + `SimMechanicsOpenEditorOnUpdate='off'` + live timer, clean `slprj/` + `.slxc` wipe on `rebuild=true`, and graceful worker-exit drain before `.queue/` removal.
- **`batch/run_tests.m`:** Checked-in fast (~25 s, zero-build) self-test suite registered in `SSVT_FSAE.prj` (`checkcode` 0 warnings across all 9 files, `apply_model_patches(verifyOnly=true)` 10/10, and unit tests for `Config`, `Params`, `Outputs`, `Monitor`, `Engine`).

### Phase 3 Handoff Notes (New Thread)

#### Current Branch State (`batch-v2`)
- **Phase 0, Phase 1, and Phase 2 (including reliability, FSAE KPIs, `WorkerPool` split, and strict config validation) are 100% COMPLETED, verified E2E, and pushed** on `batch-v2` (through `f697e0d`).
- **Warm Compiled Targets on `DESKTOP-DRAGOS`:** Both `WOT Braking` (`work/targets/9bf60de8f869/`) and `CRG Balkans` (`work/targets/4ab7ef8d3db9/`) are already compiled and cached under `work/targets/` for instant Phase 3 E2E testing.

#### Deferred Fixes — Address in Phase 3 / Phase 4
1. **Expand `Engine.targetKeyHash` fingerprint (`batch/+batch_sim/Engine.m`):**
   - Currently hashes `sm_car.slx`, `Body_Utilities.slx`, `Tire_MFMbody.slx`, and `sm_car_ARTTU_*.xlsx`.
   - Extend to also fingerprint `DWPUSH.slx`, `Damper_Nonlinear.slx`, active `.tir` files, and maneuver/driver scripts under `Scripts_Data/Data_Maneuver/` and `Scripts_Data/Configure_Event/` so edits to tire files, linkage libraries, or trajectories auto-invalidate cached targets without requiring `'rebuild', true`.
   - *Execution tip:* Run quick Phase 3 CLI/MonteCarlo smoke tests against the warm `9bf60de8f869` / `4ab7ef8d3db9` targets first, then expand `targetKeyHash` before the final Phase 3/4 E2E benchmark run (since changing the hash triggers a one-time ~22 min rebuild per maneuver).
2. **Opt-in Fixed-Step Solver Study (Optional Speed Lever, Phase 3/4):**
   - Live testing on `Achilles_DWishbone` showed explicit `ode1` and `ode3` at `2 ms` both hit Simscape Multibody kinematic constraint violations (`Spherical Bellcrank Shock` / `Spherical UA Upright`) on the stiff pushrod suspension (and upstream `sm_car_config_solver` calls `switchTarget` which re-enables Mechanics Explorer).
   - Keep `ode23t` (`variable step`) as the default; if fixed-step screening is revisited in Phase 3/4, evaluate implicit `ode14x` or smaller fixed steps (`<= 0.5–1 ms`) on both `WOT Braking` and `CRG Balkans` (`MFMbody`) before exposing `"solver": "fixed"`.
3. **High-ROI Worker Speedup — Call Solver Patches in Parallel Workers (`batch/+batch_sim/WorkerPool.m`):**
   - `bootstrapWorker` restores `workerPath`/`workerVars` directly, so `Config.ensureProjectLoaded()` skips `startup_sm_car.m` and **`limitDerivativePerturbations()` / `daesscSetMultibody()` never execute on worker processes** (v1 explicitly mirrored both in every worker).
   - Add `try limitDerivativePerturbations(); catch, end` and `try daesscSetMultibody(); catch, end` inside `WorkerPool.bootstrapWorker`.
4. **High-ROI RAM & Swap Fix on 16 GB Machines (`batch/+batch_sim/WorkerPool.m`, `batch/+batch_sim/Config.m`):**
   - Live 3-worker `CRG Balkans` (`_p3_mc8`) peaked at `9.12 GB` MATLAB + `1.36 GB` `matlab_sim_host` (`0.57 GB` free RAM) because 4 MATLABs (1 coordinator + 3 workers) loaded `sm_car.slx` concurrently (`2 s` stagger).
   - Serialize `loadSmCarQuiet()` across workers with a `.queue/load_gate.lock` (matching v1's serialized load peak) so only one worker hits the ~3 GB model-load spike at a time.
   - Free ~2.0–2.5 GB coordinator RAM before spawning workers (close `sm_car` and clear heavy `IDatabase`/`MDatabase`/`DDatabase`/`Scene` after writing `batch_jobs.mat`, or have the coordinator run as Worker 1 and spawn `nWorkers - 1` children).
   - Tighten `Config.defaultWorkers()` to account for coordinator + OS headroom on 16 GB machines.
5. **Test `-nojvm` on Headless Rapid Workers (`batch/+batch_sim/WorkerPool.m`):**
   - Verify whether R2026b `sim('sm_car', 'SimulationMode', 'rapid', ...)` works cleanly when worker processes launch with `-nojvm` (`WorkerPool` already has a pure-MATLAB `mkdir` fallback for `atomicClaim` and uses `.NET` `TerminateProcess` on Windows); if supported, enable `-nojvm` on workers to save another ~300–500 MB RAM per worker.
6. **Verify `minWheelFz` & `maxTireUsage` KPIs (`batch/+batch_sim/Outputs.m`):**
   - In `_p3_mc8` `metrics.csv`, `minWheelFz` reported `0.001` across all 8 runs (check whether `t >= 0.2 s` settling is too short or `MFMbody` `Fz` has a floor/sign convention) and `maxTireUsage` reported `67–73` (percentage vs `0–1` ratio). Verify/normalize both before ML dataset generation.
7. **Add Regression Unit Tests (`batch/run_tests.m`):**
   - Add tests covering multi-pass `--resume` in `metrics` mode (empty/`<missing>` `matFile` cells in `manifest.csv`), stale `progress.json` deletion before run start, and the expanded `Engine.targetKeyHash` fingerprint.

#### Recommended Phase 3 Execution Order
1. **`batch/+batch_sim/MonteCarlo.m`** (~200 LOC, register in `SSVT_FSAE.prj`) — Constrained Maximin LHS generator (`MonteCarlo.generate(maneuver, varargin)`) sampling across all 3 runtime parameter groups (chassis/aero, suspension/alignment, tire/env/driver) using `Params.specs()` bounds, outputting a v2 JSON config + ML-ready `design.csv`.
2. **`batch/run_headless.bat`** (~110 LOC, **strict ASCII + CRLF**) & **`batch/run_headless.sh`** (~110 LOC, **strict Unix LF**) — Clean v2 CLI wrappers (`--config`, `--workers`, `--mode`, `--output-mode`, `--output-dir`, `--rebuild`, `--resume`, `--zip`, `--stop-now <dir>`, `--stop-lap <dir>`, `--help`) delegating to `sm_car_batch(...)` and `batch_sim.Monitor.requestStop*`.
3. **`batch/ui.html`** (~480 LOC) — Zero-dependency browser config builder aligned to the v2 JSON schema (including `resume`, `stallTimeoutS`, `runTimeoutS`), dynamic parameter table covering all 27 `Params.specs()` entries (bounds, units, tooltips), sweep/run builder, and JSON import/export.
4. **Deferred fix:** Expand `Engine.targetKeyHash` fingerprint (after quick Phase 3 smoke tests against warm targets) + add `MonteCarlo` unit tests to `batch/run_tests.m`.
5. **`batch/README.md`** (~150 lines) — Concise user + developer guide covering MATLAB API, CLI launchers, UI workflow, `run_tests.m`, `apply_model_patches.m`, and Phase 4 v1 vs. v2 benchmark numbers (LOC, wall time, RAM, concurrency).
6. **Phase 3 Exit Verification Gate:**
   - `run_tests()` passes (`checkcode` 0 warnings across all `batch/**/*.m`, `apply_model_patches(verifyOnly=true)` 10/10, all unit tests green).
   - Line-ending & encoding checks: strict ASCII + CRLF for `batch/run_headless.bat`, strict Unix LF for `batch/run_headless.sh`.
   - End-to-end headless CLI run via `batch/run_headless.bat` from a UI-exported v2 JSON (plus `--stop-now` / `--stop-lap` / `--resume` CLI verification).
   - 8-run `MonteCarlo.generate('CRG Balkans', 'nSamples', 8, 'outputMode', 'metrics', ...)` LHS sweep across 3 workers verifying joined `design.csv` + `metrics.csv`.
   - Register all new files in `SSVT_FSAE.prj` and keep `git status` clean (never `git add -A`; discard stray `Double_Lane_Change_trajectory_default.mat` touches).



