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
   - Attack multi-core RAM ceiling (Phase 0 spike testing standalone `rsim.tlc` executables at ~0.1–0.3 GB/process to saturate all 4 cores on 16 GB RAM without `parpool`).
   - Attack per-run wall time (MSVC `/O2` optimization, minimal output logging in `metrics` mode).
   - Eliminate cold rebuilds by exposing all vehicle setup, alignment, friction, and lap-limit parameters as native run-time parameters in a single compiled target.
2. **Ease of use:**
   - Single `batch/` folder (repo root stays identical to upstream), registered on the MATLAB Project path.
   - Minimal v2 config schema (~10–12 fields instead of ~35), ergonomic MATLAB API, slim `.bat`/`.sh` CLI launchers, trimmed `batch/ui.html`, and first-class `MonteCarlo` LHS + ML `metrics.csv` export.
3. **Aggressive bloat reduction:**
   - Target **`< 2,200 LOC`** total (down from ~10,250 LOC — **~78% smaller**).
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

## 4. Phase 1: Minimal, Behavior-Preserving Upstream Edits

All edits below preserve **100% identical behavior** for teammates running normal MATLAB Desktop simulations. Each item will be verified against an unmodified Normal-mode baseline (`2436b43`) before moving on.

### 1A. Headless Startup Guard — `Scripts_Data/startup_sm_car.m`
- Add a clean headless guard:
  ```matlab
  is_headless = batchStartupOptionUsed || strcmp(getenv('SM_CAR_HEADLESS'), '1');
  ```
- Skip `ssc_build` when `Libraries/Vehicle/Utilities/Custom_lib.slx` already exists (prevents slow rebuilds and stops git from dirtying `Custom_lib.slx`).
- Skip opening `sm_car` GUI (`open_start_content = 0`) when `is_headless` is true.
- **Teammate impact:** Zero change in MATLAB Desktop (`is_headless == false`); faster startup when `Custom_lib.slx` is already built.
- **Bloat eliminated:** Replaces ~260 LOC of mirrored project bootstrap (`Workspace.m`) with a direct call to `startup_sm_car`.

### 1B. Project Path Registration — `SSVT_FSAE.prj` / `resources/project/`
- Add `batch/` to the MATLAB Project path so `sm_car_batch(...)` and `batch_sim.*` work automatically once the project opens, while keeping repo root clean.

### 1C. Native Run-time Setup Parameters — `sm_car.slx` (and referenced sub-libraries)
Switch selected scalar/vector setup parameters from Simscape **Compile-time** to **Run-time** (keeping suspension hardpoint coordinates and visual geometry **Compile-time** so Simscape symbolic constant-folding stays fast), and ensure clean `Simulink.Parameter` / tunable variable exposure so native RTP APIs (`rsimsetrtpparam` / `modifyTunableParameters`) work without manual XML/map parsing:

| Group | Parameters | Target Source Path |
|---|---|---|
| **1. Mass, CG, CoP & Chassis/Aero/Brakes (18)** | `mass`, `cgPos` (`sCG`), `copPos` (`sPressureCentre`), `springK_F/R`, `springPreload_F/R`, `arbK_F/R`, `aeroCL`, `aeroCD`, `airDensity`, `brakeMaxBar_F/R`, `windForceN`, `windDelay`, `windDuration`, `vGain` | `Vehicle.Chassis.Body.*`, `Vehicle.Chassis.SuspA1/A2.*`, `Vehicle.Chassis.Aero.*`, `Vehicle.Brakes.*`, `Driver.*` |
| **2. Dampers & Static Alignment (6+)** | `damperScale_F/R`, `camber_F/R` (`aCamber`), `toe_F/R` (`aToe`), `rideHeight_F/R` | `Vehicle.Chassis.Damper.*`, `Vehicle.Chassis.SuspA1/A2.*` |
| **3. Friction & Lap Limit (2)** | `muScale` (`[FL FR RL RR]` for both `MFEval` & `MFMbody`), `finalLap` (`Check_Final_lap`) | `sm_car/Road/Mu Scaling by Position`, `Tire_MFMbody.slx`, `sm_car/Check` |

- **Verification gate:** Confirm `< 1%` simulation speed difference from switching these parameters to Run-time (if any individual alignment/geometry param like `aCamber`/`aToe` cannot be made Simscape Run-time cleanly without hurting performance or failing Simscape rigidity rules, document it explicitly and keep it as a rare structural key or handle via Normal fallback).

### 1D. Native Runtime `MFMbody` Friction Scaling — `Libraries/Vehicle/Tire/MFMbody/MFMbody/Tire_MFMbody.slx`
- Add runtime `[muFL muFR muRL muRR]` scaling inputs (default `[1 1 1 1]`) multiplying effective `LMUX`/`LMUY` inside `Tire_MFMbody.slx`.
- **Teammate impact:** Default `[1 1 1 1]` produces bit-identical forces.
- **Bloat eliminated:** Removes `.tir` cloning (`work/tir_cache/`), structural key splitting on `MFMbody` `muScale`, and rebuilds across dry/wet track sweeps.

### 1E. Opt-In `Batch Control` Hook — `sm_car/Check`
- Add a tiny C-codegen-safe subsystem inside `sm_car/Check` controlled by a tunable scalar `batchCtrlEnable` (default **`0`**):
  - When `batchCtrlEnable == 0` (all normal teammate simulations): outputs `false`, performs zero file I/O, and leaves `nLap > Final_lap` completely unchanged.
  - When `batchCtrlEnable == 1` (batch runs):
    - Every `0.5 s` of simulation time, atomically writes `progress.json` (`{"t":..., "dist":..., "nLap":...}`) in the run's working directory.
    - Checks for `stop_now.flag` (immediate graceful stop at next tick) or `stop_lap.flag` (graceful stop as soon as `nLap` increments) and ORs into `Stop Simulation`, flushing full logged data cleanly.

### 1F. `OutBus` Compatibility Cleanup
- Inspect `Scripts_Data/sm_car_outbus.sldd` and `MFMbody` tire bus outputs: if unifying the `MFMbody` tire bus into `OutBus` keeps normal `MFEval` and `MFMbody` runs clean and `sm_car_plot_data(data)` intact, unify it so `out.yout` works everywhere (removing the `Rate Transition` / `logsout_sm_car` in-memory shim).

---

## 5. Phase 2: Slim `batch/` Architecture (`< 2,200 LOC`)

Everything lives in a single `batch/` directory so the repository root remains identical to upstream.

```text
batch/
├── sm_car_batch.m              (~140 LOC)  Public entry point: struct, JSON file, or run table
├── run_headless.bat            (~110 LOC)  Slim Windows CLI launcher (strict ASCII + CRLF)
├── run_headless.sh             (~110 LOC)  Slim Linux/macOS CLI launcher (strict Unix LF)
├── ui.html                     (~480 LOC)  Zero-dependency browser config builder (v2 schema)
├── README.md                   (~150 lines) Concise user + developer docs (replaces .docx)
└── +batch_sim/
    ├── Config.m                (~140 LOC)  Minimal v2 schema (~10-12 fields), defaults, validation
    ├── Params.m                (~200 LOC)  Single source of truth for all tunable params & bounds
    ├── Engine.m                (~330 LOC)  Target cache/build, native RTP patch, multi-process runner + tiny Normal fallback
    ├── Outputs.m               (~200 LOC)  SDI .mat export, lightweight metrics-only mode, signal filter, opt-in ZIP
    ├── Monitor.m               (~180 LOC)  Live progress.json polling, stop_now/stop_lap, batch.log, manifest.csv, errors/
    └── MonteCarlo.m            (~200 LOC)  Constrained Maximin LHS across all 3 param groups -> v2 JSON + design.csv
```

### Codebase Reduction Summary (v1 vs. v2)

| Area | v1 (`legacy/batch-v1`) | v2 (`batch-v2`) | How Bloat Is Eliminated |
|---|---:|---:|---|
| Core MATLAB (`+batch_sim/` + entry) | ~8,010 LOC (18 files) | ~1,390 LOC (7 files) | Native RTP + `rsim`/lean Rapid + upstream runtime params + `Default` controller focus; drop `WorkerCache`, `ResourceGate`, FR grouping, fallback maneuvers, custom XML/map parser |
| Headless Launchers (`.bat` + `.sh`) | 616 LOC | ~220 LOC | Thin wrappers forwarding clean v2 CLI flags |
| Browser Config UI | 1,601 LOC | ~480 LOC | Synced to ~10–12 v2 config fields + dynamic param table |
| Documentation | 31 pp Word `.docx` (binary XML) | ~150 lines `batch/README.md` | Plain Markdown, trivial to keep current |
| **Total** | **~10,250 LOC + 2 `.docx`** | **~2,090 LOC** | **~80% reduction** |

### Explicitly Dropped from v1
- All v1 backward compatibility (JSON schema, `work/rapid_targets/` layout, legacy CLI flags).
- `FLC_DYC_V3` / `FLC_DYC_V3_LUT` and custom controller gain plumbing (moved to Section 9 Future Enhancements; v2 focuses on the stock `Default` controller).
- Custom non-native fallback maneuvers (`ISO3888`, `Low Speed Steer`, `Mallory Park` fallbacks) — only native `sm_car_config_maneuver` events are supported.
- Legacy Normal+FastRestart multi-worker grouping, `WorkerCache` slot leases, and `ResourceGate` K-slot RAM semaphores (replaced by low-RAM standalone processes or simple bounded concurrency, plus a ~80 LOC simple Normal fallback for custom hooks).
- Word `.docx` maintenance (`Batch_Simulation_User_Guide.docx`, `Batch_Simulation_Technical_Reference.docx`).

---

## 6. Phase 3: Clean v2 Config Schema, Outputs & MATLAB API

### Minimal v2 JSON Schema (~10–12 Top-Level Fields)
```json
{
  "outputDir": "work/runs/balkans_mc_01",
  "workers": 4,
  "mode": "compiled",
  "rebuild": false,
  "outputMode": "metrics",
  "signals": [],
  "zipOutput": false,
  "continueOnError": true,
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
2. **`"metrics"`** (lightweight ML / Monte Carlo mode) — Extracts scalar KPIs in memory immediately after each run (`lapTime`, `endTime`, `distance`, `nLap`, `maxVx`, `maxAx`, `minAx`, `maxAbsGy`, `rmsRoll`, `rmsPitch`, `maxSlipAngle`, `energyWh`, `completed`, `stopReason`), appends a row to `metrics.csv` joined with run `params`, and discards raw time-series (keeping a 500-run Monte Carlo sweep to `< 5 MB` on disk).

### Ergonomic MATLAB API
```matlab
% 1. Run from JSON
res = sm_car_batch('my_sweep.json');

% 2. Quick inline parameter sweep
cfg = batch_sim.Config.new('CRG Balkans', 'workers', 4);
cfg = batch_sim.Config.addSweep(cfg, 'muScale', [0.70 0.85 1.00], 'arbK_R', [300 450]);
res = sm_car_batch(cfg);

% 3. Monte Carlo LHS sweep -> v2 JSON + design.csv -> run -> metrics.csv
mc = batch_sim.MonteCarlo.generate('CRG Balkans', 'nSamples', 200, 'outputMode', 'metrics');
res = sm_car_batch(mc.configPath);
```

### Live Progress & Graceful Early Stop
- Every active compiled run updates `<runDir>/progress.json` every `0.5 s` of sim time; `Monitor.m` displays a clean single-line status per worker (`[W1] #04 wet_stiff_rear | t=28.5/120s | 412m | Lap 1 | ETA 04:12`) and logs milestones to `batch.log` + incremental `manifest.csv`.
- Dropping `stop_now.flag` or `stop_lap.flag` in the batch output directory (or via `batch/run_headless.bat --stop-lap <dir>`) cleanly triggers graceful early termination on active runs and flushes all logged data + metrics.

---

## 7. Implementation Roadmap & Verification Matrix

| Phase | Deliverable | Verification Gate |
|---|---|---|
| **Phase 0** | `rsim.tlc` vs `raccel.tlc` spike benchmark | Both `WOT Braking` & `CRG Balkans` (`Default`) compile, pass `< 0.1%` physics parity, measure 4-core RAM & wall time; lock engine choice |
| **Phase 1** | Isolated upstream commits (`startup_sm_car.m`, `sm_car.slx` runtime params & `Batch Control`, `Tire_MFMbody.slx` `muScale`, `OutBus`, `SSVT_FSAE.prj`) | Normal MATLAB Desktop runs (`WOT Braking`, `Skidpad`, `CRG Balkans`) match unmodified `main` (`2436b43`); every new runtime param changes physics accurately with zero rebuild |
| **Phase 2** | Core `batch/` package (`Config`, `Params`, `Engine`, `Outputs`, `Monitor`, `sm_car_batch.m`) | `checkcode` 0 warnings; unit tests on config/param mapping/metrics; live 4-process `WOT Braking` + `CRG Balkans` E2E sweep; `stop_lap.flag` & `stop_now.flag` graceful stop verified; Normal fallback verified |
| **Phase 3** | `MonteCarlo.m`, `run_headless.bat`/`.sh`, `ui.html`, `batch/README.md` | End-to-end headless CLI run from UI-exported v2 JSON; 8-run `MonteCarlo` LHS sweep in `metrics` mode produces joined `design.csv` + `metrics.csv`; ASCII+CRLF / Unix LF line-ending checks pass |
| **Phase 4** | Final benchmark & docs | Document v1 vs. v2 wall-time, RAM, concurrency, and LOC numbers in `batch/README.md` |

---

## 8. Key Risks & Mitigations

| Risk | Mitigation |
|---|---|
| **`rsim.tlc` incompatible with OpenCRG C-Mex S-functions or Simscape variable-step** | Phase 0 spike tests `CRG Balkans` (`MFMbody` + OpenCRG) first before any v2 code is written; clean fallback to Candidate B (`raccel.tlc` + native `modifyTunableParameters`). |
| **Some alignment/geometry params (e.g., `aCamber`/`aToe` or `sCG`) fail Simscape Run-time conversion or hurt step speed** | Test each parameter group individually in Phase 1C; keep any problematic geometric parameter Compile-time (structural target key / Normal fallback) rather than compromising solver speed. |
| **Windows 260-char `MAX_PATH` during C codegen** | Stage builds in a short repo-relative directory (`work/.b_<pid>/`, ~65 chars on `D:\Formula`, falling back to `%TEMP%\smb_<pid>` if repo path is long). |
| **R2026b headless `-batch` shutdown deadlock** | Retain the tiny ~25 LOC clean exit guard when running headless serial MATLAB (`TerminateProcess` / `Runtime.halt` after flushing logs and restoring workspace); if `rsim.tlc` runs standalone `.exe` children, worker processes never hit MATLAB shutdown hangs at all. |
| **Stray MATLAB binary touches (`Custom_lib.slx`, `Double_Lane_Change_trajectory_default.mat`)** | Fixed at source in Phase 1A (`startup_sm_car.m` skips `ssc_build` if `Custom_lib.slx` exists); verify `git status` clean before every commit. |

---

## 9. Future Enhancements (Deferred / Out of Scope for v2)

- **Custom Torque Vectoring / `FLC_DYC_V3` Support & Fast LUT Variant (`FLC_DYC_V3_LUT`):**
  - If the team later adopts `FLC_DYC_V3` for batch sweeps, add a separate pre-baked `n-D Lookup Table` variant (`FLC_DYC_V3_LUT`, ~2× speedup with `< 0.1–0.2%` parity while leaving stock `FLC_DYC_V3` untouched) and expose `Kp_Yaw`, `Kp_beta`, PID gains, `UndersteerGradient`, and `Control.TrqVec.*` as runtime-tunable parameters.
  - Fix the `Vehicle.Chassis.TireA1`/`TireA2` alias in `Torque Vector 4 Motor` if that variant is ever needed.
- **Fixed-Step Local Solver Opt-In:**
  - Phase 0B showed stock `sm_car_config_solver(mdl, 'fixed step')` (`2 ms` Backward Euler + `ode1`) runs **2.8× faster** on `WOT Braking` (`34.9 s` vs `97.3 s`, `+0.056%` `maxVx` parity). Deferred for now (sticking to `ode23t` default); worth benchmarking on `CRG Balkans` later as an opt-in speed mode.

---

## 10. Handoff Notes for Starting Phase 1 (New Thread)

### Verified Environment & Baselines (`2436b43`, `DESKTOP-DRAGOS`)
- **MATLAB / Compiler:** R2026b + MSVC 2026 (`MSVC180`). Verified licenses: `Simulink=1`, `SimMechanics=1`, `Real-Time_Workshop=1`, `RTW_Embedded_Coder=1`, `MATLAB_Coder=1`, `Simulink_Compiler=1`, `Compiler=1`, `Distrib_Computing_Toolbox=1`.
- **Unmodified `WOT Braking` (`MFEval`, `Default`, `ode23t`, `6 s`) baselines:**
  - Normal warm: `97.30 s` (`16.22 s/sim-s`), `maxVx = 15.894170 m/s`, `endXY = (48.3511, 0.0003) m`, `601` logged samples (`out.yout{1}.Values.VehBus`).
  - Rapid Accel (`SimCompilerOptimization = 'on'`, `/O2 /Oy- /Og-`): build `20m 58s`, warm `96.49 s`, `maxVx = 15.894147 m/s` (`-0.00014%`), `endXY = (48.3510, 0.0003) m`.
- **Current `sm_car.slx` saved config:** `Solver=ode23t`, `RelTol=1e-3`, `AbsTol=1e-3`, `MaxStep=0.4`, `SaveOutput=on`, `SaveFormat=Dataset`, `SignalLogging=off`, `SimCompilerOptimization=off`, `BuildConfiguration=Faster Builds`.

### Practical Gotchas Learned in v1 & Phase 0
1. **R2026b headless `-batch` shutdown deadlock:** Once `sm_car` is loaded in a serial `matlab -batch` session on Windows, normal exit can hang in `DllMain(DLL_PROCESS_DETACH)`. Use the `.NET` P/Invoke `kernel32.dll!TerminateProcess(IntPtr(-1), exitCode)` exit guard after flushing output (reference `git show legacy/batch-v1:sm_car_batch_sim.m`).
2. **PowerShell 5.1 shell:** Never use `&&` / `||` chaining; use `;` and explicit `$LASTEXITCODE` checks.
3. **Git cleanliness:**
   - `work/` was cleaned on disk (note: upstream `2436b43` still tracks stale `work/.DS_Store` and `work/slprj/*` files, so avoid `git add -A` — always stage explicit files!).
   - `sm_car_import_maneuver_data` may touch `Libraries/Event/Scene/Double_Lane_Change/Double_Lane_Change_trajectory_default.mat`; run `git checkout --` on it before committing.
   - Use `~isfile(customLibPath)` (not `exist`, which returns `4` for `.slx`) in `startup_sm_car.m` before running `ssc_build`.
4. **Silence tire warnings during headless `sim()`:** MFEval emits ~15 MB of inclination-angle saturation warnings if `warning('off', 'all')` isn't active during `sim()`.
5. **`OutBus` dataset structure:** Root outport `out.yout` has 1 element (`out.yout{1}.Values.VehBus`, `.DrvBus`, `.CtrlBus`, `.RdBus`, `.PostBus`, `.TrlBus`).

### Recommended Phase 1 Execution Order
1. **Commit 1A:** Edit `Scripts_Data/startup_sm_car.m` (headless guard + `~isfile(Custom_lib.slx)` check) and verify both headless boot and normal MATLAB Desktop behavior.
2. **Commit 1B:** Create `batch/` placeholder (`batch/README.md` or entry stub) and register `batch/` on the `SSVT_FSAE.prj` path (via MATLAB Project API so `resources/project/` XML stays valid).
3. **Audit before editing `.slx`:** Run a read-only MATLAB inspection script on `sm_car.slx` and `Libraries/Vehicle/Tire/MFMbody/MFMbody/Tire_MFMbody.slx` to list exact block paths, Simscape `Run-time` vs `Compile-time` conf settings for every Group 1–3 parameter, `sm_car/Check` internals, and `MFMbody` `OutBus` bus-type mismatch details.
4. **Commits 1C–1F (one clean commit each):**
   - `1C`: Switch verified Group 1–3 setup & alignment parameters to Simscape Run-time + clean RTP exposure; verify `< 1%` speed impact and exact Normal-mode parity vs `2436b43`.
   - `1D`: Add native runtime `[muFL muFR muRL muRR]` scaling (default `[1 1 1 1]`) inside `Tire_MFMbody.slx`.
   - `1E`: Add opt-in `Batch Control` hook (`batchCtrlEnable = 0` default) inside `sm_car/Check` for `0.5 s` `progress.json` + `stop_now.flag` / `stop_lap.flag`.
   - `1F`: Unify `MFMbody` tire bus into `Scripts_Data/sm_car_outbus.sldd` (if clean & non-breaking for both `MFEval` and `MFMbody`).
5. **Phase 1 Exit Gate:** Verify Normal-mode `WOT Braking`, `Skidpad`, and `CRG Balkans` (`Default`) match `2436b43`, and verify Rapid Accelerator (`SimCompilerOptimization = 'on'`) tunes every newly exposed Run-time parameter with zero rebuild.

