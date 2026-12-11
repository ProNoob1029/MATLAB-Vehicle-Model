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

## 3. Phase 0: Execution Engine Spike (Gate Before Implementation)

Before writing `batch/+batch_sim/Engine.m`, run a focused feasibility benchmark on `DESKTOP-DRAGOS` comparing two compiled execution engines on **`WOT Braking` (`MFEval`, `Default`)** and **`CRG Balkans` (`MFMbody`, `Default`)**:

### Candidate A (Primary Target): Standalone `rsim.tlc` (`sm_car.exe`)
`rsim.tlc` is installed at `C:\Program Files\MATLAB\R2026b\rtw\c\rsim\rsim.tlc`.
- **How it works:** Build `sm_car` once per structural target with `rsim.tlc` (variable-step solver + Simscape supported) to produce a standalone native executable `sm_car.exe` + template `rtp.mat`.
- **Runtime execution:** A single lightweight controller modifies `rtp.mat` via `rsimgetrtp` / `rsimsetrtpparam` and spawns **4 concurrent `sm_car.exe -p run_rtp.mat -o run_out.mat -tf <T>` processes** directly.
- **Expected payoff:**
  - **~0.1–0.3 GB RAM per concurrent simulation** (vs ~6.0–6.3 GB/worker in v1 `parpool`), unlocking full **4/4 core saturation** on 16 GB RAM with `< 1.5 GB` total memory.
  - **Zero `parpool` startup (~60 s saved), zero `WorkerCache`, zero `ResourceGate`, zero R2026b worker shutdown deadlocks.**
  - Native OS-level process kill/monitoring and trivial work-stealing queue.

### Candidate B (Fallback Engine): Lean Rapid Accelerator (`raccel.tlc`)
Used if `rsim.tlc` fails licensing, OpenCRG C-library linking, or Simscape variable-step parity.
- **How it works:** Build once via `Simulink.BlockDiagram.buildRapidAcceleratorTarget` (with MSVC `/O2` verified), tune via native `Simulink.BlockDiagram.modifyTunableParameters` / `Simulink.SimulationInput` (clean because upstream params are native Run-time), and run with bounded worker concurrency (`RapidAcceleratorUpToDateCheck = 'off'`).

### Phase 0 Go/No-Go Checklist
- [ ] Verify Simulink Coder license + `rsim.tlc` build succeeds for both `WOT Braking` (`MFEval`, `Default`) and `CRG Balkans` (`MFMbody` + OpenCRG, `Default`).
- [ ] Verify MSVC optimization flags (`/O2` default vs custom `OPT_OPTS`) and measure single-run wall time.
- [ ] Verify physics parity (`maxVx`, `maxGy`, `endXY`, lap time) vs Normal-mode baseline (`< 0.1%`).
- [ ] Verify 4-concurrent-process wall time and peak RAM on `DESKTOP-DRAGOS`.
- [ ] Verify output `.mat` format from `rsim` (`rt_yout` / `logsout`) converts cleanly to SDI `Simulink.SimulationData.Dataset` compatible with `sm_car_plot_data(data)`.
- **Decision:** Lock **Candidate A (`rsim.tlc`)** if all checks pass; otherwise lock **Candidate B (`raccel.tlc`)**. Record the decision and benchmark numbers directly in this plan.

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
