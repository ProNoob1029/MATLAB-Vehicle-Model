# `sm_car` Batch Simulation Toolkit (v2)

Clean-slate, high-throughput batch runner for `sm_car.slx` (MATLAB **R2026b**, `Default` controller) using cached **Rapid Accelerator** (`raccel.tlc`) targets, native runtime `bp_*` parameter tuning (zero rebuilds across 25 vehicle/alignment/friction/env parameters), bounded multi-process headless workers (`-nojvm` on Windows), and ML-ready CSV/SDI exports.

---

## 1. Quick Start

### MATLAB API
```matlab
% 1. Run from a v2 JSON config (built manually or exported from batch/ui.html)
res = sm_car_batch('my_sweep.json');

% 2. Quick inline Cartesian sweep (zero rebuilds across runtime params)
cfg = batch_sim.Config.new('CRG Balkans', 'workers', 2, 'outputMode', 'metrics', 'stopTime', 60);
cfg = batch_sim.Config.addSweep(cfg, 'muScale', [0.70 0.85 1.00], 'arbK_R', [3.0 5.5]);
res = sm_car_batch(cfg);

% 3. Constrained Maximin LHS Monte Carlo -> v2 JSON + design.csv -> metrics.csv
mc  = batch_sim.MonteCarlo.generate('CRG Balkans', 'nSamples', 100, 'outputMode', 'metrics');
res = sm_car_batch(mc.configPath);

% 4. Time-series ML / autoencoder dataset (compressed -v7 .mat with selected channels)
mc  = batch_sim.MonteCarlo.generate('CRG Balkans', 'nSamples', 100, 'outputMode', 'full', ...
    'signals', {'VehBus.Chassis.Body.CG.*', 'VehBus.Chassis.Whl*.Fz', 'DrvBus.Reference.*', 'PostBus.*'});
res = sm_car_batch(mc.configPath);
```

### Headless CLI Launchers
- **Windows** (`batch/run_headless.bat`, strict ASCII + CRLF):
  ```bat
  batch\run_headless.bat --config work\runs\mc\mc_config.json --workers 2
  batch\run_headless.bat --stop-lap work\runs\mc
  batch\run_headless.bat --stop-now work\runs\mc
  batch\run_headless.bat --config work\runs\mc\mc_config.json --resume
  ```
- **Linux / macOS** (`batch/run_headless.sh`, strict ASCII + LF):
  ```bash
  ./batch/run_headless.sh --config work/runs/mc/mc_config.json --workers 2
  ./batch/run_headless.sh --stop-now work/runs/mc
  ./batch/run_headless.sh --config work/runs/mc/mc_config.json --resume
  ```
- Supported CLI flags: `--config`, `--workers`, `--mode` (`compiled`|`normal`), `--output-mode` (`full`|`metrics`), `--output-dir`, `--rebuild`, `--resume`, `--zip`, `--remote` (Windows sidecar monitor in `batch/remote/`), `--stop-now <dir>`, `--stop-lap <dir>`, `--help`.

### Zero-Dependency Browser Config Builder
Open `batch/ui.html` directly in any browser (`file://`, no server or CDN required) to configure all **13 v2 schema fields**, browse/add from all **27 `Params.specs()`** parameters, build Cartesian sweeps, validate bounds live, and import/export v2 JSON configs.

---

## 2. v2 JSON Config Schema (13 Top-Level Fields, Strict Validation)

Unknown top-level or run keys fail fast with `batch_sim:UnknownOption` / `batch_sim:UnknownRunField`.

| Field | Default | Description |
|---|---|---|
| `outputDir` | auto | Output folder (`work/runs/<timestamp>_<maneuver>` if blank) |
| `workers` | RAM/core cap | Parallel workers (`2` default on 16 GB; explicit `--workers 3` supported) |
| `mode` | `"compiled"` | `"compiled"` (Rapid Accelerator cache) or `"normal"` (Simulink Normal fallback) |
| `rebuild` | `false` | Wipe and rebuild cached Rapid Accelerator target |
| `resume` | `false` | Clear stale stop flags, restore `OK` runs from `manifest.csv`, run remaining |
| `outputMode` | `"full"` | `"full"` (`-v7` SDI `.mat` + `metrics.csv`) or `"metrics"` (KPIs CSV only) |
| `signals` | `[]` | OutBus wildcard filters for `outputMode="full"` (empty = full `OutBus`) |
| `zipOutput` | `false` | Archive `.mat`, `metrics.csv`, `manifest.csv`, `batch.log`, and config snapshot |
| `continueOnError` | `true` | Continue remaining runs after an `ERROR`/`TIMEOUT` |
| `stallTimeoutS` | `600` | Soft stall cap (s) without a `progress.json` tick (`0` disables). True `0%`-CPU deadlocks are killed at `N` s; CPU-active stiff `ode23t` integration extends up to `3*N` s (`t=0` init gets `max(2*N, 600)` s soft / `2x` hard) |
| `runTimeoutS` | `0` | Hard per-run wall-time cap in seconds (`0` = disabled) |
| `defaults` | `{maneuver, stopTime, params}` | Inherited defaults for all runs (supports all 10 `sm_car.slx` hyperlink maneuvers + aliases: `Balkans`, `Balkans Endurance`, `FSG`, `Constant Speed`, with automatic `MFMbody`/`MFEval` tire switching) |
| `runs` | `[...]` | List of `{tag, maneuver?, stopTime?, params}` run specs |

---

## 3. Tunable Parameters (27 Total via `batch_sim.Params.specs()`)

- **25 Runtime Parameters (Zero Rebuild, Native RTP via 34 `bp_*` Variables):**
  - *Chassis & Aero:* `mass`, `inertia` (`1x3`), `cgPos` (`1x3`), `copPos` (`1x3`), `aeroCL`, `aeroCD`, `brakeMaxBar_F`, `brakeMaxBar_R`
  - *Suspension & Alignment:* `springK_F`, `springK_R`, `springPreload_F`, `springPreload_R`, `arbK_F`, `arbK_R`, `camber_F`, `camber_R`, `toe_F`, `toe_R`
  - *Tire, Env & Driver:* `muScale` (scalar or `[FL FR RL RR]`, scales both `MFEval` and `MFMbody`), `airDensity`, `windForceN` (`1x3`), `windDelay`, `windDuration`, `vGain`, `finalLap`
- **2 Compile-Time Parameters (Separate Cached Target Key):** `damperScale_F`, `damperScale_R` (101-pt `Damper_Nonlinear.slx` TLU kept compile-time to avoid +17.6% solver overhead).

---

## 4. Outputs & 19 Scalar KPIs

Every batch writes `config_snapshot.json`, `batch.log`, incremental `manifest.csv`, incremental `metrics.csv` (joined with flattened run params), and `errors/` (full stack traces on failure).

- **`outputMode: "full"`:** Saves compressed `-v7` `.mat` (auto-upgrading to `-v7.3` > 2 GB) containing variable `data` (`Simulink.SimulationData.Dataset`, compatible with `sm_car_plot_data(data)` and Simulink Data Inspector).
- **`outputMode: "metrics"`:** Computes all 19 KPIs in memory and discards raw time-series (`< 5 MB` for 500 runs):
  - *Pace & Distance:* `lapTime` (s, ignores `< 5 s` start-line crossings), `endTime` (s), `distance` (m), `nLap`
  - *Kinematics & Energy:* `maxVx` (m/s), `maxAx` / `minAx` (m/s²), `maxAbsGy` (m/s²), `rmsRoll` / `rmsPitch` (deg), `maxSlipAngle` (deg), `energyWh` (Wh)
  - *FSAE Stability:* `maxLatDev` / `rmsLatDev` (m), `meanUndersteerGrad` (deg/g), `minWheelFz` (N for `t >= 0.2 s`; `0.001 N` indicates MFMbody inside-wheel lift), `maxTireUsage` (`%` peak combined utilization from `PostBus.TireUsage_Comb.*`)
  - *Status:* `completed` (`0`/`1`), `stopReason` (`stopTime`, `finalLap`, `stop_lap`, `stop_now`, `checkStop`, `timeout`, `error`)

---

## 5. Developer Guide & Maintenance

- **Self-Test Suite (~25 s, zero build):**
  ```matlab
  run_tests()
  ```
  Verifies `checkcode` (0 warnings across all `batch/**/*.m`), `apply_model_patches(struct('verifyOnly', true))` (13/13), `Config`, `Params` (34 `bp_*` active-variant bindings + Normal-mode baseline reset), `Outputs`, `Monitor`, `Engine` (`targetKeyHash` + numeric-tag / multi-pass `--resume`), `WorkerPool` (`atomicClaim`, CPU-aware soft/hard stall & bootstrap/idle watchdogs, + stale `progress.json` cleanup), `MonteCarlo`, launcher ASCII/CRLF/LF encoding, and `ui.html` schema coverage.
- **Re-Applying Upstream Model Patches:**
  After pulling future `.slx` updates from `upstream/main`, run `apply_model_patches()` (or `apply_model_patches(struct('verifyOnly', true))` to audit) to idempotently re-apply all behavior-preserving Phase 1 edits (`Chassis Inertia` runtime tuning, `MFMbody` `LMUX`/`LMUY` scaling + `OutBus` alignment, opt-in `Batch Control` in `sm_car/Check`).
- **Target Cache (`work/targets/<12hex>/`):**
  Automatically keyed (`v2_bp4|`) by maneuver, tire class, `damperScale_F/R`, MATLAB release, platform arch, C compiler, `sm_car.slx`, `sm_car_outbus.sldd`, `Body_Utilities.slx`, `Custom_lib.slx`, `Tire_MFMbody.slx`, `Tire_MFEval.slx`, `DWPUSH.slx`, `Damper_Nonlinear.slx`, `sm_car_ARTTU_*.xlsx`, `Params.m`, `Scripts_Data/Data_Vehicle/*.m`, all `.tir` files under `Libraries/Vehicle/Tire/Data_TIR/`, and all event/maneuver/scene scripts & `.crg`/`.mat` assets under `Scripts_Data/Configure_Event/` and `Libraries/Event/`. Also caches a portable `workerVars` + relative project path bundle in `target_meta.mat` so headless multi-worker batches skip `openProject` in the coordinator (~0.35 GB coordinator RAM, ~3 s startup on cache hits).

---

## 6. Benchmark Summary (v1 vs. v2 on `DESKTOP-DRAGOS`)

Measured on `DESKTOP-DRAGOS` (4c/4t i3-8100, 16 GB RAM, MATLAB R2026b + MSVC 2026, `Achilles_DWishbone`):

| Metric | v1 (`legacy/batch-v1`) | v2 (`batch-v2`) | Notes |
|---|---:|---:|---|
| Runtime / CLI / UI / Docs LOC | ~10,250 LOC + 2 `.docx` | 5,537 LOC (Markdown docs) | **~46% smaller** (+1,206 LOC new `apply_model_patches` + `run_tests` tooling) |
| Core MATLAB Files | 18 files (~8,010 LOC) | 8 files (4,160 LOC) | Eliminated RTP/XML parsing, `WorkerCache`, `ResourceGate`, `.tir` cloning |
| Cold Rebuilds on Setup/Alignment/`mu` Sweeps | ~21 min per structural change | **0 rebuilds** (1 cached target) | All 25 setup/alignment/`MFMbody` friction/env params tune natively via `bp_*` |
| `WOT Braking` (`6 s`) Parity vs. Normal | Reference (`15.89417 m/s`) | `15.8937–15.8941 m/s` (`< 0.003%`) | `-nojvm` Rapid worker matches JVM bit-for-bit to 15 digits |
| `CRG Balkans` (`4 s`, 3w Rapid, `MFMbody`) | Required `.tir` clones + `logsout` | `8/8 OK` MC LHS, unified `OutBus` | Filtered SDI `.mat`: `0.125 MB` (vs `1.29 MB` unfiltered); `metrics` mode: `0` `.mat` |
| 16 GB RAM Behavior (3w vs. 2w default) | Normal+FR: ~8.5 GB / 2w | 3w `-nojvm` + serialized load + explicit mem release + `t>=0.5s` stagger: **`3.47 GB` peak combined WS** (`3.29 GB` MATLAB + `0.61 GB` sim host, `5.81 GB` free) | Down from `8.54–10.08 GB` peak (`0.33 GB` free); `Config.defaultWorkers()` remains conservative `2` on 16 GB, `--workers 3` comfortable |
