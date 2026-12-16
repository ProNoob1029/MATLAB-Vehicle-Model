# `sm_car` Remote Batch Monitor (Cloudflare Worker + Sidecar Watcher)

Public, read-only web dashboard for monitoring headless `sm_car` batch runs from any phone or browser, with password-gated remote **Stop After Lap**, **Stop Now**, and **Resume** controls.

- **Free tier safe:** Uses a SQLite-backed Cloudflare **Durable Object** (`new_sqlite_classes`) instead of KV (100k req/day free, strong consistency, zero manual DB setup).
- **Zero open ports:** The simulation PC pushes snapshots outbound over HTTPS every 10 s.
- **MATLAB-independent sidecar:** `watch_remote.ps1` runs outside MATLAB so heartbeats, host CPU/RAM, and remote Stop/Resume keep working even if MATLAB stalls or exits.

---

## 1. One-Time Cloudflare Deploy (~2 min)

Requires a free Cloudflare account and Node.js (`npx`).

```powershell
cd batch\remote
npx wrangler login
npx wrangler deploy
```

Set the two secrets (never committed to Git):

```powershell
# Secret used by your simulation PC to push status updates (pick any long random string)
npx wrangler secret put PUSH_TOKEN

# Password required in the web UI for Stop Lap / Stop Now / Resume buttons
npx wrangler secret put CONTROL_PASSWORD
```

`wrangler deploy` prints your public dashboard URL, e.g. `https://sm-car-batch-monitor.<subdomain>.workers.dev`.
Anyone with that URL can view progress read-only; Stop/Resume actions require `CONTROL_PASSWORD`.

---

## 2. Configure Your Simulation PC (Local, Gitignored)

Create `batch\remote\remote.local.json` (gitignored):

```json
{
  "url": "https://sm-car-batch-monitor.<subdomain>.workers.dev",
  "pushToken": "<the PUSH_TOKEN you set above>"
}
```

*(Alternatively, set environment variables `SM_CAR_REMOTE_URL` and `SM_CAR_REMOTE_TOKEN`.)*

---

## 3. Usage

### Option A: Auto-start with `run_headless.bat --remote`
```bat
batch\run_headless.bat --config work\runs\mc\mc_config.json --workers 2 --remote
```
Spawns `watch_remote.ps1` detached in the background so it stays alive even if you click **Stop After Lap** / **Stop Now** remotely and later click **Resume Batch**.

### Option B: Run the watcher standalone (auto-follows latest batch under `work\runs\`)
```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File batch\remote\watch_remote.ps1
```
Or pin it to a specific batch folder:
```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File batch\remote\watch_remote.ps1 -OutputDir work\runs\my_sweep
```

Pass `-ExitWhenDone` if you want the watcher to exit automatically once all runs reach `COMPLETED`.
