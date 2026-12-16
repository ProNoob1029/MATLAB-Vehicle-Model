import { DurableObject } from "cloudflare:workers";

const MAX_PUSH_BYTES = 262144; // 256 KB safety cap
const VALID_ACTIONS = new Set(["stop_lap", "stop_now", "resume", "cancel_command"]);

export default {
  async fetch(request, env) {
    const url = new URL(request.url);
    const id = env.MONITOR.idFromName("default");
    const stub = env.MONITOR.get(id);

    if (request.method === "GET" && (url.pathname === "/" || url.pathname === "/index.html")) {
      return new Response(DASHBOARD_HTML, {
        headers: {
          "content-type": "text/html; charset=utf-8",
          "cache-control": "no-store",
          "content-security-policy":
            "default-src 'self'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; connect-src 'self'; img-src 'self' data:;"
        }
      });
    }

    if (request.method === "GET" && url.pathname === "/api/state") {
      return stub.fetch(new Request("https://do/state", { method: "GET" }));
    }

    if (request.method === "POST" && url.pathname === "/api/push") {
      if (!env.PUSH_TOKEN) {
        return jsonResp({ ok: false, error: "PUSH_TOKEN secret is not configured on Worker." }, 503);
      }
      const auth = request.headers.get("authorization") || "";
      const token = auth.startsWith("Bearer ") ? auth.slice(7).trim() : "";
      if (!(await timingSafeEqual(token, env.PUSH_TOKEN))) {
        return jsonResp({ ok: false, error: "Unauthorized" }, 401);
      }
      const raw = await request.text();
      if (raw.length > MAX_PUSH_BYTES) {
        return jsonResp({ ok: false, error: "Payload too large" }, 413);
      }
      return stub.fetch(
        new Request("https://do/push", {
          method: "POST",
          headers: { "content-type": "application/json" },
          body: raw
        })
      );
    }

    if (request.method === "POST" && url.pathname === "/api/command") {
      if (!env.CONTROL_PASSWORD) {
        return jsonResp({ ok: false, error: "CONTROL_PASSWORD secret is not configured on Worker." }, 503);
      }
      let body;
      try {
        body = await request.json();
      } catch {
        return jsonResp({ ok: false, error: "Invalid JSON body" }, 400);
      }
      const pw = (request.headers.get("x-control-password") || body?.password || "").toString();
      if (!(await timingSafeEqual(pw, env.CONTROL_PASSWORD))) {
        return jsonResp({ ok: false, error: "Invalid control password" }, 401);
      }
      const action = (body?.action || "").toString();
      if (!VALID_ACTIONS.has(action)) {
        return jsonResp({ ok: false, error: "Unsupported action" }, 400);
      }
      return stub.fetch(
        new Request("https://do/command", {
          method: "POST",
          headers: { "content-type": "application/json" },
          body: JSON.stringify({ action })
        })
      );
    }

    return jsonResp({ ok: false, error: "Not found" }, 404);
  }
};

export class BatchMonitorDO extends DurableObject {
  constructor(ctx, env) {
    super(ctx, env);
    this.sql = ctx.storage.sql;
    this.sql.exec("CREATE TABLE IF NOT EXISTS kv (k TEXT PRIMARY KEY, v TEXT NOT NULL)");
  }

  getJson(key, fallback = null) {
    const rows = this.sql.exec("SELECT v FROM kv WHERE k = ?", key).toArray();
    if (!rows.length) return fallback;
    try {
      return JSON.parse(rows[0].v);
    } catch {
      return fallback;
    }
  }

  setJson(key, val) {
    if (val === null || val === undefined) {
      this.sql.exec("DELETE FROM kv WHERE k = ?", key);
    } else {
      this.sql.exec(
        "INSERT INTO kv (k, v) VALUES (?, ?) ON CONFLICT(k) DO UPDATE SET v = excluded.v",
        key,
        JSON.stringify(val)
      );
    }
  }

  async fetch(request) {
    const url = new URL(request.url);
    const nowIso = new Date().toISOString();

    if (request.method === "GET" && url.pathname === "/state") {
      return jsonResp({
        ok: true,
        serverTime: nowIso,
        pushedAt: this.getJson("pushedAt", null),
        batch: this.getJson("batch", null),
        pendingCommand: this.getJson("pendingCommand", null),
        lastCommandResult: this.getJson("lastCommandResult", null)
      });
    }

    if (request.method === "POST" && url.pathname === "/push") {
      let body;
      try {
        body = await request.json();
      } catch {
        return jsonResp({ ok: false, error: "Invalid JSON" }, 400);
      }

      let pending = this.getJson("pendingCommand", null);
      if (body.ackCommand && pending && body.ackCommand.id === pending.id) {
        this.setJson("lastCommandResult", {
          id: pending.id,
          action: pending.action,
          status: String(body.ackCommand.status || "ok"),
          message: String(body.ackCommand.message || ""),
          at: nowIso
        });
        pending = null;
        this.setJson("pendingCommand", null);
      }

      if (body.batch && typeof body.batch === "object") {
        this.setJson("batch", body.batch);
      }
      this.setJson("pushedAt", nowIso);

      return jsonResp({
        ok: true,
        serverTime: nowIso,
        pendingCommand: pending
      });
    }

    if (request.method === "POST" && url.pathname === "/command") {
      const body = await request.json();
      const action = body.action;
      if (action === "cancel_command") {
        this.setJson("pendingCommand", null);
        return jsonResp({ ok: true, pendingCommand: null });
      }
      const cmd = {
        id: crypto.randomUUID(),
        action,
        requestedAt: nowIso
      };
      this.setJson("pendingCommand", cmd);
      return jsonResp({ ok: true, pendingCommand: cmd });
    }

    return jsonResp({ ok: false, error: "Not found" }, 404);
  }
}

async function timingSafeEqual(a, b) {
  const enc = new TextEncoder();
  const key = await crypto.subtle.importKey(
    "raw",
    enc.encode("sm-car-batch-monitor-eq-v1"),
    { name: "HMAC", hash: "SHA-256" },
    false,
    ["sign"]
  );
  const [ha, hb] = await Promise.all([
    crypto.subtle.sign("HMAC", key, enc.encode(String(a || ""))),
    crypto.subtle.sign("HMAC", key, enc.encode(String(b || "")))
  ]);
  const ua = new Uint8Array(ha);
  const ub = new Uint8Array(hb);
  let diff = ua.length ^ ub.length;
  for (let i = 0; i < ua.length; i++) diff |= ua[i] ^ ub[i];
  return diff === 0;
}

function jsonResp(obj, status = 200) {
  return new Response(JSON.stringify(obj), {
    status,
    headers: {
      "content-type": "application/json; charset=utf-8",
      "cache-control": "no-store"
    }
  });
}

const DASHBOARD_HTML = `<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>sm_car Batch Monitor</title>
<style>
  :root {
    --bg: #0f1218; --card: #171c26; --card2: #1d2432; --border: #2a3346;
    --text: #e6ecf5; --muted: #8b98b0; --accent: #4f8cff;
    --ok: #2ecc71; --warn: #f1c40f; --err: #e74c3c; --stop: #e67e22;
  }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif; background: var(--bg); color: var(--text); line-height: 1.45; }
  .wrap { max-width: 1120px; margin: 0 auto; padding: 16px; }
  header { display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 12px; margin-bottom: 16px; }
  h1 { margin: 0; font-size: 1.25rem; display: flex; align-items: center; gap: 10px; }
  .badge { display: inline-block; padding: 3px 10px; border-radius: 999px; font-size: 0.78rem; font-weight: 700; letter-spacing: 0.03em; }
  .b-RUNNING { background: rgba(79,140,255,0.2); color: #7db0ff; border: 1px solid #4f8cff; }
  .b-COMPLETED { background: rgba(46,204,113,0.18); color: var(--ok); border: 1px solid var(--ok); }
  .b-STOPPED, .b-STOPPING { background: rgba(230,126,34,0.2); color: #ffab5e; border: 1px solid var(--stop); }
  .b-ERROR, .b-OFFLINE { background: rgba(231,76,60,0.2); color: #ff8073; border: 1px solid var(--err); }
  .b-IDLE { background: rgba(139,152,176,0.18); color: var(--muted); border: 1px solid var(--border); }
  .meta { color: var(--muted); font-size: 0.85rem; }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(220px, 1fr)); gap: 12px; margin-bottom: 16px; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 14px; }
  .card h2 { margin: 0 0 10px; font-size: 0.92rem; text-transform: uppercase; letter-spacing: 0.05em; color: var(--muted); }
  .stat { font-size: 1.45rem; font-weight: 700; }
  .sub { font-size: 0.82rem; color: var(--muted); margin-top: 2px; }
  .bar-bg { background: #0c0f15; border-radius: 999px; height: 9px; overflow: hidden; margin-top: 8px; border: 1px solid var(--border); }
  .bar-fg { height: 100%; background: linear-gradient(90deg, #3b82f6, #22d3ee); transition: width 0.4s ease; }
  .workers { display: grid; grid-template-columns: repeat(auto-fit, minmax(280px, 1fr)); gap: 10px; }
  .wcard { background: var(--card2); border: 1px solid var(--border); border-radius: 8px; padding: 11px; }
  .whead { display: flex; justify-content: space-between; align-items: baseline; gap: 8px; font-weight: 600; font-size: 0.9rem; }
  .wmeta { display: flex; flex-wrap: wrap; gap: 10px; margin-top: 6px; font-size: 0.8rem; color: var(--muted); }
  .controls { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
  input[type=password] { background: #0c0f15; border: 1px solid var(--border); color: var(--text); border-radius: 6px; padding: 7px 10px; font-size: 0.88rem; min-width: 190px; }
  button { border: 1px solid var(--border); border-radius: 6px; padding: 7px 12px; font-size: 0.85rem; font-weight: 600; cursor: pointer; color: var(--text); background: var(--card2); }
  button:hover { filter: brightness(1.15); }
  button:disabled { opacity: 0.5; cursor: not-allowed; }
  .btn-lap { background: rgba(230,126,34,0.22); border-color: var(--stop); color: #ffb570; }
  .btn-now { background: rgba(231,76,60,0.22); border-color: var(--err); color: #ff8c80; }
  .btn-res { background: rgba(46,204,113,0.2); border-color: var(--ok); color: #6ef0a5; }
  .tbl-wrap { overflow-x: auto; }
  table { width: 100%; border-collapse: collapse; font-size: 0.82rem; }
  th, td { text-align: left; padding: 7px 9px; border-bottom: 1px solid var(--border); white-space: nowrap; }
  th { color: var(--muted); font-weight: 600; position: sticky; top: 0; background: var(--card); }
  .st-OK { color: var(--ok); font-weight: 700; }
  .st-ERROR, .st-TIMEOUT { color: var(--err); font-weight: 700; }
  .st-STOPPED { color: var(--stop); font-weight: 700; }
  .st-PENDING { color: var(--muted); }
  pre { margin: 0; background: #0b0e14; border: 1px solid var(--border); border-radius: 8px; padding: 10px; font-size: 0.76rem; color: #c7d3e8; max-height: 300px; overflow: auto; white-space: pre-wrap; word-break: break-word; }
  .notice { padding: 8px 12px; border-radius: 8px; font-size: 0.85rem; margin-bottom: 12px; background: rgba(241,196,15,0.12); border: 1px solid rgba(241,196,15,0.45); color: #f8de7e; }
  .notice.ok { background: rgba(46,204,113,0.12); border-color: rgba(46,204,113,0.45); color: #7ef2ad; }
  .notice.err { background: rgba(231,76,60,0.14); border-color: rgba(231,76,60,0.45); color: #ff948a; }
  .section { margin-bottom: 16px; }
</style>
</head>
<body>
<div class="wrap">
  <header>
    <div>
      <h1>sm_car Batch Monitor <span id="stateBadge" class="badge b-IDLE">LOADING</span></h1>
      <div class="meta" id="batchSubtitle">Waiting for first watcher heartbeat...</div>
    </div>
    <div class="meta" id="heartbeatInfo">--</div>
  </header>

  <div id="cmdBanner"></div>

  <div class="grid">
    <div class="card">
      <h2>Batch Progress</h2>
      <div class="stat" id="progText">0 / 0</div>
      <div class="sub" id="progSub">OK: 0 | Err: 0 | Stop: 0</div>
      <div class="bar-bg"><div class="bar-fg" id="progBar" style="width:0%"></div></div>
    </div>
    <div class="card">
      <h2>Host Memory</h2>
      <div class="stat" id="ramText">--</div>
      <div class="sub" id="ramSub">MATLAB / SimHost: --</div>
      <div class="bar-bg"><div class="bar-fg" id="ramBar" style="width:0%"></div></div>
    </div>
    <div class="card">
      <h2>Host CPU &amp; Workers</h2>
      <div class="stat" id="cpuText">--</div>
      <div class="sub" id="cpuSub">--</div>
    </div>
    <div class="card">
      <h2>Batch Config</h2>
      <div class="stat" style="font-size:1.05rem" id="manText">--</div>
      <div class="sub" id="cfgSub">--</div>
    </div>
  </div>

  <div class="card section">
    <h2>Active Workers</h2>
    <div id="workersWrap" class="workers"><div class="meta">No active workers.</div></div>
  </div>

  <div class="card section">
    <h2>Remote Controls (Password Required)</h2>
    <div class="controls">
      <input type="password" id="ctrlPw" placeholder="Control password" autocomplete="current-password">
      <button class="btn-lap" onclick="sendCmd('stop_lap')">Stop After Lap</button>
      <button class="btn-now" onclick="sendCmd('stop_now')">Stop Now</button>
      <button class="btn-res" onclick="sendCmd('resume')">Resume Batch</button>
      <button onclick="sendCmd('cancel_command')">Clear Queued Cmd</button>
    </div>
    <div class="sub" id="ctrlMsg" style="margin-top:8px">Read-only monitoring is open; password is verified server-side only for Stop/Resume actions.</div>
  </div>

  <div class="card section">
    <h2>Runs &amp; Metrics</h2>
    <div class="tbl-wrap">
      <table>
        <thead>
          <tr>
            <th>#</th><th>Tag</th><th>Status</th><th>Wall</th><th>End t</th>
            <th>Lap t</th><th>maxVx</th><th>max|Gy|</th><th>minFz</th><th>Stop</th>
          </tr>
        </thead>
        <tbody id="runsBody"><tr><td colspan="10" class="meta">No runs reported yet.</td></tr></tbody>
      </table>
    </div>
  </div>

  <div class="card section">
    <h2>Recent Log (batch.log)</h2>
    <pre id="logPre">No log lines yet.</pre>
  </div>
</div>

<script>
const esc = (s) => String(s ?? "").replace(/[&<>"']/g, (c) => ({ "&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;" }[c]));
const fmtNum = (v, d=2) => (v !== null && v !== undefined && v !== "" && Number.isFinite(Number(v))) ? Number(v).toFixed(d) : "--";
const fmtDur = (sec) => {
  const n = Number(sec);
  if (!Number.isFinite(n) || n < 0) return "--";
  const s = Math.round(n);
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60), r = s % 60;
  return h > 0 ? h + ":" + String(m).padStart(2,"0") + ":" + String(r).padStart(2,"0")
               : String(m).padStart(2,"0") + ":" + String(r).padStart(2,"0");
};

let lastPollMs = 0;

async function refresh() {
  try {
    const resp = await fetch("/api/state", { cache: "no-store" });
    const data = await resp.json();
    render(data);
  } catch (e) {
    document.getElementById("heartbeatInfo").textContent = "Fetch error: " + e.message;
  }
}

function render(data) {
  const b = data.batch;
  const srvMs = Date.parse(data.serverTime || new Date().toISOString());
  const pushMs = data.pushedAt ? Date.parse(data.pushedAt) : NaN;
  const ageS = Number.isFinite(pushMs) ? Math.max(0, Math.round((srvMs - pushMs) / 1000)) : null;
  const stale = ageS !== null && ageS > 45;

  let st = b ? (b.state || "IDLE") : "IDLE";
  if (stale && (st === "RUNNING" || st === "STOPPING")) st = "OFFLINE";

  const badge = document.getElementById("stateBadge");
  badge.textContent = st;
  badge.className = "badge b-" + st;

  document.getElementById("heartbeatInfo").textContent =
    ageS === null ? "No heartbeat received yet" :
    (stale ? "STALE (" + ageS + "s ago)" : "Live heartbeat: " + ageS + "s ago") +
    (b && b.host && b.host.hostname ? " | " + b.host.hostname : "");

  // Command banner
  const banner = document.getElementById("cmdBanner");
  let bannerHtml = "";
  if (data.pendingCommand) {
    bannerHtml += '<div class="notice">Queued command: <strong>' + esc(data.pendingCommand.action) +
      '</strong> (waiting for watcher pickup since ' + esc(data.pendingCommand.requestedAt) + ')</div>';
  }
  if (data.lastCommandResult) {
    const r = data.lastCommandResult;
    const cls = r.status === "ok" ? "ok" : "err";
    bannerHtml += '<div class="notice ' + cls + '">Last command <strong>' + esc(r.action) +
      '</strong> [' + esc(r.status) + ']: ' + esc(r.message) + ' (' + esc(r.at) + ')</div>';
  }
  banner.innerHTML = bannerHtml;

  if (!b) return;

  document.getElementById("batchSubtitle").textContent =
    (b.batchName || "Batch") + (b.maneuver ? " | " + b.maneuver : "");

  const c = b.counts || {};
  const total = Number(c.total || 0);
  const done = Number(c.ok || 0) + Number(c.error || 0) + Number(c.stopped || 0);
  const pct = total > 0 ? Math.min(100, Math.round((done / total) * 100)) : 0;
  document.getElementById("progText").textContent = done + " / " + total + " (" + pct + "%)";
  document.getElementById("progSub").textContent =
    "OK: " + (c.ok || 0) + " | Err: " + (c.error || 0) + " | Stop: " + (c.stopped || 0) + " | Pend: " + (c.pending || 0);
  document.getElementById("progBar").style.width = pct + "%";

  const h = b.host || {};
  if (Number.isFinite(Number(h.ramUsedGB)) && Number.isFinite(Number(h.ramTotalGB))) {
    const rPct = Math.min(100, Math.round((h.ramUsedGB / Math.max(0.1, h.ramTotalGB)) * 100));
    document.getElementById("ramText").textContent = fmtNum(h.ramUsedGB, 2) + " / " + fmtNum(h.ramTotalGB, 2) + " GB";
    document.getElementById("ramSub").textContent =
      "MATLAB: " + fmtNum(h.matlabWsMB, 0) + " MB (" + (h.matlabCount || 0) + ") | SimHost: " +
      fmtNum(h.simHostWsMB, 0) + " MB (" + (h.simHostCount || 0) + ")";
    document.getElementById("ramBar").style.width = rPct + "%";
  }
  document.getElementById("cpuText").textContent = Number.isFinite(Number(h.cpuPct)) ? fmtNum(h.cpuPct, 0) + "%" : "--";
  document.getElementById("cpuSub").textContent =
    "Active workers: " + ((b.activeWorkers || []).length) + " / " + (b.workers || "--") +
    (b.coordinatorAlive ? " | Coord alive" : " | Coord idle");

  document.getElementById("manText").textContent = b.maneuver || "--";
  document.getElementById("cfgSub").textContent =
    "mode=" + (b.mode || "--") + " | out=" + (b.outputMode || "--") + " | workers=" + (b.workers || "--");

  // Active workers
  const wWrap = document.getElementById("workersWrap");
  const aw = b.activeWorkers || [];
  if (!aw.length) {
    wWrap.innerHTML = '<div class="meta">No active workers right now.</div>';
  } else {
    wWrap.innerHTML = aw.map((w) => {
      const stT = Number(w.stopTime);
      const t = Number(w.t);
      const wpct = (Number.isFinite(t) && Number.isFinite(stT) && stT > 0) ? Math.min(100, Math.max(0, (t / stT) * 100)) : 0;
      const tStr = Number.isFinite(t) ? t.toFixed(1) + (Number.isFinite(stT) ? "/" + stT.toFixed(0) + "s" : "s") : "init (t=0)";
      const distStr = (w.dist !== null && w.dist !== undefined && Number(w.dist) < 9999) ? Math.round(w.dist) + "m" : "--";
      const lapStr = (w.nLap !== null && w.nLap !== undefined && Number(w.nLap) < 9999) ? Math.round(w.nLap) : "0";
      return '<div class="wcard">' +
        '<div class="whead"><span>[W' + esc(w.workerId) + '] #' + String(w.runIndex || 0).padStart(2, "0") + ' ' + esc(w.tag || "") + '</span><span>' + esc(tStr) + '</span></div>' +
        '<div class="bar-bg"><div class="bar-fg" style="width:' + wpct.toFixed(1) + '%"></div></div>' +
        '<div class="wmeta"><span>Dist: ' + esc(distStr) + '</span><span>Lap: ' + esc(lapStr) +
        '</span><span>Wall: ' + fmtDur(w.wallS) + '</span><span>ETA: ' + esc(w.eta || "--:--") + '</span></div>' +
        '</div>';
    }).join("");
  }

  // Runs table
  const runs = b.runs || [];
  const tbody = document.getElementById("runsBody");
  if (!runs.length) {
    tbody.innerHTML = '<tr><td colspan="10" class="meta">No runs reported yet.</td></tr>';
  } else {
    tbody.innerHTML = runs.map((r) => {
      const s = String(r.status || "PENDING");
      return '<tr>' +
        '<td>' + esc(r.runIndex) + '</td>' +
        '<td>' + esc(r.tag) + '</td>' +
        '<td class="st-' + esc(s) + '">' + esc(s) + '</td>' +
        '<td>' + fmtDur(r.wallTimeS) + '</td>' +
        '<td>' + fmtNum(r.endTimeS, 2) + '</td>' +
        '<td>' + fmtNum(r.lapTime, 2) + '</td>' +
        '<td>' + fmtNum(r.maxVx, 2) + '</td>' +
        '<td>' + fmtNum(r.maxAbsGy, 2) + '</td>' +
        '<td>' + fmtNum(r.minWheelFz, 1) + '</td>' +
        '<td>' + esc(r.stopReason || "") + '</td>' +
        '</tr>';
    }).join("");
  }

  // Log
  const logLines = b.logTail || [];
  document.getElementById("logPre").textContent = logLines.length ? logLines.join("\\n") : "No log lines yet.";
}

async function sendCmd(action) {
  const pw = document.getElementById("ctrlPw").value;
  const msgEl = document.getElementById("ctrlMsg");
  if (!pw) {
    msgEl.textContent = "Enter the control password first.";
    return;
  }
  if (action === "stop_now" && !confirm("Send STOP NOW (halts active runs immediately)?")) return;
  if (action === "stop_lap" && !confirm("Send STOP AFTER LAP (finishes current lap then stops)?")) return;
  if (action === "resume" && !confirm("Send RESUME (re-launches batch with --resume)?")) return;

  msgEl.textContent = "Sending " + action + "...";
  try {
    const resp = await fetch("/api/command", {
      method: "POST",
      headers: { "content-type": "application/json", "x-control-password": pw },
      body: JSON.stringify({ action })
    });
    const res = await resp.json();
    if (!resp.ok || !res.ok) {
      msgEl.textContent = "Rejected: " + (res.error || resp.status);
    } else {
      msgEl.textContent = "Queued '" + action + "'. Watcher will pick it up on the next heartbeat (~10s).";
      refresh();
    }
  } catch (e) {
    msgEl.textContent = "Network error: " + e.message;
  }
}

refresh();
setInterval(refresh, 5000);
</script>
</body>
</html>`;
