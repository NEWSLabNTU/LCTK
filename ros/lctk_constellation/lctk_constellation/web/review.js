"use strict";
// Constellation review page. Polls /api/status at 2 Hz; timeline, coverage, cloud
// and overlays refresh after every new solve.
const COLORS = ["#2f6db5", "#c2552d", "#2e8b57", "#8a4fb5", "#b38a1f", "#1f8a8a"];
let lastSolve = null;

async function get(path) {
  const r = await fetch(path, { cache: "no-store" });
  if (!r.ok) throw new Error(`${path}: ${r.status}`);
  return r.json();
}
async function post(path, body) {
  const r = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
  return r.json();
}
const fmt = (v, d = 2) => (v === null || v === undefined || Number.isNaN(v) ? "–" : Number(v).toFixed(d));

function drawGraph(status) {
  const svg = document.getElementById("graph");
  const names = status.sensors.map((s) => s.name);
  const pos = {};
  names.forEach((n, i) => {
    const a = (2 * Math.PI * i) / names.length - Math.PI / 2;
    pos[n] = [200 + 150 * Math.cos(a), 130 + 95 * Math.sin(a)];
  });
  const stroke = { ok: "var(--ok)", degenerate: "var(--warn)", collecting: "var(--mute)", none: "var(--none)" };
  let html = "";
  for (const e of status.edges) {
    const [x1, y1] = pos[e.a], [x2, y2] = pos[e.b];
    html += `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="${stroke[e.stage]}" stroke-width="${e.stage === "ok" ? 3 : 2}" ${e.stage === "collecting" ? 'stroke-dasharray="5 4"' : ""}/>`;
    html += `<text x="${(x1 + x2) / 2}" y="${(y1 + y2) / 2 - 4}" font-size="11" text-anchor="middle" fill="currentColor">${e.samples}</text>`;
  }
  for (const s of status.sensors) {
    const [x, y] = pos[s.name];
    html += `<circle cx="${x}" cy="${y}" r="7" fill="${s.kind === "camera" ? "#2f6db5" : "#c2552d"}"/>`;
    html += `<text x="${x}" y="${y + 20}" font-size="12" text-anchor="middle" fill="currentColor">${s.name}${s.name === status.reference ? " (ref)" : ""}</text>`;
  }
  svg.innerHTML = html;
}

function drawSensors(status) {
  let html = "<tr><th>sensor</th><th>offset</th><th>σ offset</th><th>σ rot</th><th>σ trans</th><th>speed</th><th>incidence</th><th>seen</th></tr>";
  for (const s of status.sensors) {
    const live = status.live[s.name] || {};
    const fast = live.speed_mps !== undefined && live.speed_mps !== null && live.speed_mps > status.max_speed;
    html += `<tr><td>${s.name}</td><td>${fmt(s.offset_ms, 1)} ms</td>` +
      `<td class="${s.offset_weak ? "hint" : ""}">${fmt(s.sigma_offset_ms, 1)} ms${s.offset_weak ? " — vary speed" : ""}</td>` +
      `<td>${fmt(s.sigma_rotation_deg, 3)}°</td>` +
      `<td>${fmt(s.sigma_translation_m * 1000, 1)} mm</td>` +
      `<td class="${fast ? "hint" : ""}">${fmt(live.speed_mps)} m/s${fast ? " — slow down" : ""}</td>` +
      `<td>${fmt(live.incidence_deg, 0)}°</td><td>${s.observations}</td></tr>`;
  }
  document.getElementById("sensors").innerHTML = html;
}

function meter(fill) {
  return `<span class="meter"><i style="width:${Math.round(100 * fill)}%"></i></span>`;
}

function drawEdges(status) {
  let html = "<tr><th>edge</th><th>stage</th><th>samples</th><th>position spread</th><th>orientation spread</th><th>residual</th><th>next</th></tr>";
  for (const e of status.edges) {
    html += `<tr><td>${e.a} – ${e.b}</td><td class="stage-${e.stage}">${e.stage}</td><td>${e.samples}</td>` +
      `<td>${meter(e.position_fill)} ${fmt(e.position_spread_m[2])} m</td>` +
      `<td>${meter(e.normal_fill)} ${fmt(e.normal_spread_deg[1], 0)}°</td>` +
      `<td>${fmt(e.rms[0])} / ${fmt(e.rms[1])}</td><td class="hint">${e.hints.join("; ")}</td></tr>`;
  }
  document.getElementById("edges").innerHTML = html;
}

async function drawTimeline() {
  const data = await get("/api/timeline");
  const host = document.getElementById("timeline");
  host.innerHTML = "";
  const all = Object.values(data.edges).flat();
  if (!all.length) { host.textContent = "No solve yet."; return; }
  const t0 = Math.min(...all.map((p) => p[0])), t1 = Math.max(...all.map((p) => p[0]));
  const ymax = Math.max(3, ...all.map((p) => p[1]));
  Object.entries(data.edges).forEach(([name, points], i) => {
    const c = document.createElement("canvas");
    c.width = 1200; c.height = 90;
    const g = c.getContext("2d");
    const X = (t) => 40 + ((t - t0) / Math.max(t1 - t0, 1e-9)) * (c.width - 50);
    const Y = (v) => c.height - 12 - (Math.min(v, ymax) / ymax) * (c.height - 22);
    g.fillStyle = "rgba(179,58,58,0.15)";
    for (const [a, b] of data.rejected) g.fillRect(X(a), 0, X(b) - X(a), c.height);
    g.strokeStyle = getComputedStyle(document.body).getPropertyValue("--line");
    g.beginPath(); g.moveTo(40, Y(1)); g.lineTo(c.width, Y(1)); g.stroke();
    g.fillStyle = COLORS[i % COLORS.length];
    for (const [t, v] of points) g.fillRect(X(t) - 1, Y(v) - 1, 3, 3);
    g.fillStyle = getComputedStyle(document.body).getPropertyValue("--fg");
    g.font = "12px system-ui"; g.fillText(name, 44, 12);
    let dragStart = null;
    const toTime = (ev) => t0 + ((ev.offsetX * (c.width / c.clientWidth) - 40) / (c.width - 50)) * (t1 - t0);
    c.onmousedown = (ev) => { dragStart = toTime(ev); };
    c.onmouseup = async (ev) => {
      if (dragStart === null) return;
      const a = Math.min(dragStart, toTime(ev)), b = Math.max(dragStart, toTime(ev));
      dragStart = null;
      if (b - a > 0.2) { await post("/api/reject", { start: a, end: b }); drawTimeline(); }
    };
    host.appendChild(c);
  });
  const list = document.getElementById("rejected");
  list.innerHTML = data.rejected.length ? "<h2>Rejected</h2>" : "";
  data.rejected.forEach(([a, b], i) => {
    const row = document.createElement("div");
    row.innerHTML = `${fmt(a - t0, 1)} s – ${fmt(b - t0, 1)} s `;
    const btn = document.createElement("button");
    btn.textContent = "restore";
    btn.onclick = async () => { await post("/api/restore", { index: i }); drawTimeline(); };
    row.appendChild(btn); list.appendChild(row);
  });
}

function scatter(canvas, series) {
  const g = canvas.getContext("2d");
  g.clearRect(0, 0, canvas.width, canvas.height);
  const all = Object.values(series).flat();
  if (!all.length) return;
  const xs = all.map((p) => p[0]), ys = all.map((p) => p[1]);
  const [x0, x1, y0, y1] = [Math.min(...xs), Math.max(...xs), Math.min(...ys), Math.max(...ys)];
  const span = Math.max(x1 - x0, y1 - y0, 0.5);
  const S = (canvas.height - 30) / span;
  // x forward is up the page, y left is left.
  const P = (p) => [canvas.width / 2 - (p[1] - (y0 + y1) / 2) * S, canvas.height - 15 - (p[0] - x0) * S];
  let row = 14;
  Object.entries(series).forEach(([name, pts], i) => {
    g.fillStyle = COLORS[i % COLORS.length];
    for (const p of pts) { const [u, v] = P(p); g.fillRect(u - 1, v - 1, 2.5, 2.5); }
    g.fillText(name, 6, row); row += 14;
  });
}

async function refreshSolveViews(status) {
  drawTimeline();
  scatter(document.getElementById("coverage"), await get("/api/coverage"));
  scatter(document.getElementById("cloud"), await get("/api/cloud"));
  const host = document.getElementById("overlays");
  host.innerHTML = "";
  for (const s of status.sensors.filter((x) => x.kind === "camera")) {
    const img = document.createElement("img");
    img.alt = `${s.name} with LiDAR board points`;
    img.src = `/api/overlay/${encodeURIComponent(s.name)}.jpg?t=${Date.now()}`;
    img.onerror = () => { img.replaceWith(Object.assign(document.createElement("p"), { className: "muted", textContent: `${s.name}: no image yet` })); };
    host.appendChild(img);
  }
}

async function tick() {
  try {
    const status = await get("/api/status");
    document.getElementById("state").textContent =
      `${status.state} · ${status.observations} observations` + (status.samples ? ` · ${status.samples} samples` : "") +
      (status.reason ? ` · ${status.reason}` : "");
    drawGraph(status); drawSensors(status); drawEdges(status);
    if (status.solve_id !== lastSolve && status.solve_id !== null) {
      lastSolve = status.solve_id;
      refreshSolveViews(status);
    }
  } catch (err) {
    document.getElementById("state").textContent = `disconnected (${err.message})`;
  }
}
setInterval(tick, 500);
tick();
