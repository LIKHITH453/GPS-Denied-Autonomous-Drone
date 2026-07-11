/* ── State ──────────────────────────────────────────────────── */
let state = {
  position: { x: 0, y: 0, z: 0 }, target: null,
  battery: { voltage: 0, current: 0, remaining: 0 },
  uwb: null, lidar: [], status: null, connected: false,
  optical_flow_quality: 0, failsafe_level: "NOMINAL",
};
let waypoints = [];
let lastStateTime = 0;
let telemRate = 0;
let logTimer = null;
let positionHistory = [];

/* ── SocketIO ───────────────────────────────────────────────── */
const socket = io({ transports: ["websocket"], upgrade: false });

socket.on("connect", () => {
  setConnected(true);
  toast("info", "Connected to drone");
});
socket.on("disconnect", () => {
  setConnected(false);
  toast("error", "Disconnected from drone");
});

let drawPending = false;
socket.on("state", (data) => {
  const now = performance.now();
  if (lastStateTime > 0) telemRate = Math.round(1000 / (now - lastStateTime));
  lastStateTime = now;
  state = data;
  if (!drawPending) {
    drawPending = true;
    requestAnimationFrame(() => { drawPending = false; updateUI(); });
  }
});

/* ── Connection ─────────────────────────────────────────────── */
function setConnected(ok) {
  const el = document.getElementById("connection-status");
  el.textContent = ok ? "Connected" : "Disconnected";
  el.className = "badge badge-conn" + (ok ? " connected" : "");
}

/* ── API ────────────────────────────────────────────────────── */
async function api(method, path, body) {
  const opts = { method, headers: { "Content-Type": "application/json" } };
  if (body) opts.body = JSON.stringify(body);
  try {
    const resp = await fetch(path, opts);
    const data = await resp.json();
    if (!resp.ok) throw new Error(data.error || resp.statusText);
    return data;
  } catch (e) {
    throw e;
  }
}

async function fetchState() {
  try { const d = await api("GET", "/api/state"); if (d) { state = d; updateUI(); } }
  catch {}
}
async function fetchStatus() {
  try { const d = await api("GET", "/api/status"); if (d) state.status = d; }
  catch {}
}
async function fetchLog() {
  try {
    const d = await api("GET", "/api/log");
    renderLog(d);
  } catch {}
}

/* ── Toasts ─────────────────────────────────────────────────── */
function toast(type, msg) {
  const container = document.getElementById("toast-container");
  const el = document.createElement("div");
  el.className = "toast toast-" + type;
  el.innerHTML = `<span>${escHtml(msg)}</span><button class="toast-close" onclick="this.parentElement.remove()">×</button>`;
  container.appendChild(el);
  setTimeout(() => { if (el.parentElement) el.remove(); }, 4000);
}

/* ── Confirmation Modal ─────────────────────────────────────── */
function confirmAction(title, message, callback) {
  const modal = document.getElementById("confirm-modal");
  document.getElementById("modal-title").textContent = title;
  document.getElementById("modal-message").textContent = message;
  modal.classList.remove("hidden");
  const confirmBtn = document.getElementById("modal-confirm");
  const cancelBtn = document.getElementById("modal-cancel");
  const close = () => modal.classList.add("hidden");
  confirmBtn.onclick = () => { close(); callback(); };
  cancelBtn.onclick = close;
  modal.querySelector(".modal-backdrop").onclick = close;
}

/* ── Helpers ────────────────────────────────────────────────── */
function escHtml(s) { return String(s).replace(/[&<>"']/g, (c) => ({ "&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;" })[c]); }

/* ── Main Update ────────────────────────────────────────────── */
function updateUI() {
  document.getElementById("telemetry-rate").textContent = telemRate + " Hz";
  updateBattery();
  updatePosition();
  updateSensors();
  updateMission();
  updateFlightMode();
  drawMap();
  drawLidar();
}

/* ── Flight Mode ────────────────────────────────────────────── */
function updateFlightMode() {
  const mode = state.status?.flight_mode || "--";
  const el = document.getElementById("flight-mode");
  el.textContent = mode;
  el.style.borderColor = mode === "GUIDED" ? "rgba(88,166,255,0.4)" :
    mode === "STABILIZE" ? "rgba(210,153,34,0.4)" :
    mode === "LOITER" ? "rgba(63,185,80,0.4)" : "transparent";
  const fsLevel = state.failsafe_level || state.status?.failsafe_level || "NOMINAL";
  const fsEl = document.getElementById("failsafe-level");
  fsEl.textContent = fsLevel;
  fsEl.className = "badge badge-fs fs-" + fsLevel.toLowerCase();
  const armed = state.status?.armed;
  document.getElementById("status-armed").textContent = armed ? "Yes" : "No";
  document.getElementById("status-armed").style.color = armed ? "var(--accent-green)" : "var(--text-muted)";
  document.getElementById("status-of").textContent = state.optical_flow_quality || state.status?.optical_flow_quality || 0;
}

/* ── Battery ────────────────────────────────────────────────── */
function updateBattery() {
  const b = state.battery;
  const pct = Math.min(100, Math.max(0, b.remaining || 0));
  const text = document.getElementById("battery-text");
  text.textContent = pct + "%";
  text.style.color = pct > 50 ? "var(--accent-green)" : pct > 20 ? "var(--accent-yellow)" : "var(--accent-red)";
  document.getElementById("battery-voltage").textContent = (b.voltage || 0).toFixed(1) + "V";
  document.getElementById("battery-current").textContent = (b.current || 0).toFixed(1) + " A";
  document.getElementById("battery-power").textContent = ((b.voltage || 0) * (b.current || 0)).toFixed(0) + " W";
  const circumference = 213.6;
  const offset = circumference * (1 - pct / 100);
  const ring = document.getElementById("battery-ring-fill");
  ring.style.strokeDashoffset = offset;
  ring.style.stroke = pct > 50 ? "var(--accent-green)" : pct > 20 ? "var(--accent-yellow)" : "var(--accent-red)";
}

/* ── Position ───────────────────────────────────────────────── */
function updatePosition() {
  const p = state.position;
  document.getElementById("pos-x").textContent = (p.x || 0).toFixed(2);
  document.getElementById("pos-y").textContent = (p.y || 0).toFixed(2);
  document.getElementById("pos-z").textContent = (p.z || 0).toFixed(2);
  document.getElementById("pos-heading").textContent = state.status?.heading !== undefined ? Math.round(state.status.heading) : 0;
  document.getElementById("map-coords").textContent = (p.x || 0).toFixed(1) + ", " + (p.y || 0).toFixed(1);

  positionHistory.push({x: p.x || 0, y: p.y || 0});
  if (positionHistory.length > 200) positionHistory.shift();

  const dst = state.pid?.distance;
  document.getElementById("pos-dst").textContent = dst !== undefined ? dst.toFixed(2) : "--";

  if (state.pid) {
    document.getElementById("pid-vx").textContent = state.pid.vx.toFixed(2);
    document.getElementById("pid-vy").textContent = state.pid.vy.toFixed(2);
    document.getElementById("pid-vz").textContent = state.pid.vz.toFixed(2);
  }
}

/* ── Sensors ────────────────────────────────────────────────── */
function updateSensors() {
  if (!state.status) return;
  const setSensor = (id, ok) => {
    const dot = document.querySelector("#" + id + " .dot");
    if (dot) dot.className = "dot " + (ok ? "on" : "off");
  };
  setSensor("sensor-pixhawk", state.status.connected);
  setSensor("sensor-lidar", state.status.lidar);
  setSensor("sensor-uwb", state.status.uwb);
  const ofq = state.status.optical_flow_quality || 0;
  document.getElementById("of-quality").textContent = ofq;
  setSensor("sensor-opticalflow", ofq > 0);
}

/* ── Mission ────────────────────────────────────────────────── */
function updateMission() {
  if (!state.status?.mission) return;
  const m = state.status.mission;
  document.getElementById("mission-wp").textContent = (m.current_index ?? 0) + " / " + (m.total ?? 0);
  const pct = m.total > 0 ? ((m.current_index ?? 0) / m.total) * 100 : 0;
  document.getElementById("mission-progress-fill").style.width = pct + "%";
  const se = document.getElementById("mission-status");
  if (m.complete) { se.textContent = "Complete"; se.className = "status-badge status-complete"; }
  else if (m.active) { se.textContent = "In Progress"; se.className = "status-badge status-active"; }
  else { se.textContent = "Idle"; se.className = "status-badge status-idle"; }
  renderWaypoints();
}

function renderWaypoints() {
  const list = document.getElementById("mission-waypoints-list");
  const m = state.status?.mission;
  if (!m || !m.total) { list.innerHTML = '<div class="wp-empty">No waypoints configured</div>'; return; }
  let html = "";
  for (let i = 0; i < m.total; i++) {
    const cls = i < m.current_index ? "done" : i === m.current_index ? "active" : "";
    const label = i < m.current_index ? "✓" : i === m.current_index ? "→" : (i + 1);
    html += '<div class="wp-item"><div class="wp-idx ' + cls + '">' + label + '</div><span class="wp-coords">WP ' + (i + 1) + '</span></div>';
  }
  list.innerHTML = html;
}

/* ── Command Log ────────────────────────────────────────────── */
function renderLog(entries) {
  const list = document.getElementById("command-log");
  if (!entries || entries.length === 0) {
    list.innerHTML = '<div class="log-empty">No commands yet</div>';
    return;
  }
  let html = "";
  for (const e of entries.slice(-100).reverse()) {
    const cls = e.result === "ok" ? "log-ok" : e.result !== "ok" ? "log-err" : "";
    const detail = e.detail ? " " + escHtml(e.detail) : "";
    html += '<div class="log-entry"><span class="log-time">' + escHtml(e.time) + '</span><span class="log-action ' + cls + '">' + escHtml(e.action) + '</span><span class="log-detail">' + detail + '</span></div>';
  }
  list.innerHTML = html;
}

/* ── Map ────────────────────────────────────────────────────── */
function drawMap() {
  const canvas = document.getElementById("map-canvas");
  const ctx = canvas.getContext("2d");
  const W = canvas.width, H = canvas.height;
  const pad = 30;
  const mapSize = 100;
  const scale = (W - 2 * pad) / mapSize;
  ctx.clearRect(0, 0, W, H);

  ctx.strokeStyle = "#1a2332"; ctx.lineWidth = 1;
  for (let i = 0; i <= mapSize; i += 10) {
    const p = pad + i * scale;
    ctx.beginPath(); ctx.moveTo(p, pad); ctx.lineTo(p, H - pad); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(pad, p); ctx.lineTo(W - pad, p); ctx.stroke();
  }
  ctx.fillStyle = "#3a4560"; ctx.font = "10px monospace"; ctx.textAlign = "center";
  for (let i = 10; i <= mapSize; i += 10) { ctx.fillText(i, pad + i * scale, H - pad + 14); }
  ctx.textAlign = "right";
  for (let i = 10; i <= mapSize; i += 10) { ctx.fillText(i, pad - 6, pad + (mapSize - i) * scale + 4); }

  // Position trail
  for (let i = 0; i < positionHistory.length; i++) {
    const pt = positionHistory[i];
    const sx = pad + pt.x * scale;
    const sy = H - pad - pt.y * scale;
    if (sx >= pad && sx <= W - pad && sy >= pad && sy <= H - pad) {
      const alpha = 0.05 + 0.35 * (i / positionHistory.length);
      ctx.fillStyle = "rgba(88,166,255," + alpha.toFixed(2) + ")";
      ctx.fillRect(sx - 1, sy - 1, 2, 2);
    }
  }

  if (state.lidar && state.lidar.length > 0) {
    const pos = state.position;
    for (const p of state.lidar) {
      const rad = p.angle * Math.PI / 180;
      const wx = pos.x + p.distance * Math.sin(rad);
      const wy = pos.y + p.distance * Math.cos(rad);
      const sx = pad + wx * scale;
      const sy = H - pad - wy * scale;
      if (sx >= pad && sx <= W - pad && sy >= pad && sy <= H - pad) {
        ctx.fillStyle = p.distance < 0.5 ? "rgba(248,81,73,0.8)" : "rgba(88,166,255,0.2)";
        ctx.fillRect(sx - 1, sy - 1, 2, 2);
      }
    }
  }

  if (waypoints.length > 0) {
    waypoints.forEach((wp, i) => {
      const wx = pad + wp.x * scale;
      const wy = H - pad - wp.y * scale;
      ctx.beginPath(); ctx.arc(wx, wy, 5, 0, Math.PI * 2);
      ctx.fillStyle = "#d29922"; ctx.fill();
      ctx.strokeStyle = "rgba(210,153,34,0.3)"; ctx.lineWidth = 1; ctx.stroke();
      ctx.fillStyle = "#d29922"; ctx.font = "bold 10px monospace"; ctx.textAlign = "left";
      ctx.fillText("WP" + (i + 1), wx + 8, wy + 4);
      if (i > 0) {
        const prev = waypoints[i - 1];
        const px2 = pad + prev.x * scale;
        const py2 = H - pad - prev.y * scale;
        ctx.strokeStyle = "rgba(210,153,34,0.2)"; ctx.setLineDash([4, 4]); ctx.lineWidth = 1;
        ctx.beginPath(); ctx.moveTo(px2, py2); ctx.lineTo(wx, wy); ctx.stroke(); ctx.setLineDash([]);
      }
    });
  }

  const ox = pad, oy = H - pad;
  ctx.fillStyle = "#3a4560"; ctx.beginPath(); ctx.arc(ox, oy, 3, 0, Math.PI * 2); ctx.fill();
  ctx.fillStyle = "#3a4560"; ctx.font = "9px monospace"; ctx.textAlign = "left"; ctx.fillText("O", ox + 4, oy + 3);

  const p = state.position;
  const dx = pad + p.x * scale;
  const dy = H - pad - p.y * scale;
  const heading = state.status?.heading || 0;
  const hRad = heading * Math.PI / 180;

  ctx.save(); ctx.translate(dx, dy); ctx.rotate(-hRad + Math.PI / 2);
  ctx.beginPath(); ctx.moveTo(0, -10); ctx.lineTo(-6, 8); ctx.lineTo(6, 8); ctx.closePath();
  ctx.fillStyle = "#58a6ff"; ctx.fill();
  ctx.strokeStyle = "rgba(88,166,255,0.5)"; ctx.lineWidth = 1; ctx.stroke();
  ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(0, -18);
  ctx.strokeStyle = "rgba(88,166,255,0.3)"; ctx.lineWidth = 1; ctx.setLineDash([2, 2]); ctx.stroke(); ctx.setLineDash([]);
  ctx.restore();

  if (state.target) {
    const tx = pad + state.target.x * scale;
    const ty = H - pad - state.target.y * scale;
    ctx.strokeStyle = "rgba(248,81,73,0.8)"; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(tx, ty, 8, 0, Math.PI * 2); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(tx - 4, ty); ctx.lineTo(tx + 4, ty);
    ctx.moveTo(tx, ty - 4); ctx.lineTo(tx, ty + 4);
    ctx.strokeStyle = "rgba(248,81,73,0.6)"; ctx.lineWidth = 1.5; ctx.stroke();
  }
}

/* ── LiDAR Polar ────────────────────────────────────────────── */
function drawLidar() {
  const canvas = document.getElementById("lidar-canvas");
  const ctx = canvas.getContext("2d");
  const W = canvas.width, H = canvas.height;
  const cx = W / 2, cy = H / 2;
  const maxRange = 8;
  const radius = Math.min(W, H) / 2 - 20;
  ctx.clearRect(0, 0, W, H);

  for (let r = 1; r <= 4; r++) {
    const rr = (r / 4) * radius;
    ctx.beginPath(); ctx.arc(cx, cy, rr, 0, Math.PI * 2);
    ctx.strokeStyle = "#1a2332"; ctx.lineWidth = 1; ctx.stroke();
    ctx.fillStyle = "#3a4560"; ctx.font = "9px monospace"; ctx.textAlign = "right";
    ctx.fillText((r * 2) + "m", cx + rr + 4, cy + 3);
  }
  ctx.strokeStyle = "#1a2332"; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(cx - radius, cy); ctx.lineTo(cx + radius, cy); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(cx, cy - radius); ctx.lineTo(cx, cy + radius); ctx.stroke();

  for (let a = 0; a < 360; a += 30) {
    const rad = a * Math.PI / 180;
    const x1 = cx + (radius - 10) * Math.cos(rad), y1 = cy + (radius - 10) * Math.sin(rad);
    const x2 = cx + radius * Math.cos(rad), y2 = cy + radius * Math.sin(rad);
    ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2);
    ctx.strokeStyle = "#1a2332"; ctx.lineWidth = 1; ctx.stroke();
  }

  if (state.lidar && state.lidar.length > 0) {
    let closeCount = 0;
    for (const p of state.lidar) {
      const rad = p.angle * Math.PI / 180;
      const r = (p.distance / maxRange) * radius;
      const px = cx + r * Math.sin(rad), py = cy - r * Math.cos(rad);
      if (px < 0 || px > W || py < 0 || py > H) continue;
      if (p.distance < 0.5) closeCount++;
      ctx.fillStyle = p.distance < 0.5 ? "rgba(248,81,73,0.9)" : "rgba(88,166,255,0.35)";
      ctx.fillRect(px - 1, py - 1, 2, 2);
    }
    document.getElementById("lidar-count").textContent = state.lidar.length + " pts" + (closeCount > 0 ? " (" + closeCount + " close)" : "");
  }
  ctx.beginPath(); ctx.arc(cx, cy, 4, 0, Math.PI * 2); ctx.fillStyle = "#58a6ff"; ctx.fill();
}

/* ── Commands (with confirmation) ───────────────────────────── */
async function doCommand(action, confirmMsg, apiPath, apiBody) {
  try {
    if (confirmMsg) {
      confirmAction("Confirm " + action, confirmMsg, async () => {
        await api("POST", apiPath, apiBody);
        toast("success", action + " sent");
        fetchLog();
      });
    } else {
      await api("POST", apiPath, apiBody);
      toast("success", action + " sent");
      fetchLog();
    }
  } catch (e) {
    toast("error", action + " failed: " + e.message);
    fetchLog();
  }
}

/* ── Button Bindings ────────────────────────────────────────── */
document.getElementById("btn-arm").addEventListener("click", () =>
  doCommand("ARM", "Arm motors? Ensure safe area.", "/api/arm"));
document.getElementById("btn-disarm").addEventListener("click", () =>
  doCommand("DISARM", "Disarm motors?", "/api/disarm"));
document.getElementById("btn-takeoff").addEventListener("click", () => {
  const alt = parseFloat(document.getElementById("takeoff-alt").value) || 5;
  doCommand("TAKEOFF", "Takeoff to " + alt + "m?", "/api/takeoff", { altitude: alt });
});
document.getElementById("btn-land").addEventListener("click", () =>
  doCommand("LAND", "Land now?", "/api/land"));
document.getElementById("btn-guided").addEventListener("click", () =>
  doCommand("GUIDED", null, "/api/set_mode", { mode: "GUIDED" }));
document.getElementById("btn-stabilize").addEventListener("click", () =>
  doCommand("STABILIZE", null, "/api/set_mode", { mode: "STABILIZE" }));
document.getElementById("btn-loiter").addEventListener("click", () =>
  doCommand("LOITER", null, "/api/set_mode", { mode: "LOITER" }));

document.getElementById("btn-set-wp").addEventListener("click", async () => {
  try {
    const wps = JSON.parse(document.getElementById("wp-input").value);
    if (Array.isArray(wps)) {
      await api("POST", "/api/waypoints", { waypoints: wps });
      waypoints = wps;
      toast("success", wps.length + " waypoints set");
      drawMap();
      fetchLog();
    }
  } catch (e) { toast("error", "Invalid JSON: " + e.message); }
});

document.getElementById("btn-clear-log").addEventListener("click", () => {
  document.getElementById("command-log").innerHTML = '<div class="log-empty">No commands yet</div>';
});

/* ── Tab Navigation ─────────────────────────────────────────── */
document.querySelectorAll(".sidebar-btn").forEach((btn) => {
  btn.addEventListener("click", () => {
    document.querySelectorAll(".sidebar-btn").forEach((b) => b.classList.remove("active"));
    btn.classList.add("active");
    document.querySelectorAll(".tab-content").forEach((t) => t.classList.remove("active"));
    document.getElementById("tab-" + btn.dataset.tab).classList.add("active");
  });
});

/* ── Polling ────────────────────────────────────────────────── */
setInterval(fetchState, 1000);
setInterval(fetchStatus, 2000);
setInterval(fetchLog, 3000);
fetchStatus();
fetchLog();
