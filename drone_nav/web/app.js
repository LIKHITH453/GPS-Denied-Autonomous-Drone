const socket = io({ transports: ["websocket"] });

let state = {
    position: { x: 0, y: 0, z: 0 },
    target: null,
    battery: { voltage: 0, current: 0, remaining: 0 },
    uwb: null,
    lidar: [],
    status: null,
    connected: false,
};
let waypoints = [];
let lastStateTime = 0;
let telemRate = 0;

// Socket events
socket.on("connect", () => {
    document.getElementById("connection-status").textContent = "Connected";
    document.getElementById("connection-status").className = "connected";
});
socket.on("disconnect", () => {
    document.getElementById("connection-status").textContent = "Disconnected";
    document.getElementById("connection-status").className = "";
});
let drawPending = false;

socket.on("state", (data) => {
    const now = performance.now();
    if (lastStateTime > 0) {
        telemRate = Math.round(1000 / (now - lastStateTime));
    }
    lastStateTime = now;
    state = data;
    if (!drawPending) {
        drawPending = true;
        requestAnimationFrame(() => { drawPending = false; updateUI(); });
    }
});

// API helper
async function fetchAPI(url, method = "GET", body = null) {
    const opts = { method, headers: { "Content-Type": "application/json" } };
    if (body) opts.body = JSON.stringify(body);
    try {
        const resp = await fetch(url, opts);
        return await resp.json();
    } catch (e) {
        console.error(e);
        return null;
    }
}

async function fetchState() {
    const data = await fetchAPI("/api/state");
    if (data) { state = data; updateUI(); }
}
async function fetchStatus() {
    const data = await fetchAPI("/api/status");
    if (data) state.status = data;
}

// Main update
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

// Flight mode
function updateFlightMode() {
    const mode = state.status?.flight_mode || "--";
    const el = document.getElementById("flight-mode");
    el.textContent = mode;
    if (mode === "GUIDED") el.style.borderColor = "#58a6ff66";
    else if (mode === "STABILIZE") el.style.borderColor = "#d2992266";
    else if (mode === "LOITER") el.style.borderColor = "#3fb95066";
    else el.style.borderColor = "#30363d";
}

// Battery
function updateBattery() {
    const b = state.battery;
    const pct = Math.min(100, Math.max(0, b.remaining || 0));
    const fill = document.getElementById("battery-fill");
    fill.style.width = pct + "%";
    if (pct > 50) fill.style.background = "#3fb950";
    else if (pct > 20) fill.style.background = "#d29922";
    else fill.style.background = "#f85149";
    document.getElementById("battery-text").textContent = pct + "%";
    document.getElementById("battery-voltage").textContent = (b.voltage || 0).toFixed(1) + " V";
    document.getElementById("battery-current").textContent = (b.current || 0).toFixed(1) + " A running";
}

// Position
function updatePosition() {
    const p = state.position;
    document.getElementById("pos-x").textContent = (p.x || 0).toFixed(2);
    document.getElementById("pos-y").textContent = (p.y || 0).toFixed(2);
    document.getElementById("pos-z").textContent = (p.z || 0).toFixed(2);
    document.getElementById("pos-heading").textContent = state.status?.heading !== undefined ? Math.round(state.status.heading) : 0;
    document.getElementById("map-coords").textContent = `${(p.x || 0).toFixed(1)}, ${(p.y || 0).toFixed(1)}`;
}

// Sensors
function updateSensors() {
    if (!state.status) return;
    const setSensor = (id, ok) => {
        const dot = document.querySelector(`#${id} .status-dot`);
        if (dot) dot.className = "status-dot " + (ok ? "on" : "off");
    };
    setSensor("sensor-pixhawk", state.status.pixhawk);
    setSensor("sensor-lidar", state.status.lidar);
    setSensor("sensor-uwb", state.status.uwb);
    setSensor("sensor-opticalflow", state.status.opticalflow);
}

// Mission
function updateMission() {
    if (!state.status?.mission) return;
    const m = state.status.mission;
    document.getElementById("mission-wp").textContent = `${m.current_index ?? 0} / ${m.total ?? 0}`;
    const pct = m.total > 0 ? ((m.current_index ?? 0) / m.total) * 100 : 0;
    document.getElementById("mission-progress-fill").style.width = pct + "%";
    const statusEl = document.getElementById("mission-status");
    if (m.complete) {
        statusEl.textContent = "Complete";
        statusEl.className = "status-complete";
    } else if (m.active) {
        statusEl.textContent = "In Progress";
        statusEl.className = "status-active";
    } else {
        statusEl.textContent = "Idle";
        statusEl.className = "status-idle";
    }
}

// Draw 2D map
function drawMap() {
    const canvas = document.getElementById("map-canvas");
    const ctx = canvas.getContext("2d");
    const W = canvas.width, H = canvas.height;
    const pad = 30;
    const mapSize = 100;
    const scale = (W - 2 * pad) / mapSize;

    ctx.clearRect(0, 0, W, H);

    // Grid
    ctx.strokeStyle = "#21262d";
    ctx.lineWidth = 1;
    for (let i = 0; i <= mapSize; i += 10) {
        const pos = pad + i * scale;
        ctx.beginPath();
        ctx.moveTo(pos, pad);
        ctx.lineTo(pos, H - pad);
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(pad, pos);
        ctx.lineTo(W - pad, pos);
        ctx.stroke();
    }

    // Axis labels
    ctx.fillStyle = "#484f58";
    ctx.font = "10px monospace";
    ctx.textAlign = "center";
    for (let i = 0; i <= mapSize; i += 10) {
        const pos = pad + i * scale;
        ctx.fillText(i, pos, H - pad + 14);
    }
    ctx.textAlign = "right";
    for (let i = 0; i <= mapSize; i += 10) {
        const pos = pad + (mapSize - i) * scale;
        ctx.fillText(i, pad - 6, pos + 4);
    }

    // LiDAR points on map
    if (state.lidar && state.lidar.length > 0) {
        const pos = state.position;
        for (const p of state.lidar) {
            const rad = p.angle * Math.PI / 180;
            const wx = pos.x + p.distance * Math.sin(rad);
            const wy = pos.y + p.distance * Math.cos(rad);
            const sx = pad + wx * scale;
            const sy = H - pad - wy * scale;
            if (sx >= pad && sx <= W - pad && sy >= pad && sy <= H - pad) {
                ctx.fillStyle = p.distance < 0.5 ? "#f85149" : "#58a6ff44";
                ctx.fillRect(sx - 1, sy - 1, 2, 2);
            }
        }
    }

    // Waypoints
    if (waypoints.length > 0) {
        waypoints.forEach((wp, i) => {
            const wx = pad + wp.x * scale;
            const wy = H - pad - wp.y * scale;
            ctx.beginPath();
            ctx.arc(wx, wy, 5, 0, Math.PI * 2);
            ctx.fillStyle = "#d29922";
            ctx.fill();
            ctx.strokeStyle = "#d2992244";
            ctx.lineWidth = 1;
            ctx.stroke();
            ctx.fillStyle = "#d29922";
            ctx.font = "bold 10px monospace";
            ctx.textAlign = "left";
            ctx.fillText("WP" + (i + 1), wx + 8, wy + 4);
            if (i > 0) {
                const prev = waypoints[i - 1];
                const px2 = pad + prev.x * scale;
                const py2 = H - pad - prev.y * scale;
                ctx.strokeStyle = "#d2992233";
                ctx.setLineDash([4, 4]);
                ctx.lineWidth = 1;
                ctx.beginPath();
                ctx.moveTo(px2, py2);
                ctx.lineTo(wx, wy);
                ctx.stroke();
                ctx.setLineDash([]);
            }
        });
    }

    // Origin
    const ox = pad;
    const oy = H - pad;
    ctx.fillStyle = "#484f58";
    ctx.beginPath();
    ctx.arc(ox, oy, 3, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = "#484f58";
    ctx.font = "9px monospace";
    ctx.textAlign = "left";
    ctx.fillText("O", ox + 4, oy + 3);

    // Drone with heading
    const p = state.position;
    const dx = pad + p.x * scale;
    const dy = H - pad - p.y * scale;
    const heading = state.status?.heading || 0;
    const hRad = heading * Math.PI / 180;

    ctx.save();
    ctx.translate(dx, dy);
    ctx.rotate(-hRad + Math.PI / 2);

    ctx.beginPath();
    ctx.moveTo(0, -10);
    ctx.lineTo(-6, 8);
    ctx.lineTo(6, 8);
    ctx.closePath();
    ctx.fillStyle = "#58a6ff";
    ctx.fill();
    ctx.strokeStyle = "#58a6ff88";
    ctx.lineWidth = 1;
    ctx.stroke();

    // Heading line
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(0, -18);
    ctx.strokeStyle = "#58a6ff44";
    ctx.lineWidth = 1;
    ctx.setLineDash([2, 2]);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.restore();

    // Target
    if (state.target) {
        const tx = pad + state.target.x * scale;
        const ty = H - pad - state.target.y * scale;
        ctx.beginPath();
        ctx.arc(tx, ty, 8, 0, Math.PI * 2);
        ctx.strokeStyle = "#f85149";
        ctx.lineWidth = 2;
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(tx - 4, ty);
        ctx.lineTo(tx + 4, ty);
        ctx.moveTo(tx, ty - 4);
        ctx.lineTo(tx, ty + 4);
        ctx.strokeStyle = "#f85149";
        ctx.lineWidth = 1.5;
        ctx.stroke();
    }
}

// LiDAR polar plot
function drawLidar() {
    const canvas = document.getElementById("lidar-canvas");
    const ctx = canvas.getContext("2d");
    const W = canvas.width, H = canvas.height;
    const cx = W / 2, cy = H / 2;
    const maxRange = 8;
    const radius = Math.min(W, H) / 2 - 20;

    ctx.clearRect(0, 0, W, H);

    // Rings
    for (let r = 1; r <= 4; r++) {
        const ringR = (r / 4) * radius;
        ctx.beginPath();
        ctx.arc(cx, cy, ringR, 0, Math.PI * 2);
        ctx.strokeStyle = "#21262d";
        ctx.lineWidth = 1;
        ctx.stroke();
        ctx.fillStyle = "#484f58";
        ctx.font = "9px monospace";
        ctx.textAlign = "right";
        ctx.fillText((r * 2) + "m", cx + ringR + 4, cy + 3);
    }

    // Crosshairs
    ctx.strokeStyle = "#21262d";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(cx - radius, cy);
    ctx.lineTo(cx + radius, cy);
    ctx.moveTo(cx, cy - radius);
    ctx.lineTo(cx, cy + radius);
    ctx.stroke();

    // 30-degree markers
    for (let a = 0; a < 360; a += 30) {
        const rad = a * Math.PI / 180;
        const x1 = cx + (radius - 10) * Math.cos(rad);
        const y1 = cy + (radius - 10) * Math.sin(rad);
        const x2 = cx + radius * Math.cos(rad);
        const y2 = cy + radius * Math.sin(rad);
        ctx.beginPath();
        ctx.moveTo(x1, y1);
        ctx.lineTo(x2, y2);
        ctx.strokeStyle = "#21262d";
        ctx.lineWidth = 1;
        ctx.stroke();
    }

    // Scan points
    if (state.lidar && state.lidar.length > 0) {
        let closeCount = 0;
        for (const p of state.lidar) {
            const rad = p.angle * Math.PI / 180;
            const r = (p.distance / maxRange) * radius;
            const px = cx + r * Math.sin(rad);
            const py = cy - r * Math.cos(rad);
            if (px < 0 || px > W || py < 0 || py > H) continue;
            const isClose = p.distance < 0.5;
            if (isClose) closeCount++;
            ctx.fillStyle = isClose ? "#f85149" : "#58a6ff";
            ctx.globalAlpha = isClose ? 0.9 : 0.4;
            ctx.fillRect(px - 1, py - 1, 2, 2);
        }
        ctx.globalAlpha = 1;
        document.getElementById("lidar-count").textContent =
            state.lidar.length + " points" + (closeCount > 0 ? ` (${closeCount} close)` : "");
    }

    // Drone at center
    ctx.beginPath();
    ctx.arc(cx, cy, 4, 0, Math.PI * 2);
    ctx.fillStyle = "#58a6ff";
    ctx.fill();

    // Legend
    ctx.fillStyle = "#484f58";
    ctx.font = "9px monospace";
    ctx.textAlign = "left";
    ctx.fillText("● Obstacle", 10, H - 14);
    ctx.fillStyle = "#58a6ff44";
    ctx.fillText("● Free", 10, H - 28);
}

// Button events
document.getElementById("btn-arm").addEventListener("click", () => fetchAPI("/api/arm", "POST"));
document.getElementById("btn-disarm").addEventListener("click", () => fetchAPI("/api/disarm", "POST"));
document.getElementById("btn-takeoff").addEventListener("click", () => {
    const alt = parseFloat(document.getElementById("takeoff-alt").value) || 5;
    fetchAPI("/api/takeoff", "POST", { altitude: alt });
});
document.getElementById("btn-land").addEventListener("click", () => fetchAPI("/api/land", "POST"));
document.getElementById("btn-guided").addEventListener("click", () => fetchAPI("/api/set_mode", "POST", { mode: "GUIDED" }));
document.getElementById("btn-stabilize").addEventListener("click", () => fetchAPI("/api/set_mode", "POST", { mode: "STABILIZE" }));
document.getElementById("btn-loiter").addEventListener("click", () => fetchAPI("/api/set_mode", "POST", { mode: "LOITER" }));

document.getElementById("btn-set-wp").addEventListener("click", async () => {
    try {
        const wps = JSON.parse(document.getElementById("wp-input").value);
        if (Array.isArray(wps)) {
            await fetchAPI("/api/waypoints", "POST", { waypoints: wps });
            waypoints = wps;
            drawMap();
        }
    } catch (e) {
        alert("Invalid JSON: " + e.message);
    }
});

setInterval(fetchState, 1000);
setInterval(fetchStatus, 2000);
fetchStatus();
