/**
 * HEXADRIVE 1:1 Physical Digital Twin & Developer Simulator Frontend
 * Renders interactive 3D Stewart platform + 6 upper inductive homing sensors,
 * Schaltschrank (Pilz latching E-Stop, START, STOP), virtual MOZA cockpit deck,
 * 3-mode F1 telemetry generator, 4-stage kinematics inspector, E2E runner, and serial monitor.
 */
(function () {
  "use strict";

  const BASE_COORDS_CM = [
    [23.0, -38.7, 0.0],
    [45.0, 0.0, 0.0],
    [23.0, 38.7, 0.0],
    [-23.0, 38.7, 0.0],
    [-45.0, 0.0, 0.0],
    [-23.0, -38.7, 0.0],
  ];

  const PLATFORM_COORDS_CM = [
    [15.0, -56.8, 0.0],
    [54.5, 22.2, 0.0],
    [40.0, 34.7, 0.0],
    [-40.0, 34.7, 0.0],
    [-54.5, 22.2, 0.0],
    [-15.0, -56.8, 0.0],
  ];

  const ACTUATOR_LABELS = ["M1 HR", "M2 MR", "M3 VR", "M4 VL", "M5 ML", "M6 HL"];
  const IND_GPIOS = [33, 32, 35, 34, 39, 36];

  let rootContainer = null;
  let adminToken = "";
  let latestTwin = null;
  let activeWorkbenchTab = "twinSubGen";
  let wasdEnabled = false;

  let camYawDeg = 36;
  let camPitchDeg = 22;
  let camZoom = 1.0;
  let dragging3D = false;
  let dragLastX = 0;
  let dragLastY = 0;
  let showGhostWireframe = true;
  const oscHistory = [];
  const OSC_MAX_LEN = 80;

  let interactiveDraft = {
    speedKmh: 180,
    gear: 5,
    throttle: 0.65,
    brake: 0.0,
    steeringDeg: 0.0,
    gLong: 0.0,
    gLat: 0.0,
    gVert: 0.0,
    yawRate: 0.0,
  };

  let waveformDraft = {
    waveType: "sine",
    waveAxis: "rollDeg",
    waveFreqHz: 0.6,
    waveAmp: 0.75,
  };

  function el(id) {
    return document.getElementById(id);
  }

  function setText(id, val) {
    const node = el(id);
    if (node) node.textContent = String(val ?? "");
  }

  function formatLapMs(ms) {
    const val = Math.max(0, Math.round(Number(ms || 0)));
    if (val === 0) return "--:--.---";
    const mins = Math.floor(val / 60000);
    const secs = Math.floor((val % 60000) / 1000);
    const millis = val % 1000;
    return `${mins}:${String(secs).padStart(2, "0")}.${String(millis).padStart(3, "0")}`;
  }

  function escapeHtml(text) {
    return String(text || "").replace(/[&<>"']/g, (c) => ({
      "&": "&amp;",
      "<": "&lt;",
      ">": "&gt;",
      '"': "&quot;",
      "'": "&#39;",
    }[c]));
  }

  function showTwinToast(message) {
    if (!message) return;
    if (typeof window.showToast === "function") {
      window.showToast(message);
      return;
    }
    const toast = el("devSimToast") || el("app-toast");
    if (!toast) return;
    toast.textContent = message;
    toast.classList.add("show");
    setTimeout(() => toast.classList.remove("show"), 2600);
  }

  async function sendTwinAction(subAction, payload = {}) {
    const body = Object.assign({ subAction }, payload);
    let res;
    let data = {};
    try {
      res = await fetch("/api/dev-sim/action", {
        method: "POST",
        credentials: "same-origin",
        headers: {
          "Content-Type": "application/json",
          ...(adminToken ? { Authorization: `Bearer ${adminToken}` } : {}),
        },
        body: JSON.stringify(body),
      });
      data = await res.json().catch(() => ({}));
    } catch (netErr) {
      console.error("[HEXADRIVE Twin Network]", netErr);
      showTwinToast("Verbindung zu /api/dev-sim/action unterbrochen");
      return null;
    }

    if (!res.ok) {
      showTwinToast(data.detail || `Digital-Twin Fehler (HTTP ${res.status})`);
      return null;
    }
    if (data.message && !["set_interactive_telemetry", "set_waveform"].includes(subAction)) {
      showTwinToast(data.message);
    }

    try {
      if (data.twin) update(data.twin);
      if (data.state && typeof window.applyFullState === "function") {
        window.applyFullState(data.state);
      }
    } catch (uiErr) {
      console.error("[HEXADRIVE Twin Render]", uiErr);
      showTwinToast("UI-Anzeigefehler im Digital Twin (siehe Konsole)");
    }
    return data.twin || null;
  }

  function switchWorkbenchTab(tabId, btnEl) {
    activeWorkbenchTab = tabId;
    if (!rootContainer) return;
    rootContainer.querySelectorAll(".twin-wb-pane").forEach((p) => {
      p.classList.toggle("active", p.id === tabId);
    });
    rootContainer.querySelectorAll(".twin-wb-btn").forEach((b) => {
      b.classList.toggle("active", b === btnEl || b.dataset.pane === tabId);
    });
  }

  function setCameraPreset(preset) {
    if (preset === "iso") {
      camYawDeg = 36;
      camPitchDeg = 22;
      camZoom = 1.0;
    } else if (preset === "front") {
      camYawDeg = 0;
      camPitchDeg = 8;
      camZoom = 1.05;
    } else if (preset === "side") {
      camYawDeg = 90;
      camPitchDeg = 10;
      camZoom = 1.05;
    } else if (preset === "top") {
      camYawDeg = 0;
      camPitchDeg = 76;
      camZoom = 0.95;
    }
    if (latestTwin) drawPlatform3D(latestTwin);
  }

  function rotatePoint(pt, rollRad, pitchRad, yawRad) {
    const [x, y, z] = pt;
    const cy = Math.cos(rollRad), sy = Math.sin(rollRad);
    const x1 = x * cy + z * sy;
    const z1 = -x * sy + z * cy;
    const cx = Math.cos(pitchRad), sx = Math.sin(pitchRad);
    const y2 = y * cx - z1 * sx;
    const z2 = y * sx + z1 * cx;
    const cz = Math.cos(yawRad), sz = Math.sin(yawRad);
    return [x1 * cz - y2 * sz, x1 * sz + y2 * cz, z2];
  }

  function projectPt([x, y, z], yawDeg, pitchDeg, cx, cy, scale) {
    const ry = (yawDeg * Math.PI) / 180;
    const rx = (pitchDeg * Math.PI) / 180;
    const x1 = x * Math.cos(ry) - y * Math.sin(ry);
    const y1 = x * Math.sin(ry) + y * Math.cos(ry);
    const z2 = z * Math.cos(rx) - y1 * Math.sin(rx);
    const y2 = z * Math.sin(rx) + y1 * Math.cos(rx);
    const p = 1 + y2 * 0.0022;
    return [cx + (x1 * scale) / p, cy - (z2 * scale) / p];
  }

  function drawPoly(ctx, pts, fillStyle, strokeStyle, lineWidth) {
    ctx.beginPath();
    pts.forEach(([px, py], idx) => (idx === 0 ? ctx.moveTo(px, py) : ctx.lineTo(px, py)));
    ctx.closePath();
    if (fillStyle) {
      ctx.fillStyle = fillStyle;
      ctx.fill();
    }
    if (strokeStyle) {
      ctx.strokeStyle = strokeStyle;
      ctx.lineWidth = lineWidth || 1.6;
      ctx.stroke();
    }
  }

  function drawPlatform3D(twin) {
    const canvas = el("twinCanvas3d");
    if (!canvas) return;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;

    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const cssW = canvas.clientWidth || 720;
    const cssH = canvas.clientHeight || 400;
    if (canvas.width !== Math.round(cssW * dpr) || canvas.height !== Math.round(cssH * dpr)) {
      canvas.width = Math.round(cssW * dpr);
      canvas.height = Math.round(cssH * dpr);
    }

    ctx.save();
    ctx.scale(dpr, dpr);
    ctx.clearRect(0, 0, cssW, cssH);

    const esp = twin.esp || {};
    const pipe = twin.pipeline || {};
    const pose = pipe.stewartPose || {};
    const actAngles = esp.actAnglesRad || Array(6).fill(-0.78);
    const cmdAngles = esp.cmdAnglesRad || actAngles;
    const sensors = esp.sensorStates || Array(6).fill(false);
    const faults = esp.sensorFaults || Array(6).fill(false);

    const styles = getComputedStyle(document.documentElement);
    const brand = (styles.getPropertyValue("--color-brand") || styles.getPropertyValue("--accent-primary") || "#a855f7").trim();

    const cx = cssW * 0.5;
    const cy = cssH * 0.58;
    const scale = Math.min(cssW, cssH) * 0.0046 * camZoom;

    // Derive visual Z offset from average actuator angle relative to normal 0.10 rad
    const avgAct = actAngles.reduce((acc, v) => acc + Number(v || 0), 0) / 6.0;
    const armOffsetZ = (avgAct - 0.1) * 18.0;

    // 1. Floor Reference Grid
    ctx.strokeStyle = "rgba(148, 163, 184, 0.11)";
    ctx.lineWidth = 1;
    for (let g = -60; g <= 60; g += 20) {
      const a = projectPt([g, -60, -8], camYawDeg, camPitchDeg, cx, cy, scale);
      const b = projectPt([g, 60, -8], camYawDeg, camPitchDeg, cx, cy, scale);
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(b[0], b[1]);
      ctx.stroke();

      const c = projectPt([-60, g, -8], camYawDeg, camPitchDeg, cx, cy, scale);
      const d = projectPt([60, g, -8], camYawDeg, camPitchDeg, cx, cy, scale);
      ctx.beginPath();
      ctx.moveTo(c[0], c[1]);
      ctx.lineTo(d[0], d[1]);
      ctx.stroke();
    }

    // 2. Hexagonal Steel Base
    const baseProj = BASE_COORDS_CM.map((p) => projectPt(p, camYawDeg, camPitchDeg, cx, cy, scale));
    drawPoly(ctx, baseProj, "rgba(15, 23, 42, 0.55)", "rgba(148, 163, 184, 0.45)", 2);

    // 3. Upper Moving Platform (combining ESP32 actual elevation + pose tilt in state RUNNING)
    const isRunning = esp.stateId === 5 && !esp.eStopLatched;
    const surge = isRunning ? Number(pose.surgeCm || 0) : 0;
    const sway = isRunning ? Number(pose.swayCm || 0) : 0;
    const heave = (isRunning ? Number(pose.heaveCm || 0) : 0) + armOffsetZ;
    const rollRad = isRunning ? (Number(pose.rollDeg || 0) * Math.PI) / 180 : 0;
    const pitchRad = isRunning ? (Number(pose.pitchDeg || 0) * Math.PI) / 180 : 0;
    const yawRad = isRunning ? (Number(pose.yawDeg || 0) * Math.PI) / 180 : 0;

    // A/B Ghost Wireframe: Unfiltered raw cueing pose in dashed cyan
    if (showGhostWireframe && pipe.cueingFilter) {
      const rawR = (Number(pipe.cueingFilter.rawRollDeg || 0) * Math.PI) / 180;
      const rawP = (Number(pipe.cueingFilter.rawPitchDeg || 0) * Math.PI) / 180;
      const ghostPts = PLATFORM_COORDS_CM.map((p) => {
        const rg = rotatePoint(p, rawR, rawP, yawRad);
        return projectPt([rg[0] + sway, rg[1] + surge, rg[2] + 68.0 + heave], camYawDeg, camPitchDeg, cx, cy, scale);
      });
      ctx.save();
      ctx.setLineDash([5, 4]);
      drawPoly(ctx, ghostPts, "rgba(56, 189, 248, 0.05)", "rgba(56, 189, 248, 0.72)", 1.6);
      ctx.restore();
    }

    const topPts3D = PLATFORM_COORDS_CM.map((p) => {
      const r = rotatePoint(p, rollRad, pitchRad, yawRad);
      return [r[0] + sway, r[1] + surge, r[2] + 68.0 + heave];
    });
    const topProj = topPts3D.map((p) => projectPt(p, camYawDeg, camPitchDeg, cx, cy, scale));

    // 4. 6 Actuators: Motor Crank Arms + Upper Inductive Homing Sensors (IND 1-6) + Pushrods
    const indRad = Number(esp.indTriggerRad || 1.4835);
    for (let i = 0; i < 6; i++) {
      const basePt = BASE_COORDS_CM[i];
      const topPt = topPts3D[i];
      const betaDeg = 30.0 + i * 60.0 + (i % 2 === 0 ? 180.0 : 0.0);
      const betaRad = (betaDeg * Math.PI) / 180.0;
      const armLen = 28.0;

      const actAngle = Number(actAngles[i] || 0);
      const cmdAngle = Number(cmdAngles[i] || 0);

      // Physical actual crank arm tip
      const elbow3D = [
        basePt[0] + armLen * Math.cos(actAngle) * Math.cos(betaRad),
        basePt[1] + armLen * Math.cos(actAngle) * Math.sin(betaRad),
        basePt[2] + armLen * Math.sin(actAngle),
      ];
      // Ghost commanded crank arm tip
      const cmdElbow3D = [
        basePt[0] + armLen * Math.cos(cmdAngle) * Math.cos(betaRad),
        basePt[1] + armLen * Math.cos(cmdAngle) * Math.sin(betaRad),
        basePt[2] + armLen * Math.sin(cmdAngle),
      ];
      // Upper Inductive Sensor fixed bracket position at +85 deg
      const ind3D = [
        basePt[0] + (armLen + 2.5) * Math.cos(indRad) * Math.cos(betaRad),
        basePt[1] + (armLen + 2.5) * Math.cos(indRad) * Math.sin(betaRad),
        basePt[2] + (armLen + 2.5) * Math.sin(indRad),
      ];

      const bp = baseProj[i];
      const ep = projectPt(elbow3D, camYawDeg, camPitchDeg, cx, cy, scale);
      const cep = projectPt(cmdElbow3D, camYawDeg, camPitchDeg, cx, cy, scale);
      const ip = projectPt(ind3D, camYawDeg, camPitchDeg, cx, cy, scale);
      const tp = topProj[i];

      // Ghost Target Arm
      ctx.setLineDash([4, 4]);
      ctx.strokeStyle = "rgba(56, 189, 248, 0.35)";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(bp[0], bp[1]);
      ctx.lineTo(cep[0], cep[1]);
      ctx.stroke();
      ctx.setLineDash([]);

      // Crank Arm
      ctx.strokeStyle = esp.eStopLatched ? "#ef4444" : "#cbd5e1";
      ctx.lineWidth = 4.5;
      ctx.beginPath();
      ctx.moveTo(bp[0], bp[1]);
      ctx.lineTo(ep[0], ep[1]);
      ctx.stroke();

      // Pushrod to platform
      ctx.strokeStyle = esp.eStopLatched ? "rgba(239, 68, 68, 0.78)" : brand;
      ctx.lineWidth = 2.8;
      ctx.beginPath();
      ctx.moveTo(ep[0], ep[1]);
      ctx.lineTo(tp[0], tp[1]);
      ctx.stroke();

      // Upper Inductive Proximity Sensor Badge
      const sensorColor = faults[i] ? "#ef4444" : (sensors[i] ? "#22c55e" : (esp.stateId === 2 ? "#f59e0b" : "#475569"));
      ctx.beginPath();
      ctx.arc(ip[0], ip[1], sensors[i] ? 6.5 : 4.5, 0, Math.PI * 2);
      ctx.fillStyle = sensorColor;
      ctx.fill();
      if (sensors[i]) {
        ctx.beginPath();
        ctx.arc(ip[0], ip[1], 11, 0, Math.PI * 2);
        ctx.strokeStyle = "rgba(34, 197, 94, 0.6)";
        ctx.lineWidth = 1.6;
        ctx.stroke();
      }
      ctx.fillStyle = "rgba(241, 245, 249, 0.78)";
      ctx.font = "600 9px 'JetBrains Mono', monospace";
      ctx.fillText(`S${i + 1}`, ip[0] + 7, ip[1] + 3);

      // Motor node label
      ctx.beginPath();
      ctx.arc(bp[0], bp[1], 4.2, 0, Math.PI * 2);
      ctx.fillStyle = "#f8fafc";
      ctx.fill();
    }

    // 5. Upper Platform + Cockpit Orientation Marker
    const platBorder = esp.eStopLatched ? "#ef4444" : brand;
    drawPoly(ctx, topProj, "rgba(168, 85, 247, 0.14)", platBorder, 2.4);

    // Nose forward arrow on platform (+Y direction)
    const center3D = rotatePoint([0, 0, 0], rollRad, pitchRad, yawRad);
    const nose3D = rotatePoint([0, 32, 0], rollRad, pitchRad, yawRad);
    const cp = projectPt([center3D[0] + sway, center3D[1] + surge, center3D[2] + 68 + heave], camYawDeg, camPitchDeg, cx, cy, scale);
    const np = projectPt([nose3D[0] + sway, nose3D[1] + surge, nose3D[2] + 68 + heave], camYawDeg, camPitchDeg, cx, cy, scale);
    ctx.strokeStyle = "#f8fafc";
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    ctx.moveTo(cp[0], cp[1]);
    ctx.lineTo(np[0], np[1]);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(np[0], np[1], 4, 0, Math.PI * 2);
    ctx.fillStyle = "#38bdf8";
    ctx.fill();

    // Corner telemetry HUD overlay
    ctx.fillStyle = "rgba(248, 250, 252, 0.85)";
    ctx.font = "600 11px 'JetBrains Mono', monospace";
    ctx.fillText(`STATE ${esp.stateId ?? 8}: ${esp.stateName || "BASE"}`, 14, 22);
    ctx.fillStyle = "rgba(148, 163, 184, 0.9)";
    ctx.font = "500 11px 'JetBrains Mono', monospace";
    ctx.fillText(
      `ROLL ${Number(pose.rollDeg || 0).toFixed(1)}°  PITCH ${Number(pose.pitchDeg || 0).toFixed(1)}°  YAW ${Number(pose.yawDeg || 0).toFixed(1)}°  HEAVE ${Number(pose.heaveCm || 0).toFixed(1)}cm`,
      14,
      cssH - 14
    );
    ctx.restore();
  }

  function buildUiHtml(isStandalone) {
    const actuatorCards = ACTUATOR_LABELS.map((lbl, idx) => `
      <div class="twin-act-card" id="twinActCard${idx}">
        <div class="twin-act-head">
          <span class="font-mono" style="font-weight:700;">${lbl}</span>
          <span id="twinIndPill${idx}" class="twin-ind-pill">IND ${idx + 1}: OFF</span>
        </div>
        <div class="twin-act-vals font-mono">
          <span id="twinActDeg${idx}">Ist -44.7°</span>
          <span id="twinActMm${idx}">-264 mm</span>
        </div>
        <div class="twin-act-bar"><div id="twinActBar${idx}" class="twin-act-fill"></div></div>
        <div class="twin-act-foot">
          <span id="twinCmdRad${idx}" class="font-mono" style="font-size:0.7rem; color:var(--color-text-dim);">Soll +0.100</span>
          <button type="button" id="twinFaultBtn${idx}" class="btn-glass btn-sm twin-fault-btn"
            onclick="window.HexaDigitalTwin.sendTwinAction('sensor_fault', { motorIdx: ${idx} })">Fault</button>
        </div>
      </div>
    `).join("");

    const cabinetSensorMatrix = IND_GPIOS.map((gpio, idx) => `
      <div class="twin-cab-ind" id="twinCabInd${idx}">
        <span class="twin-led" id="twinCabLed${idx}"></span>
        <span class="font-mono">IND${idx + 1} · IO${gpio}</span>
        <button type="button" class="twin-cab-fault-tag" id="twinCabFaultBtn${idx}"
          onclick="window.HexaDigitalTwin.sendTwinAction('sensor_fault', { motorIdx: ${idx} })">OK</button>
      </div>
    `).join("");

    const tokenQuery = adminToken ? `?admin_token=${encodeURIComponent(adminToken)}` : "";
    return `
      <div class="twin-shell">
        <!-- TOP BAR: COUPLING, E2E RUNNER SHORTCUTS & RECORDER -->
        <div class="twin-topbar glass-card">
          <div class="twin-topbar-left">
            <span class="hero-kicker" style="margin:0;">1:1 PHYSICAL DIGITAL TWIN</span>
            <div class="twin-coupling-group" role="group" aria-label="System Kopplung">
              <button type="button" id="twinModeSandboxBtn" class="twin-seg-btn active"
                onclick="window.HexaDigitalTwin.sendTwinAction('set_coupling_mode', { mode: 'SANDBOX' })">
                Isolated Sandbox
              </button>
              <button type="button" id="twinModeBridgeBtn" class="twin-seg-btn"
                onclick="window.HexaDigitalTwin.sendTwinAction('set_coupling_mode', { mode: 'BRIDGE' })">
                Full System Bridge (Live)
              </button>
            </div>
            <span id="twinSessionPhaseBadge" class="badge font-mono">SESSION: IDLE</span>
          </div>
          <div class="twin-topbar-right">
            <button type="button" id="twinRecToggleBtn" class="btn-glass btn-sm"
              onclick="window.HexaDigitalTwin.sendTwinAction('recorder_toggle', {})">REC Start</button>
            <span id="twinRecCount" class="font-mono" style="font-size:0.78rem; color:var(--color-text-muted);">0 Samples</span>
            <a href="/api/dev-sim/export.csv${tokenQuery}" target="_blank" class="btn-glass btn-sm">CSV</a>
            <a href="/api/dev-sim/export.json${tokenQuery}" target="_blank" class="btn-glass btn-sm">JSON</a>
            ${isStandalone ? "" : '<a href="/dev-sim" target="_blank" class="btn-glass btn-accent btn-sm">Vollbild /dev-sim</a>'}
          </div>
        </div>

        <!-- MAIN WORKBENCH: 3D RIG + SCHALTSCHRANK + COCKPIT -->
        <div class="twin-main-grid">
          <!-- LEFT: 3D STEWART PLATFORM & 6 INDUCTIVE ACTUATOR READOUTS -->
          <div class="twin-stage-col">
            <div class="glass-card twin-3d-card">
              <div class="card-header" style="margin-bottom:0.6rem;">
                <div>
                  <h3 class="card-title">Stewart 6DoF Plattform + 6x Obere Induktiv-Sensoren</h3>
                  <span class="card-subtitle">Ziehen zum Drehen · Scroll zum Zoom · Gruene Punkte = Induktiv-Endanschlag (+85 deg)</span>
                </div>
                <div class="twin-cam-bar">
                  <button type="button" id="twinGhostWireBtn" class="btn-glass btn-accent btn-sm" onclick="window.HexaDigitalTwin.toggleGhostWireframe()">A/B Ghost</button>
                  <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.setCameraPreset('iso')">ISO</button>
                  <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.setCameraPreset('front')">Front</button>
                  <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.setCameraPreset('side')">Seite</button>
                  <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.setCameraPreset('top')">Oben</button>
                </div>
              </div>
              <canvas id="twinCanvas3d" class="twin-canvas-3d"></canvas>
              <div class="twin-act-grid">${actuatorCards}</div>
            </div>
          </div>

          <!-- RIGHT: PHYSICAL SCHALTSCHRANK & VIRTUAL MOZA COCKPIT -->
          <div class="twin-cabinet-col">
            <div class="glass-card twin-cabinet-card">
              <div class="card-header" style="margin-bottom:0.75rem;">
                <div>
                  <h3 class="card-title">Schaltschrank (Hardware 1:1)</h3>
                  <span id="twinEspStateBadge" class="card-subtitle font-mono">STATE 8 · EINSTIEG</span>
                </div>
                <div class="twin-status-leds">
                  <span class="twin-led-wrap"><span id="twinLedPower" class="twin-led on"></span><small class="font-mono">GPIO25</small></span>
                  <span class="twin-led-wrap"><span id="twinLedHomed" class="twin-led"></span><small id="twinHomedText" class="font-mono">UNHOMED</small></span>
                </div>
              </div>

              <!-- PILZ MUSHROOM E-STOP + START / STOP PUSHBUTTONS -->
              <div class="twin-cabinet-controls">
                <button type="button" id="twinPilzBtn" class="twin-pilz-estop"
                  onclick="window.HexaDigitalTwin.toggleEStop()" title="Klicken zum Einrasten / Entriegeln">
                  <span class="twin-pilz-collar">
                    <span class="twin-pilz-head">
                      <span id="twinPilzTitle" class="twin-pilz-title">NOT-AUS</span>
                      <span id="twinPilzSub" class="twin-pilz-sub font-mono">GPIO 21 · BEREIT</span>
                    </span>
                  </span>
                </button>

                <div class="twin-hw-buttons">
                  <button type="button" id="twinStartHwBtn" class="twin-push-btn twin-push-green"
                    onclick="window.HexaDigitalTwin.sendTwinAction('cabinet_start')">
                    <span>START</span>
                    <small class="font-mono">GPIO 23 · CSTARTX</small>
                  </button>
                  <button type="button" id="twinStopHwBtn" class="twin-push-btn twin-push-red"
                    onclick="window.HexaDigitalTwin.sendTwinAction('cabinet_stop')">
                    <span>STOP / PARK</span>
                    <small class="font-mono">GPIO 22 · CSTOPX</small>
                  </button>
                </div>
              </div>

              <!-- 6 UPPER INDUCTIVE SENSORS & FAULT SWITCHES -->
              <div style="margin-top:0.85rem;">
                <div style="display:flex; justify-content:space-between; align-items:center; margin-bottom:0.45rem;">
                  <span class="form-label" style="margin:0;">6x Induktiv-Sensoren (Homing oben)</span>
                  <div style="display:flex; gap:0.35rem;">
                    <button type="button" class="btn-glass btn-sm"
                      onclick="window.HexaDigitalTwin.sendTwinAction('sensor_trigger_all')">Alle Impuls</button>
                    <button type="button" id="twinComDropBtn" class="btn-glass btn-sm"
                      onclick="window.HexaDigitalTwin.sendTwinAction('com_drop_fault')">COM Drop</button>
                  </div>
                </div>
                <div class="twin-cab-ind-grid">${cabinetSensorMatrix}</div>
              </div>
            </div>

            <!-- VIRTUAL MOZA COCKPIT & OVERLAY INPUT DECK -->
            <div class="glass-card">
              <div class="card-header" style="margin-bottom:0.65rem;">
                <div>
                  <h3 class="card-title">Virtuelles Cockpit (MOZA &amp; Overlay)</h3>
                  <span id="twinCockpitMeta" class="card-subtitle font-mono">0 km/h · Gang 1 · FFB 70% (0.6 Nm)</span>
                </div>
                <span id="twinWheelAngleLbl" class="badge font-mono">0°</span>
              </div>

              <div class="twin-cockpit-row">
                <div class="twin-wheel-wrap">
                  <svg id="twinWheelSvg" class="twin-wheel-svg" viewBox="0 0 120 120">
                    <circle cx="60" cy="60" r="48" fill="none" stroke="rgba(148,163,184,0.35)" stroke-width="10" />
                    <path d="M22 60 A38 38 0 0 1 98 60" fill="none" stroke="var(--color-brand, #a855f7)" stroke-width="4" />
                    <rect x="56" y="8" width="8" height="10" rx="2" fill="#facc15" />
                    <line x1="20" y1="60" x2="100" y2="60" stroke="rgba(248,250,252,0.75)" stroke-width="7" stroke-linecap="round" />
                    <line x1="60" y1="60" x2="60" y2="102" stroke="rgba(248,250,252,0.75)" stroke-width="7" stroke-linecap="round" />
                    <circle cx="60" cy="60" r="13" fill="#0f172a" stroke="var(--color-brand, #a855f7)" stroke-width="2.5" />
                  </svg>
                </div>

                <div class="twin-pedals-wrap">
                  <div class="twin-ffb-bar-wrap">
                    <div class="twin-mini-head"><span>FFB Drehmoment</span><span id="twinFfbVal" class="font-mono">70%</span></div>
                    <div class="twin-mini-track"><div id="twinFfbFill" class="twin-mini-fill" style="width:70%;"></div></div>
                  </div>
                  <div class="twin-ffb-bar-wrap">
                    <div class="twin-mini-head"><span>Gas (Throttle)</span><span id="twinThrVal" class="font-mono">0%</span></div>
                    <div class="twin-mini-track"><div id="twinThrFill" class="twin-mini-fill ok" style="width:0%;"></div></div>
                  </div>
                  <div class="twin-ffb-bar-wrap">
                    <div class="twin-mini-head"><span>Bremse (Brake)</span><span id="twinBrkVal" class="font-mono">0%</span></div>
                    <div class="twin-mini-track"><div id="twinBrkFill" class="twin-mini-fill err" style="width:0%;"></div></div>
                  </div>
                </div>
              </div>

              <div class="twin-cockpit-buttons">
                <button type="button" class="btn-glass btn-sm"
                  onclick="window.HexaDigitalTwin.sendTwinAction('cockpit_button', { button: 'prev_preset' })">&lt; Paddle Links</button>
                <button type="button" class="btn-glass btn-sm"
                  onclick="window.HexaDigitalTwin.sendTwinAction('cockpit_button', { button: 'next_preset' })">Paddle Rechts &gt;</button>
                <button type="button" class="btn-glass btn-ok btn-sm"
                  onclick="window.HexaDigitalTwin.sendTwinAction('cockpit_button', { button: 'confirm' })">ENTER Overlay</button>
                <button type="button" class="btn-glass btn-danger btn-sm"
                  onclick="window.HexaDigitalTwin.sendTwinAction('cockpit_button', { button: 'abort_esc' })">ESC Abbruch</button>
              </div>
            </div>
          </div>
        </div>

        <!-- BOTTOM WORKBENCH: 3 SUB-TABS -->
        <div class="twin-workbench">
          <div class="subnav-bar" style="margin-bottom:0.85rem;">
            <button type="button" class="subnav-btn twin-wb-btn active" data-pane="twinSubGen"
              onclick="window.HexaDigitalTwin.switchWorkbenchTab('twinSubGen', this)">1. Telemetrie- &amp; Physik-Generator (3 Modi)</button>
            <button type="button" class="subnav-btn twin-wb-btn" data-pane="twinSubPipeline"
              onclick="window.HexaDigitalTwin.switchWorkbenchTab('twinSubPipeline', this)">2. 4-Stufen Kinematik-Pipeline</button>
            <button type="button" class="subnav-btn twin-wb-btn" data-pane="twinSubScenarios"
              onclick="window.HexaDigitalTwin.switchWorkbenchTab('twinSubScenarios', this)">3. Automatisierte E2E-Tests &amp; Serial-Monitor</button>
          </div>

          <!-- PANE 1: 3-MODE GENERATOR -->
          <div id="twinSubGen" class="twin-wb-pane active">
            <div class="glass-card">
              <div class="card-header">
                <div style="display:flex; gap:0.5rem; flex-wrap:wrap;">
                  <button type="button" id="genModeInteractive" class="btn-glass btn-sm btn-accent"
                    onclick="window.HexaDigitalTwin.setGeneratorMode('INTERACTIVE', true)">Modus 1: Interaktiv / WASD</button>
                  <button type="button" id="genModeAutopilot" class="btn-glass btn-sm"
                    onclick="window.HexaDigitalTwin.setGeneratorMode('AUTOPILOT', true)">Modus 2: Multi-Game Autopilot</button>
                  <button type="button" id="genModeWaveform" class="btn-glass btn-sm"
                    onclick="window.HexaDigitalTwin.setGeneratorMode('WAVEFORM', true)">Modus 3: Signal-Generator</button>
                  <button type="button" id="genModeReplay" class="btn-glass btn-sm"
                    onclick="window.HexaDigitalTwin.sendTwinAction('load_csv_replay', {})">Modus 4: CSV-Replay</button>
                </div>
                <div style="display:flex; gap:0.5rem; align-items:center; flex-wrap:wrap;">
                  <select id="twinGameProfileSel" class="glass-select" style="width:auto;"
                    onchange="window.HexaDigitalTwin.sendTwinAction('set_game_profile', { gameProfile: this.value })">
                    <option value="F1 24">F1 24</option>
                    <option value="Assetto Corsa Competizione">GT3 (ACC)</option>
                    <option value="EA Sports WRC">Rallye (WRC)</option>
                  </select>
                  <select id="twinReplaySpeedSel" class="glass-select" style="width:auto;"
                    onchange="window.HexaDigitalTwin.sendTwinAction('replay_control', { speed: parseFloat(this.value) })">
                    <option value="0.25">0.25x</option>
                    <option value="0.5">0.5x</option>
                    <option value="1" selected>1.0x</option>
                    <option value="2">2.0x</option>
                  </select>
                  <button type="button" id="twinGenPauseBtn" class="btn-glass btn-sm"
                    onclick="window.HexaDigitalTwin.toggleGeneratorActive()">Generator: PAUSE</button>
                  <button type="button" id="twinUdpDropBtn" class="btn-glass btn-sm"
                    onclick="window.HexaDigitalTwin.sendTwinAction('udp_drop_fault')">UDP-Abriss</button>
                </div>
              </div>

              <div class="twin-gen-grid">
                <div>
                  <div class="slider-row">
                    <span class="slider-label">G-Long (Brems/Gas)</span>
                    <input type="range" id="twinGLongSlider" class="glass-slider" min="-4.0" max="2.5" step="0.1" value="0"
                      oninput="window.HexaDigitalTwin.onInteractiveInput()" />
                    <span id="twinGLongVal" class="slider-val font-mono">0.0 G</span>
                  </div>
                  <div class="slider-row">
                    <span class="slider-label">G-Lat (Kurvenfahrt)</span>
                    <input type="range" id="twinGLatSlider" class="glass-slider" min="-4.0" max="4.0" step="0.1" value="0"
                      oninput="window.HexaDigitalTwin.onInteractiveInput()" />
                    <span id="twinGLatVal" class="slider-val font-mono">0.0 G</span>
                  </div>
                  <div class="slider-row">
                    <span class="slider-label">G-Vert (Bodenwelle)</span>
                    <input type="range" id="twinGVertSlider" class="glass-slider" min="-3.0" max="3.0" step="0.1" value="0"
                      oninput="window.HexaDigitalTwin.onInteractiveInput()" />
                    <span id="twinGVertVal" class="slider-val font-mono">0.0 G</span>
                  </div>
                  <div class="slider-row">
                    <span class="slider-label">Lenkwinkel [°]</span>
                    <input type="range" id="twinSteerSlider" class="glass-slider" min="-360" max="360" step="5" value="0"
                      oninput="window.HexaDigitalTwin.onInteractiveInput()" />
                    <span id="twinSteerVal" class="slider-val font-mono">0°</span>
                  </div>
                </div>

                <div>
                  <div class="form-label" style="margin-bottom:0.4rem;">Physik-Impulse (One-Shot) &amp; Tastatur</div>
                  <div style="display:flex; flex-wrap:wrap; gap:0.45rem; margin-bottom:0.85rem;">
                    <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.sendTwinAction('trigger_impulse', { impulseType: 'brake' })">Vollbremsung -3.4G</button>
                    <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.sendTwinAction('trigger_impulse', { impulseType: 'launch' })">Launch +1.8G</button>
                    <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.sendTwinAction('trigger_impulse', { impulseType: 'curb_left' })">Curb Links</button>
                    <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.sendTwinAction('trigger_impulse', { impulseType: 'curb_right' })">Curb Rechts</button>
                    <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.sendTwinAction('trigger_impulse', { impulseType: 'bump' })">Bodenwelle</button>
                    <button type="button" id="twinWasdBtn" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.toggleWasd()">WASD Steuern: AUS</button>
                  </div>

                  <div class="form-label" style="margin-bottom:0.4rem;">Autopilot &amp; Wellenform-Steuerung</div>
                  <div style="display:flex; flex-wrap:wrap; gap:0.45rem; align-items:center;">
                    <button type="button" class="btn-glass btn-ok btn-sm" onclick="window.HexaDigitalTwin.sendTwinAction('autopilot_event', { eventType: 'complete_lap' })">Runde beenden</button>
                    <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.sendTwinAction('autopilot_event', { eventType: 'invalidate_lap' })">Track-Limit!</button>
                    <select id="twinWaveType" class="glass-select" style="width:auto;" onchange="window.HexaDigitalTwin.onWaveformInput()">
                      <option value="sine">Sinus</option>
                      <option value="square">Sprung</option>
                      <option value="triangle">Dreieck</option>
                      <option value="pulse">Brems-Puls</option>
                    </select>
                    <select id="twinWaveAxis" class="glass-select" style="width:auto;" onchange="window.HexaDigitalTwin.onWaveformInput()">
                      <option value="rollDeg">Roll</option>
                      <option value="pitchDeg">Pitch</option>
                      <option value="heaveCm">Heave</option>
                      <option value="combined">Kombiniert</option>
                    </select>
                    <input type="range" id="twinWaveFreq" class="glass-slider" style="max-width:110px;" min="0.2" max="3.0" step="0.1" value="0.6" oninput="window.HexaDigitalTwin.onWaveformInput()" />
                    <span id="twinAutoLapMeta" class="font-mono" style="font-size:0.78rem; color:var(--color-text-muted);">Lap 1 · 0m</span>
                  </div>
                </div>
              </div>
            </div>
          </div>

          <!-- PANE 2: 4-STAGE KINEMATICS PIPELINE -->
          <div id="twinSubPipeline" class="twin-wb-pane">
            <div class="twin-pipeline-grid">
              <div class="glass-card twin-pipe-stage">
                <span class="badge font-mono">STUFE 1</span>
                <h4>Roh-Telemetrie (UDP)</h4>
                <div id="pipeStage1" class="twin-pipe-body font-mono">--</div>
              </div>
              <div class="glass-card twin-pipe-stage">
                <span class="badge font-mono">STUFE 2</span>
                <h4>Motion-Cueing &amp; EMA</h4>
                <div id="pipeStage2" class="twin-pipe-body font-mono">--</div>
              </div>
              <div class="glass-card twin-pipe-stage">
                <span class="badge font-mono">STUFE 3</span>
                <h4>Stewart 6DoF Pose</h4>
                <div id="pipeStage3" class="twin-pipe-body font-mono">--</div>
              </div>
              <div class="glass-card twin-pipe-stage">
                <span class="badge font-mono">STUFE 4</span>
                <h4>6x Stepper Ausgabe</h4>
                <div id="pipeStage4" class="twin-pipe-body font-mono">--</div>
              </div>
            </div>
            <div class="glass-card" style="margin-top:0.85rem;">
              <div class="card-header" style="margin-bottom:0.5rem;">
                <div>
                  <h4 class="card-title">Live 6-Kanal Oszilloskop (M1–M6 Ist-Winkel) &amp; Step-Loss Wächter</h4>
                  <span class="card-subtitle font-mono">Überwachung gegen 90°/s Firmware-Limit (1000 µs)</span>
                </div>
                <span id="twinStepLossBadge" class="badge font-mono">Auslastung: 0%</span>
              </div>
              <canvas id="twinOscilloscopeCanvas" style="width:100%; height:130px; display:block; background:rgba(7,10,18,0.55); border-radius:8px;"></canvas>
            </div>
          </div>

          <!-- PANE 3: E2E SCENARIO RUNNER & VIRTUAL SERIAL MONITOR -->
          <div id="twinSubScenarios" class="twin-wb-pane">
            <div class="twin-main-grid" style="grid-template-columns: 1fr 1fr;">
              <div class="glass-card">
                <div class="card-header">
                  <div>
                    <h3 class="card-title">Automatisierte E2E Testlaeufe</h3>
                    <span id="twinScenarioStatus" class="card-subtitle font-mono">Status: IDLE</span>
                  </div>
                  <button type="button" class="btn-glass btn-sm"
                    onclick="window.HexaDigitalTwin.sendTwinAction('run_scenario', { scenarioId: 'stop' })">Stop</button>
                </div>
                <div class="twin-scenario-btns">
                  <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.sendTwinAction('run_scenario', { scenarioId: 'homing_sensors' })">1. Homing &amp; Induktiv-Test</button>
                  <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.sendTwinAction('run_scenario', { scenarioId: 'estop_recovery' })">2. Pilz Not-Aus Recovery</button>
                  <button type="button" class="btn-glass btn-sm" onclick="window.HexaDigitalTwin.sendTwinAction('run_scenario', { scenarioId: 'kinematics_sweep' })">3. 6DoF Grenz-Sweep</button>
                  <button type="button" class="btn-glass btn-accent btn-sm" onclick="window.HexaDigitalTwin.sendTwinAction('run_scenario', { scenarioId: 'messe_e2e' })">4. Messe Komplett E2E</button>
                </div>
                <div id="twinScenarioLog" class="twin-log-box font-mono">Noch kein Testlauf gestartet.</div>
              </div>

              <div class="glass-card">
                <div class="card-header">
                  <h3 class="card-title">VirtualESP32 Serial Monitor (UART 115200)</h3>
                  <span id="twinLastStatBadge" class="badge font-mono">STAT: --</span>
                </div>
                <div id="twinSerialBox" class="twin-log-box font-mono">Warte auf serielle Aktivitaet...</div>
              </div>
            </div>
          </div>
        </div>
      </div>
    `;
  }

  function update(twinSnap) {
    if (!rootContainer || !twinSnap) return;
    latestTwin = twinSnap;

    const esp = twinSnap.esp || {};
    const gen = twinSnap.generator || {};
    const ap = gen.autopilot || {};
    const cockpit = twinSnap.cockpit || {};
    const pipe = twinSnap.pipeline || {};
    const scen = twinSnap.scenario || {};
    const rec = twinSnap.recorder || {};

    const bridgeBtn = el("twinModeBridgeBtn");
    const sandboxBtn = el("twinModeSandboxBtn");
    if (bridgeBtn) bridgeBtn.classList.toggle("active", twinSnap.couplingMode === "BRIDGE");
    if (sandboxBtn) sandboxBtn.classList.toggle("active", twinSnap.couplingMode !== "BRIDGE");
    setText("twinSessionPhaseBadge", `SESSION: ${twinSnap.sessionPhase || "IDLE"}`);

    setText("twinRecCount", `${rec.sampleCount || 0} Samples`);
    const recBtn = el("twinRecToggleBtn");
    if (recBtn) {
      recBtn.textContent = rec.active ? "REC Stoppen" : "REC Start";
      recBtn.classList.toggle("btn-danger", Boolean(rec.active));
    }

    setText("twinEspStateBadge", `STATE ${esp.stateId ?? 8} · ${esp.stateName || "--"}`);
    const ledPwr = el("twinLedPower");
    const ledHom = el("twinLedHomed");
    if (ledPwr) ledPwr.className = "twin-led " + (esp.statusLedOn ? "on" : "err");
    if (ledHom) ledHom.className = "twin-led " + (esp.isHomed ? "on" : (esp.eStopLatched ? "err" : "warn"));
    setText("twinHomedText", esp.isHomed ? "HOMED" : "UNHOMED");

    const pilzBtn = el("twinPilzBtn");
    if (pilzBtn) pilzBtn.classList.toggle("latched", Boolean(esp.eStopLatched));
    setText("twinPilzTitle", esp.eStopLatched ? "ENTRIEGELN ↻" : "NOT-AUS");
    setText("twinPilzSub", esp.eStopLatched ? "VERRIEGELT · STATE 9" : "GPIO 21 · BEREIT");

    const startBtn = el("twinStartHwBtn");
    const stopBtn = el("twinStopHwBtn");
    if (startBtn) startBtn.classList.toggle("lit", [1, 2, 3, 4, 5].includes(esp.stateId) && !esp.eStopLatched);
    if (stopBtn) stopBtn.classList.toggle("lit", [6, 7, 8].includes(esp.stateId) && !esp.eStopLatched);

    const comDrop = el("twinComDropBtn");
    if (comDrop) comDrop.classList.toggle("btn-danger", Boolean(esp.comDropFault));
    const udpDrop = el("twinUdpDropBtn");
    if (udpDrop) udpDrop.classList.toggle("btn-danger", Boolean(twinSnap.udpDropFault));

    const acts = esp.actuators || [];
    for (let i = 0; i < 6; i++) {
      const a = acts[i] || {};
      const pill = el(`twinIndPill${i}`);
      if (pill) {
        pill.textContent = a.indFault ? `IND ${i + 1}: FAULT` : (a.indTriggered ? `IND ${i + 1}: TOP ✓` : `IND ${i + 1}: OFF`);
        pill.className = "twin-ind-pill" + (a.indFault ? " fault" : (a.indTriggered ? " active" : ""));
      }
      setText(`twinActDeg${i}`, `Ist ${Number(a.actDeg || 0).toFixed(1)}°`);
      setText(`twinActMm${i}`, `${Math.round(Number(a.strokeMm || 0))} mm`);
      setText(`twinCmdRad${i}`, `Soll ${Number(a.cmdRad || 0) >= 0 ? "+" : ""}${Number(a.cmdRad || 0).toFixed(3)}`);

      const bar = el(`twinActBar${i}`);
      if (bar) {
        const pct = Math.max(0, Math.min(100, ((Number(a.actRad || 0) + 0.9) / 2.4) * 100));
        bar.style.width = `${pct.toFixed(1)}%`;
        bar.className = "twin-act-fill" + (a.nearLimit ? " warn" : "");
      }

      const fBtn = el(`twinFaultBtn${i}`);
      if (fBtn) fBtn.classList.toggle("btn-danger", Boolean(a.indFault));
      const cabLed = el(`twinCabLed${i}`);
      if (cabLed) cabLed.className = "twin-led " + (a.indFault ? "err" : (a.indTriggered ? "on" : ""));
      const cabFaultBtn = el(`twinCabFaultBtn${i}`);
      if (cabFaultBtn) {
        cabFaultBtn.textContent = a.indFault ? "FAULT" : "OK";
        cabFaultBtn.classList.toggle("fault", Boolean(a.indFault));
      }
    }

    // Virtual Cockpit
    const wheelSvg = el("twinWheelSvg");
    const steerDeg = Number(cockpit.steeringDeg || 0);
    if (wheelSvg) wheelSvg.style.transform = `rotate(${steerDeg}deg)`;
    setText("twinWheelAngleLbl", `${Math.round(steerDeg)}°`);
    setText("twinCockpitMeta", `${Math.round(cockpit.speedKmh || 0)} km/h · G${cockpit.gear || 1} · FFB ${cockpit.ffbPercent || 70}% (${Number(cockpit.ffbNm || 0).toFixed(2)} Nm)`);
    setText("twinFfbVal", `${cockpit.ffbPercent || 70}%`);
    setText("twinThrVal", `${Math.round((cockpit.throttle || 0) * 100)}%`);
    setText("twinBrkVal", `${Math.round((cockpit.brake || 0) * 100)}%`);
    if (el("twinFfbFill")) el("twinFfbFill").style.width = `${cockpit.ffbPercent || 70}%`;
    if (el("twinThrFill")) el("twinThrFill").style.width = `${Math.round((cockpit.throttle || 0) * 100)}%`;
    if (el("twinBrkFill")) el("twinBrkFill").style.width = `${Math.round((cockpit.brake || 0) * 100)}%`;

    // Generator buttons & metrics
    if (el("genModeInteractive")) el("genModeInteractive").classList.toggle("btn-accent", gen.mode === "INTERACTIVE");
    if (el("genModeAutopilot")) el("genModeAutopilot").classList.toggle("btn-accent", gen.mode === "AUTOPILOT");
    if (el("genModeWaveform")) el("genModeWaveform").classList.toggle("btn-accent", gen.mode === "WAVEFORM");
    const genPauseBtn = el("twinGenPauseBtn");
    if (genPauseBtn) {
      genPauseBtn.textContent = gen.active ? "Generator: AKTIV" : "Generator: PAUSE";
      genPauseBtn.classList.toggle("btn-ok", Boolean(gen.active));
    }
    setText("twinGLongVal", `${Number(gen.gLong || 0).toFixed(1)} G`);
    setText("twinGLatVal", `${Number(gen.gLat || 0).toFixed(1)} G`);
    setText("twinGVertVal", `${Number(gen.gVert || 0).toFixed(1)} G`);
    setText("twinAutoLapMeta", `Lap ${ap.lapNum || 1} · ${Math.round(ap.lapDistM || 0)}m · Best ${formatLapMs(ap.bestLapMs)}${ap.lapInvalid ? " [INV]" : ""}`);

    // Pipeline inspector stages
    const st1 = pipe.rawTelemetry || {};
    const st2 = pipe.cueingFilter || {};
    const st3 = pipe.stewartPose || {};
    const st4 = pipe.stepperOutput || {};
    const diag = pipe.stepperDiagnostics || {};
    setText("pipeStage1", `gLong: ${Number(st1.gLong || 0).toFixed(2)}G\ngLat : ${Number(st1.gLat || 0).toFixed(2)}G\ngVert: ${Number(st1.gVert || 0).toFixed(2)}G\nyaw  : ${Number(st1.yawRate || 0).toFixed(2)}r/s`);
    setText("pipeStage2", `Gain : ${st2.masterIntensity ?? 1.0}x\nAlpha: ${st2.smoothingAlpha ?? 0.45}\nPitch: ${Number(st2.rawPitchDeg || 0).toFixed(1)}°\nRoll : ${Number(st2.rawRollDeg || 0).toFixed(1)}°`);
    setText("pipeStage3", `Surge: ${Number(st3.surgeCm || 0).toFixed(1)}cm\nSway : ${Number(st3.swayCm || 0).toFixed(1)}cm\nHeave: ${Number(st3.heaveCm || 0).toFixed(1)}cm\nR/P/Y: ${Number(st3.rollDeg || 0).toFixed(1)}/${Number(st3.pitchDeg || 0).toFixed(1)}/${Number(st3.yawDeg || 0).toFixed(1)}°`);
    setText("pipeStage4", `Intv : ${st4.runningIntervalUs || 3200} us\nCMD  : ${(st4.cmdAnglesRad || []).map((v) => Number(v).toFixed(2)).join(",")}\nFrame: ${st4.packetAscii || ""}`);

    const lossBadge = el("twinStepLossBadge");
    if (lossBadge) {
      const util = Number(diag.utilizationPct || 0);
      lossBadge.textContent = diag.stepLossWarning
        ? `STEP-LOSS WARNUNG: ${util}% (${diag.curArmDegPerSec}/${diag.allowedDegPerSec} °/s)`
        : `Motor-Last: ${util}% (${diag.allowedDegPerSec || 28.1} °/s Cap)`;
      lossBadge.className = "badge font-mono " + (diag.stepLossWarning ? "badge-err" : "badge-ok");
    }
    if (Array.isArray(st4.cmdAnglesRad)) {
      oscHistory.push(st4.cmdAnglesRad.map((v) => Number(v || 0)));
      if (oscHistory.length > OSC_MAX_LEN) oscHistory.shift();
      drawOscilloscope();
    }

    // Scenarios & Serial Monitor
    setText("twinScenarioStatus", `Status: ${scen.status || "IDLE"}${scen.activeTitle ? " · " + scen.activeTitle : ""}`);
    const scenBox = el("twinScenarioLog");
    if (scenBox) {
      const logs = scen.logs || [];
      scenBox.innerHTML = logs.length
        ? logs.map((l) => `<div class="twin-log-line ${l.status === "PASS" ? "ok" : l.status === "FAIL" ? "err" : ""}">[${escapeHtml(l.time)}] [${l.status}] ${escapeHtml(l.text)}</div>`).join("")
        : "Noch kein Testlauf gestartet.";
    }
    setText("twinLastStatBadge", esp.lastStatusTx ? esp.lastStatusTx.slice(0, 26) + "…" : "STAT: --");
    const serBox = el("twinSerialBox");
    if (serBox) {
      const serLogs = esp.serialLogs || [];
      serBox.textContent = serLogs.length ? serLogs.join("\n") : "Warte auf serielle Aktivitaet...";
      serBox.scrollTop = serBox.scrollHeight;
    }

    drawPlatform3D(twinSnap);
  }

  function handleWasdKey(evt, pressed) {
    if (!wasdEnabled) return;
    const tag = (evt.target && evt.target.tagName) || "";
    if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT") return;
    const k = evt.key.toLowerCase();
    if (!["w", "a", "s", "d", "arrowup", "arrowdown", "arrowleft", "arrowright"].includes(k)) return;
    evt.preventDefault();

    if (pressed) {
      if (k === "w" || k === "arrowup") {
        interactiveDraft.gLong = 1.6;
        interactiveDraft.throttle = 1.0;
        interactiveDraft.brake = 0.0;
        interactiveDraft.speedKmh = Math.min(320, interactiveDraft.speedKmh + 12);
      } else if (k === "s" || k === "arrowdown") {
        interactiveDraft.gLong = -3.0;
        interactiveDraft.throttle = 0.0;
        interactiveDraft.brake = 1.0;
        interactiveDraft.speedKmh = Math.max(0, interactiveDraft.speedKmh - 20);
      } else if (k === "a" || k === "arrowleft") {
        interactiveDraft.gLat = -2.2;
        interactiveDraft.steeringDeg = -135;
      } else if (k === "d" || k === "arrowright") {
        interactiveDraft.gLat = 2.2;
        interactiveDraft.steeringDeg = 135;
      }
    } else {
      if (["w", "s", "arrowup", "arrowdown"].includes(k)) {
        interactiveDraft.gLong = 0.0;
        interactiveDraft.throttle = 0.0;
        interactiveDraft.brake = 0.0;
      }
      if (["a", "d", "arrowleft", "arrowright"].includes(k)) {
        interactiveDraft.gLat = 0.0;
        interactiveDraft.steeringDeg = 0;
      }
    }
    sendTwinAction("set_interactive_telemetry", Object.assign({ active: true }, interactiveDraft));
  }

  function mount(containerId, options = {}) {
    rootContainer = document.getElementById(containerId);
    if (!rootContainer) return;
    adminToken = options.adminToken || "";
    rootContainer.innerHTML = buildUiHtml(Boolean(options.standalone));

    const canvas = el("twinCanvas3d");
    if (canvas) {
      canvas.addEventListener("mousedown", (e) => {
        dragging3D = true;
        dragLastX = e.clientX;
        dragLastY = e.clientY;
      });
      window.addEventListener("mousemove", (e) => {
        if (!dragging3D) return;
        camYawDeg += (e.clientX - dragLastX) * 0.45;
        camPitchDeg = Math.max(-20, Math.min(82, camPitchDeg + (e.clientY - dragLastY) * 0.35));
        dragLastX = e.clientX;
        dragLastY = e.clientY;
        if (latestTwin) drawPlatform3D(latestTwin);
      });
      window.addEventListener("mouseup", () => {
        dragging3D = false;
      });
      canvas.addEventListener("wheel", (e) => {
        e.preventDefault();
        camZoom = Math.max(0.6, Math.min(1.8, camZoom - Math.sign(e.deltaY) * 0.08));
        if (latestTwin) drawPlatform3D(latestTwin);
      }, { passive: false });
    }

    window.addEventListener("keydown", (e) => handleWasdKey(e, true));
    window.addEventListener("keyup", (e) => handleWasdKey(e, false));
    if (latestTwin) update(latestTwin);
  }

  window.HexaDigitalTwin = {
    mount,
    update,
    sendTwinAction,
    switchWorkbenchTab,
    setCameraPreset,
    toggleEStop() {
      const latched = !(latestTwin && latestTwin.esp && latestTwin.esp.eStopLatched);
      return sendTwinAction("cabinet_estop", { latched });
    },
    setGeneratorMode(mode, active = true) {
      return sendTwinAction("set_generator_mode", { mode, active });
    },
    toggleGeneratorActive() {
      const cur = Boolean(latestTwin && latestTwin.generator && latestTwin.generator.active);
      return sendTwinAction("set_generator_mode", { active: !cur });
    },
    onInteractiveInput() {
      interactiveDraft.gLong = Number(el("twinGLongSlider")?.value || 0);
      interactiveDraft.gLat = Number(el("twinGLatSlider")?.value || 0);
      interactiveDraft.gVert = Number(el("twinGVertSlider")?.value || 0);
      interactiveDraft.steeringDeg = Number(el("twinSteerSlider")?.value || 0);
      interactiveDraft.throttle = interactiveDraft.gLong > 0 ? Math.min(1, interactiveDraft.gLong / 2.2) : 0;
      interactiveDraft.brake = interactiveDraft.gLong < 0 ? Math.min(1, Math.abs(interactiveDraft.gLong) / 3.5) : 0;
      interactiveDraft.speedKmh = Math.max(0, 120 + interactiveDraft.gLong * 45);
      setText("twinGLongVal", `${interactiveDraft.gLong.toFixed(1)} G`);
      setText("twinGLatVal", `${interactiveDraft.gLat.toFixed(1)} G`);
      setText("twinGVertVal", `${interactiveDraft.gVert.toFixed(1)} G`);
      setText("twinSteerVal", `${Math.round(interactiveDraft.steeringDeg)}°`);
      return sendTwinAction("set_interactive_telemetry", Object.assign({ active: true }, interactiveDraft));
    },
    onWaveformInput() {
      waveformDraft.waveType = el("twinWaveType")?.value || "sine";
      waveformDraft.waveAxis = el("twinWaveAxis")?.value || "rollDeg";
      waveformDraft.waveFreqHz = Number(el("twinWaveFreq")?.value || 0.6);
      return sendTwinAction("set_waveform", Object.assign({ active: true }, waveformDraft));
    },
    toggleWasd() {
      wasdEnabled = !wasdEnabled;
      const btn = el("twinWasdBtn");
      if (btn) {
        btn.textContent = wasdEnabled ? "WASD Steuern: AKTIV" : "WASD Steuern: AUS";
        btn.classList.toggle("btn-accent", wasdEnabled);
      }
    },
    toggleGhostWireframe() {
      showGhostWireframe = !showGhostWireframe;
      const btn = el("twinGhostWireBtn");
      if (btn) btn.classList.toggle("btn-accent", showGhostWireframe);
      if (latestTwin) drawPlatform3D(latestTwin);
    },
  };

  function drawOscilloscope() {
    const canvas = el("twinOscilloscopeCanvas");
    if (!canvas || !oscHistory.length) return;
    const ctx = canvas.getContext("2d");
    const rect = canvas.getBoundingClientRect();
    const w = Math.max(240, rect.width || 480);
    const h = 130;
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    ctx.clearRect(0, 0, w, h);
    const colors = ["#ef4444", "#38bdf8", "#10b981", "#f59e0b", "#a855f7", "#e2e8f0"];
    for (let ch = 0; ch < 6; ch++) {
      ctx.beginPath();
      ctx.strokeStyle = colors[ch];
      ctx.lineWidth = 1.6;
      oscHistory.forEach((sample, idx) => {
        const x = (idx / Math.max(1, OSC_MAX_LEN - 1)) * w;
        const val = Number(sample[ch] ?? 0.1);
        const norm = (val - (-0.9)) / 2.4;
        const y = h - 10 - Math.max(0, Math.min(1, norm)) * (h - 20);
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }
  }
})();
