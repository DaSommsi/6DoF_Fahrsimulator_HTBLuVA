/**
 * HEXADRIVE Premium Holo-Glass Desktop UI Controller
 * Connects to /ws/app (60 Hz telemetry) and /api/app/* with zero full-DOM re-renders.
 */

const ADMIN_TOKEN = document.body.dataset.adminToken || "";
const THEME_STORAGE_KEY = "hexadrive_desktop_theme";
const TAB_TITLES = {
  tabDashboard: "Dashboard & 3D Live",
  tabTuning: "6DoF SimTools Tuning",
  tabManual: "Manuell, Sinus & Motoren",
  tabQueue: "Messe-Queue & Stand-TV",
  tabSettings: "System Setup & ESP32",
};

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

const AXIS_TUNING_SPECS = [
  { key: "masterIntensity", label: "Master-Intensität", min: 0.0, max: 2.0, step: 0.05 },
  { key: "smoothingAlpha", label: "Glättung (Alpha)", min: 0.05, max: 1.0, step: 0.05 },
  { key: "pitchIntensity", dirKey: "pitchDirection", label: "Pitch (Nicken)", min: 0.0, max: 2.5, step: 0.05 },
  { key: "rollIntensity", dirKey: "rollDirection", label: "Roll (Wanken)", min: 0.0, max: 2.5, step: 0.05 },
  { key: "surgeIntensity", dirKey: "surgeDirection", label: "Surge (Längs)", min: 0.0, max: 2.5, step: 0.05 },
  { key: "swayIntensity", dirKey: "swayDirection", label: "Sway (Quer)", min: 0.0, max: 2.5, step: 0.05 },
  { key: "heaveIntensity", dirKey: "heaveDirection", label: "Heave (Vertikal)", min: 0.0, max: 2.5, step: 0.05 },
  { key: "yawIntensity", dirKey: "yawDirection", label: "Yaw (Gieren)", min: 0.0, max: 2.5, step: 0.05 },
];

const CUE_TUNING_SPECS = [
  { key: "brakePitchDegPerG", label: "Brems-Nicken (°/G)", min: 0.0, max: 25.0, step: 0.5 },
  { key: "accelPitchDegPerG", label: "Gas-Nicken (°/G)", min: 0.0, max: 25.0, step: 0.5 },
  { key: "longitudinalSurgeCmG", label: "Längsschub (cm/G)", min: 0.0, max: 12.0, step: 0.5 },
  { key: "brakeDiveHeaveCmPerG", label: "Brake-Dive (cm/G)", min: 0.0, max: 8.0, step: 0.2 },
  { key: "cornerRollDegPerG", label: "Kurven-Roll (°/G)", min: 0.0, max: 25.0, step: 0.5 },
  { key: "lateralSwayCmPerG", label: "Kurven-Sway (cm/G)", min: 0.0, max: 12.0, step: 0.5 },
  { key: "verticalHeaveCmPerG", label: "Bodenwellen (cm/G)", min: 0.0, max: 15.0, step: 0.5 },
  { key: "yawDegPerRadSec", label: "Gieren (°/rad/s)", min: 0.0, max: 20.0, step: 0.5 },
];

const MANUAL_POSE_SPECS = [
  { key: "surgeCm", label: "Surge [cm]", min: -9.0, max: 9.0, step: 0.5 },
  { key: "swayCm", label: "Sway [cm]", min: -9.0, max: 9.0, step: 0.5 },
  { key: "heaveCm", label: "Heave [cm]", min: -8.0, max: 8.0, step: 0.5 },
  { key: "rollDeg", label: "Roll [°]", min: -22.0, max: 22.0, step: 0.5 },
  { key: "pitchDeg", label: "Pitch [°]", min: -22.0, max: 22.0, step: 0.5 },
  { key: "yawDeg", label: "Yaw [°]", min: -22.0, max: 22.0, step: 0.5 },
];

let latestState = null;
let latestTelemetry = null;
let toastTimerId = null;
let wsSocket = null;
let camYawDeg = 38;
let camPitchDeg = 22;
let isDragging3D = false;
let lastMouseX = 0;
let lastMouseY = 0;
let manualPoseDraft = { surgeCm: 0, swayCm: 0, heaveCm: 0, rollDeg: 0, pitchDeg: 0, yawDeg: 0 };

/**
 * Displays a brief floating status notification without altering page layout.
 */
function showToast(msg) {
  if (!msg) return;
  const el = document.getElementById("app-toast");
  if (!el) return;
  el.textContent = msg;
  el.classList.add("show");
  if (toastTimerId) clearTimeout(toastTimerId);
  toastTimerId = setTimeout(() => el.classList.remove("show"), 2600);
}

/**
 * Switches the active CSS-variable theme class on document.body.
 */
function applyTheme(themeClass) {
  document.body.classList.remove("theme-oled", "theme-racing-red", "theme-moza");
  if (themeClass) document.body.classList.add(themeClass);
  localStorage.setItem(THEME_STORAGE_KEY, themeClass || "");
  document.querySelectorAll(".theme-swatch").forEach((btn) => {
    btn.classList.toggle("active", (btn.dataset.theme || "") === (themeClass || ""));
  });
}

/**
 * Switches visible main view panel and animates child sections with stagger.
 */
function switchTab(tabId) {
  document.querySelectorAll("#app-nav .nav-item[data-tab]").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.tab === tabId);
  });

  document.querySelectorAll(".view-panel").forEach((panel) => {
    const isTarget = panel.id === tabId;
    panel.classList.toggle("active", isTarget);
  });

  const titleEl = document.getElementById("hdrViewLabel");
  if (titleEl && TAB_TITLES[tabId]) {
    titleEl.textContent = TAB_TITLES[tabId];
  }
}

/**
 * Sends an authenticated JSON command to /api/app/action and applies returned state.
 */
async function sendAppAction(action, payload = {}) {
  try {
    const headers = { "Content-Type": "application/json" };
    if (ADMIN_TOKEN) headers["Authorization"] = `Bearer ${ADMIN_TOKEN}`;
    const res = await fetch("/api/app/action", {
      method: "POST",
      headers,
      body: JSON.stringify({ action, payload }),
    });
    const data = await res.json();
    if (!res.ok) {
      showToast(data.detail || "Aktion fehlgeschlagen");
      return null;
    }
    if (data.message) showToast(data.message);
    if (data.state) applyFullState(data.state);
    return data;
  } catch (_err) {
    showToast("Verbindungsfehler zum lokalen Server");
    return null;
  }
}

/**
 * Generates shared Dashboard motor bars, SimTools tuning sliders, manual pose rows, and single-motor controls once.
 */
function buildDynamicControls() {
  const motorList = document.getElementById("dashMotorsList");
  motorList.innerHTML = Array.from({ length: 6 }, (_, i) => `
    <div class="motor-row">
      <span class="font-mono" style="color:var(--color-text-muted); font-size:0.82rem;">M${i + 1}</span>
      <div class="motor-track"><div id="motorBar${i}" class="motor-fill"></div></div>
      <span id="motorVal${i}" class="font-mono" style="font-size:0.78rem; text-align:right;">+0.100 rad</span>
      <span id="sensorBadge${i}" class="sensor-pill font-mono">S${i + 1}</span>
    </div>
  `).join("");

  document.getElementById("tuningAxisRows").innerHTML = AXIS_TUNING_SPECS.map((s) => renderTuningSliderHtml(s, true)).join("");
  document.getElementById("tuningCueRows").innerHTML = CUE_TUNING_SPECS.map((s) => renderTuningSliderHtml(s, false)).join("");

  document.getElementById("manualPoseRows").innerHTML = MANUAL_POSE_SPECS.map((s) => `
    <div class="slider-row">
      <span class="slider-label">${s.label}</span>
      <input type="range" class="glass-slider" id="pose_${s.key}" min="${s.min}" max="${s.max}" step="${s.step}" value="0"
        oninput="onManualPoseInput('${s.key}', this.value)" />
      <span id="poseVal_${s.key}" class="slider-val font-mono">0.0</span>
    </div>
  `).join("");

  document.getElementById("singleMotorGrid").innerHTML = Array.from({ length: 6 }, (_, i) => `
    <div class="slider-row">
      <span class="slider-label font-mono">Motor ${i + 1}</span>
      <input type="range" class="glass-slider" id="sm_${i}" min="-0.90" max="1.50" step="0.02" value="0.10"
        oninput="onSingleMotorInput(${i}, this.value)" />
      <div class="slider-meta">
        <span id="smVal_${i}" class="slider-val font-mono">+0.10 rad</span>
        <button type="button" class="btn-glass btn-sm" onclick="onSingleMotorInput(${i}, 0.10)">0.1</button>
      </div>
    </div>
  `).join("");
}

/**
 * Renders one slider row template with optional direction inversion toggle.
 */
function renderTuningSliderHtml(spec, hasDir) {
  const dirHtml = hasDir && spec.dirKey
    ? `<input type="checkbox" id="dir_${spec.dirKey}" class="premium-toggle" title="Invertieren"
         onchange="sendAppAction('toggle_invert', { key: '${spec.dirKey}', inverted: this.checked })" />`
    : "";
  return `
    <div class="slider-row">
      <span class="slider-label">${spec.label}</span>
      <input type="range" class="glass-slider" id="tune_${spec.key}" min="${spec.min}" max="${spec.max}" step="${spec.step}" value="1"
        oninput="onTuningInput('${spec.key}', this.value)" />
      <div class="slider-meta">
        <span id="tuneVal_${spec.key}" class="slider-val font-mono">1.00</span>
        ${dirHtml}
      </div>
    </div>
  `;
}

/**
 * Streams live tuning slider changes immediately to the controller.
 */
function onTuningInput(key, rawVal) {
  const val = parseFloat(rawVal);
  const valEl = document.getElementById(`tuneVal_${key}`);
  if (valEl) valEl.textContent = val.toFixed(2);
  sendAppAction("update_tuning", { key, value: val });
}

/**
 * Updates manual pose draft and pushes inverse kinematics targets to ESP32.
 */
function onManualPoseInput(key, rawVal) {
  const val = parseFloat(rawVal);
  manualPoseDraft[key] = val;
  const valEl = document.getElementById(`poseVal_${key}`);
  if (valEl) valEl.textContent = val.toFixed(1);
  sendAppAction("set_manual_pose", manualPoseDraft);
}

/**
 * Updates single motor slider and sends updated 6-motor target array.
 */
function onSingleMotorInput(idx, rawVal) {
  const val = parseFloat(rawVal);
  const slider = document.getElementById(`sm_${idx}`);
  const valEl = document.getElementById(`smVal_${idx}`);
  if (slider && document.activeElement !== slider) slider.value = val;
  if (valEl) valEl.textContent = `${val >= 0 ? "+" : ""}${val.toFixed(2)} rad`;
  sendAppAction("set_single_motor", { motorIdx: idx, angleRad: val });
}

/**
 * Updates only lightweight telemetry DOM elements (font-mono nodes, bars, 3D canvas) at 30-60 Hz.
 */
function applyFastTelemetry(frame) {
  latestTelemetry = frame;
  const esp = frame.espState || {};
  const g = frame.gForces || {};
  const p = frame.pose || {};

  const comDot = document.getElementById("hdrComDot");
  const comText = document.getElementById("hdrComText");
  const estopLatched = Boolean(esp.eStopActive || esp.stateId === 9 || frame.sessionPhase === "EMERGENCY_STOP");

  if (comDot) {
    comDot.className = "pulse-dot" + (estopLatched ? " alarm" : esp.connected ? " online" : "");
  }
  if (comText) {
    comText.textContent = esp.connected ? `COM: ${esp.port}` : "COM: DRY-RUN";
  }

  document.getElementById("hdrEspState").textContent = `ESP32: ${esp.stateName || "WARTET"}`;
  document.getElementById("hdrUdpBadge").textContent = `UDP: ${Number(frame.udpRateHz || 0).toFixed(1)} Hz`;

  const navEstop = document.getElementById("navEstopBtn");
  const navEstopTip = document.getElementById("navEstopTip");
  if (navEstop) navEstop.classList.toggle("estop-latched", estopLatched);
  if (navEstopTip) navEstopTip.textContent = estopLatched ? "NOT-STOPP QUITT." : "NOT-STOPP AUSLÖSEN";

  const udpBtn = document.getElementById("dashUdpBtn");
  if (udpBtn) udpBtn.textContent = frame.udpRunning ? "Stoppen" : "Starten";

  document.getElementById("dashOverlayToggle").checked = Boolean(frame.overlayVisible);
  document.getElementById("dashMockToggle").checked = Boolean(frame.mockF1Running);
  document.getElementById("hdrMesseToggle").checked = Boolean(frame.messeMode);
  document.getElementById("hdrMesseLbl").textContent = frame.messeMode ? "MESSE" : "FREIZEIT";

  document.getElementById("valGLong").textContent = `${Number(g.long || 0) >= 0 ? "+" : ""}${Number(g.long || 0).toFixed(2)} G`;
  document.getElementById("valGLat").textContent = `${Number(g.lat || 0) >= 0 ? "+" : ""}${Number(g.lat || 0).toFixed(2)} G`;
  document.getElementById("valGVert").textContent = `${Number(g.vert || 0) >= 0 ? "+" : ""}${Number(g.vert || 0).toFixed(2)} G`;
  document.getElementById("valRotPose").textContent = `${Number(p.pitchDeg || 0).toFixed(1)} / ${Number(p.rollDeg || 0).toFixed(1)} / ${Number(p.yawDeg || 0).toFixed(1)}°`;
  document.getElementById("valTransPose").textContent = `${Number(p.surgeCm || 0).toFixed(1)} / ${Number(p.swayCm || 0).toFixed(1)} / ${Number(p.heaveCm || 0).toFixed(1)} cm`;
  document.getElementById("valSessionFfb").textContent = `${frame.wheelbaseFfb ?? 70}% · ${frame.sessionPhase || "IDLE"}`;
  document.getElementById("dashPacketStr").textContent = frame.lastPacketStr || "";

  const angles = frame.cmdAnglesRad || [0.1, 0.1, 0.1, 0.1, 0.1, 0.1];
  const sensors = frame.sensors || [false, false, false, false, false, false];
  for (let i = 0; i < 6; i++) {
    const rad = Number(angles[i] ?? 0.1);
    const pct = Math.max(0, Math.min(100, ((rad - (-0.9)) / (1.5 - (-0.9))) * 100));
    const bar = document.getElementById(`motorBar${i}`);
    const valEl = document.getElementById(`motorVal${i}`);
    const sensEl = document.getElementById(`sensorBadge${i}`);
    if (bar) bar.style.width = `${pct.toFixed(1)}%`;
    if (valEl) valEl.textContent = `${rad >= 0 ? "+" : ""}${rad.toFixed(3)} rad`;
    if (sensEl) sensEl.classList.toggle("homed", Boolean(sensors[i]));
  }

  const csvInfo = frame.csv || {};
  const dockCsv = document.getElementById("dockCsvBtn");
  const cfgCsvToggle = document.getElementById("cfgCsvToggle");
  const cfgCsvStatus = document.getElementById("cfgCsvStatus");
  if (dockCsv) dockCsv.classList.toggle("btn-accent", Boolean(csvInfo.active));
  if (cfgCsvToggle) cfgCsvToggle.checked = Boolean(csvInfo.active);
  if (cfgCsvStatus) cfgCsvStatus.textContent = csvInfo.active ? `AKTIV (${csvInfo.rows || 0})` : "Inaktiv";

  renderHexapod3D(p, angles);
}

/**
 * Hydrates presets, sliders, queue table, setup fields, and console logs cleanly.
 */
function applyFullState(state) {
  latestState = state;
  const studio = state.studio || {};
  const session = state.session || {};
  const pub = state.public || {};
  const settings = pub.settings || {};

  applyFastTelemetry({
    ...studio,
    sessionPhase: session.phase,
    messeMode: state.messeMode,
    overlayVisible: state.overlayVisible,
    mockF1Running: state.mockF1Running,
    wheelbaseFfb: session.wheelbaseFfbPercent,
  });

  syncSelectOptions("dashPresetSelect", studio.presetNames || [], studio.activePreset);
  syncSelectOptions("tuningPresetSelect", studio.presetNames || [], studio.activePreset);

  const tuning = studio.tuning || {};
  AXIS_TUNING_SPECS.forEach((spec) => {
    syncSliderValue(`tune_${spec.key}`, `tuneVal_${spec.key}`, tuning[spec.key], 2);
    if (spec.dirKey) {
      const chk = document.getElementById(`dir_${spec.dirKey}`);
      if (chk) chk.checked = Number(tuning[spec.dirKey] || 1) < 0;
    }
  });
  CUE_TUNING_SPECS.forEach((spec) => {
    syncSliderValue(`tune_${spec.key}`, `tuneVal_${spec.key}`, tuning[spec.key], 2);
  });

  const singleMotors = studio.singleMotorsRad || [0.1, 0.1, 0.1, 0.1, 0.1, 0.1];
  for (let i = 0; i < 6; i++) {
    const slider = document.getElementById(`sm_${i}`);
    const valEl = document.getElementById(`smVal_${i}`);
    const rad = Number(singleMotors[i] ?? 0.1);
    if (slider && document.activeElement !== slider) slider.value = rad;
    if (valEl) valEl.textContent = `${rad >= 0 ? "+" : ""}${rad.toFixed(2)} rad`;
  }

  const sine = studio.sine || {};
  const sineBtn = document.getElementById("sineToggleBtn");
  if (sineBtn) sineBtn.textContent = sine.active ? "Sinus STOPPEN" : "Sinus STARTEN";

  // Hardware & System Setup controls
  const hw = studio.hardware || {};
  const comOpts = (studio.comPorts || []).map((c) => c.port);
  if (hw.serialPort && !comOpts.includes(hw.serialPort)) comOpts.unshift(hw.serialPort);
  syncSelectOptions("cfgComSelect", comOpts, hw.serialPort);
  const baudSel = document.getElementById("cfgBaudSelect");
  if (baudSel && document.activeElement !== baudSel) baudSel.value = String(hw.baudRate || 115200);
  const autoRec = document.getElementById("cfgAutoReconnect");
  if (autoRec) autoRec.checked = Boolean(hw.autoReconnect);

  syncInputNumber("hwRunUs", hw.runningIntervalUs);
  syncInputNumber("hwTransUs", hw.transitIntervalUs);
  syncInputNumber("hwHomeUs", hw.homeIntervalUs);
  syncInputNumber("hwUdpPort", hw.f1UdpPort);
  syncInputNumber("hwNormRad", hw.normalPositionRad);
  syncInputNumber("hwBaseRad", hw.basePositionRad);

  const udpPortSpan = document.getElementById("dashUdpPort");
  if (udpPortSpan) udpPortSpan.textContent = String(hw.f1UdpPort || 4123);

  // Queue & Booth Automation
  const autoCycleChk = document.getElementById("queueAutoCycleToggle");
  if (autoCycleChk) autoCycleChk.checked = Boolean(session.autoCycleEnabled);
  document.querySelectorAll("#sessionStepper .step-node").forEach((node) => {
    node.classList.toggle("active", node.dataset.step === session.phase);
  });

  const rows = [];
  if (pub.activeDriver) rows.push(pub.activeDriver);
  (pub.calledDrivers || []).forEach((d) => rows.push(d));
  (pub.waitingQueue || []).forEach((d) => rows.push(d));
  document.getElementById("queueCountsBadge").textContent = `${(pub.waitingQueue || []).length} wartend · ${(pub.calledDrivers || []).length} aufgerufen`;
  document.getElementById("queueTableBody").innerHTML = rows.length
    ? rows.map((d) => `
        <tr>
          <td class="font-mono">#${d.ticketNumber}</td>
          <td>${escapeHtml(d.nickname)}</td>
          <td class="font-mono">${escapeHtml(d.status)}</td>
          <td>${escapeHtml(d.experiencePreset)}</td>
        </tr>
      `).join("")
    : '<tr><td colspan="4" style="color:var(--color-text-dim); text-align:center;">Warteschlange leer</td></tr>';

  const qrUrlEl = document.getElementById("appNgrokUrl");
  if (qrUrlEl && state.ngrokUrl) qrUrlEl.textContent = `${state.ngrokUrl.replace(/\/$/, "")}/checkin`;
  const onlineLink = document.getElementById("linkOnlineAdmin");
  if (onlineLink && state.localUrls?.admin) onlineLink.href = state.localUrls.admin;

  // HUD pods & Serial Console
  document.getElementById("hudPodBest").checked = settings.hudShowBestRecord !== false;
  document.getElementById("hudPodCenter").checked = settings.hudShowCenterTiming !== false;
  document.getElementById("hudPodHexa").checked = settings.hudShowHexaStatus !== false;
  document.getElementById("hudPodLeft").checked = settings.hudShowLeftSectorsG !== false;
  document.getElementById("hudPodRight").checked = settings.hudShowRightTelemetry !== false;
  document.getElementById("cfgLogTxToggle").checked = Boolean(studio.logPacketTx);

  const consoleEl = document.getElementById("serialConsoleBox");
  if (consoleEl && Array.isArray(studio.serialLogs)) {
    const prevAtBottom = consoleEl.scrollHeight - consoleEl.scrollTop <= consoleEl.clientHeight + 24;
    consoleEl.textContent = studio.serialLogs.length ? studio.serialLogs.join("\n") : "Keine Log-Einträge.";
    if (prevAtBottom) consoleEl.scrollTop = consoleEl.scrollHeight;
  }
}

function syncSelectOptions(selectId, values, current) {
  const sel = document.getElementById(selectId);
  if (!sel || document.activeElement === sel) return;
  const serialized = values.join("|");
  if (sel.dataset.opts !== serialized) {
    sel.dataset.opts = serialized;
    sel.innerHTML = values.map((v) => `<option value="${escapeHtml(v)}">${escapeHtml(v)}</option>`).join("");
  }
  if (current) sel.value = current;
}

function syncSliderValue(sliderId, valId, value, decimals) {
  if (value === undefined || value === null) return;
  const num = Number(value);
  const sEl = document.getElementById(sliderId);
  const vEl = document.getElementById(valId);
  if (sEl && document.activeElement !== sEl) sEl.value = num;
  if (vEl) vEl.textContent = num.toFixed(decimals);
}

function syncInputNumber(inputId, value) {
  const el = document.getElementById(inputId);
  if (el && value !== undefined && document.activeElement !== el) {
    el.value = value;
  }
}

function escapeHtml(txt) {
  return String(txt ?? "").replace(/[&<>"']/g, (ch) => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
  }[ch]));
}

/**
 * Triggers interactive actions from UI controls.
 */
function handleEstopButton() {
  const esp = latestTelemetry?.espState || {};
  const estopActive = Boolean(esp.eStopActive || esp.stateId === 9 || latestTelemetry?.sessionPhase === "EMERGENCY_STOP");
  sendAppAction(estopActive ? "clear_estop" : "trigger_estop");
}

function promptSaveNewPreset() {
  const name = window.prompt("Name für das neue 6DoF Tuning-Preset:");
  if (name && name.trim()) sendAppAction("save_new_preset", { name: name.trim() });
}

function deleteSelectedPreset() {
  const sel = document.getElementById("tuningPresetSelect");
  if (sel && sel.value) sendAppAction("delete_preset", { presetName: sel.value });
}

function toggleSineTest() {
  sendAppAction("toggle_sine", {
    axis: document.getElementById("sineAxisSelect").value,
    freqHz: parseFloat(document.getElementById("sineFreqInput").value || "0.8"),
    amp: parseFloat(document.getElementById("sineAmpInput").value || "4.0"),
  });
}

function connectConfiguredSerial() {
  sendAppAction("connect_serial", {
    port: document.getElementById("cfgComSelect").value,
    baudRate: parseInt(document.getElementById("cfgBaudSelect").value, 10),
  });
}

function applyEspHardwareLive() {
  sendAppAction("update_esp_hardware", {
    runningIntervalUs: parseInt(document.getElementById("hwRunUs").value, 10),
    transitIntervalUs: parseInt(document.getElementById("hwTransUs").value, 10),
    homeIntervalUs: parseInt(document.getElementById("hwHomeUs").value, 10),
    f1UdpPort: parseInt(document.getElementById("hwUdpPort").value, 10),
    normalPositionRad: parseFloat(document.getElementById("hwNormRad").value),
    basePositionRad: parseFloat(document.getElementById("hwBaseRad").value),
  });
}

function syncHudPods() {
  sendAppAction("update_hud_settings", {
    hudShowBestRecord: document.getElementById("hudPodBest").checked,
    hudShowCenterTiming: document.getElementById("hudPodCenter").checked,
    hudShowHexaStatus: document.getElementById("hudPodHexa").checked,
    hudShowLeftSectorsG: document.getElementById("hudPodLeft").checked,
    hudShowRightTelemetry: document.getElementById("hudPodRight").checked,
  });
}

function sendRawSerial() {
  const inp = document.getElementById("rawSerialInput");
  if (!inp || !inp.value.trim()) return;
  sendAppAction("send_raw_serial", { command: inp.value.trim() });
  inp.value = "";
}

function toggleKioskFullscreen() {
  if (!document.fullscreenElement) {
    document.documentElement.requestFullscreen().catch(() => showToast("Vollbild nicht erlaubt"));
  } else {
    document.exitFullscreen().catch(() => {});
  }
}

async function exportConfigFile() {
  const url = `/api/app/config.json?admin_token=${encodeURIComponent(ADMIN_TOKEN)}`;
  window.open(url, "_blank");
}

async function importConfigFile(input) {
  const file = input.files?.[0];
  if (!file) return;
  try {
    const json = JSON.parse(await file.text());
    const headers = { "Content-Type": "application/json" };
    if (ADMIN_TOKEN) headers["Authorization"] = `Bearer ${ADMIN_TOKEN}`;
    const res = await fetch("/api/app/config.json", { method: "POST", headers, body: JSON.stringify(json) });
    const data = await res.json();
    if (res.ok && data.state) {
      applyFullState(data.state);
      showToast("Konfiguration importiert");
    }
  } catch (_err) {
    showToast("Ungültige JSON-Datei");
  } finally {
    input.value = "";
  }
}

/**
 * Renders the 3D Stewart Platform wireframe and crank arms onto #hexapodCanvas.
 */
function renderHexapod3D(pose, anglesRad) {
  const canvas = document.getElementById("hexapodCanvas");
  if (!canvas) return;
  const ctx = canvas.getContext("2d");
  const w = canvas.width;
  const h = canvas.height;
  ctx.clearRect(0, 0, w, h);

  const brand = getComputedStyle(document.body).getPropertyValue("--color-brand").trim() || "#8b5cf6";
  const proj = (pt) => project3D(pt, camYawDeg, camPitchDeg, w * 0.5, h * 0.62, 2.35);

  const yaw = (Number(pose.yawDeg || 0) * Math.PI) / 180;
  const pitch = (Number(pose.pitchDeg || 0) * Math.PI) / 180;
  const roll = (Number(pose.rollDeg || 0) * Math.PI) / 180;
  const tx = Number(pose.swayCm || 0);
  const ty = Number(pose.surgeCm || 0);
  const tz = 70.0 + Number(pose.heaveCm || 0);

  const baseProj = BASE_COORDS_CM.map(proj);
  const topWorld = PLATFORM_COORDS_CM.map(([x, y, z]) => {
    const rPt = rotateEuler([x, y, z], roll, pitch, yaw);
    return [rPt[0] + tx, rPt[1] + ty, rPt[2] + tz];
  });
  const topProj = topWorld.map(proj);

  ctx.strokeStyle = "rgba(148, 163, 184, 0.35)";
  ctx.lineWidth = 1.5;
  drawPolygon(ctx, baseProj);

  ctx.strokeStyle = "rgba(255, 255, 255, 0.25)";
  for (let i = 0; i < 6; i++) {
    ctx.beginPath();
    ctx.moveTo(baseProj[i][0], baseProj[i][1]);
    ctx.lineTo(topProj[i][0], topProj[i][1]);
    ctx.stroke();
  }

  ctx.strokeStyle = brand;
  ctx.lineWidth = 2.4;
  ctx.shadowColor = brand;
  ctx.shadowBlur = 12;
  drawPolygon(ctx, topProj);
  ctx.shadowBlur = 0;

  topProj.forEach(([px, py], i) => {
    ctx.fillStyle = anglesRad[i] > 0.25 ? brand : "#f8fafc";
    ctx.beginPath();
    ctx.arc(px, py, 3.6, 0, Math.PI * 2);
    ctx.fill();
  });
}

function rotateEuler([x, y, z], rx, ry, rz) {
  const cy = Math.cos(ry), sy = Math.sin(ry);
  const x1 = x * cy + z * sy;
  const z1 = -x * sy + z * cy;
  const cx = Math.cos(rx), sx = Math.sin(rx);
  const y2 = y * cx - z1 * sx;
  const z2 = y * sx + z1 * cx;
  const cz = Math.cos(rz), sz = Math.sin(rz);
  return [x1 * cz - y2 * sz, x1 * sz + y2 * cz, z2];
}

function project3D([x, y, z], yawDeg, pitchDeg, cx, cy, scale) {
  const ry = (yawDeg * Math.PI) / 180;
  const rx = (pitchDeg * Math.PI) / 180;
  const x1 = x * Math.cos(ry) - y * Math.sin(ry);
  const y1 = x * Math.sin(ry) + y * Math.cos(ry);
  const z2 = z * Math.cos(rx) - y1 * Math.sin(rx);
  const y2 = z * Math.sin(rx) + y1 * Math.cos(rx);
  const perspective = 1 + y2 * 0.0022;
  return [cx + (x1 * scale) / perspective, cy - (z2 * scale) / perspective];
}

function drawPolygon(ctx, pts) {
  ctx.beginPath();
  pts.forEach(([px, py], idx) => (idx === 0 ? ctx.moveTo(px, py) : ctx.lineTo(px, py)));
  ctx.closePath();
  ctx.stroke();
}

/**
 * Connects high-rate /ws/app WebSocket with automatic reconnect on drop.
 */
function connectAppWebSocket() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const url = `${proto}://${location.host}/ws/app?admin_token=${encodeURIComponent(ADMIN_TOKEN)}`;
  wsSocket = new WebSocket(url);

  wsSocket.onmessage = (evt) => {
    try {
      const msg = JSON.parse(evt.data);
      if (msg.type === "app_state" && msg.data) {
        applyFullState(msg.data);
      } else if (msg.type === "app_telemetry" && msg.data) {
        requestAnimationFrame(() => applyFastTelemetry(msg.data));
      }
    } catch (_err) {
      // Ignore malformed frame safely
    }
  };

  wsSocket.onclose = () => {
    setTimeout(connectAppWebSocket, 1500);
  };
}

/**
 * Bootstraps initial theme, sidebar tabs, 3D orbit drag, and WebSocket telemetry.
 */
document.addEventListener("DOMContentLoaded", async () => {
  applyTheme(localStorage.getItem(THEME_STORAGE_KEY) || "");
  buildDynamicControls();

  document.querySelectorAll("#app-nav .nav-item[data-tab]").forEach((btn) => {
    btn.addEventListener("click", () => switchTab(btn.dataset.tab));
  });

  document.querySelectorAll(".theme-swatch").forEach((btn) => {
    btn.addEventListener("click", () => applyTheme(btn.dataset.theme || ""));
  });

  const canvas = document.getElementById("hexapodCanvas");
  if (canvas) {
    canvas.addEventListener("mousedown", (e) => {
      isDragging3D = true;
      lastMouseX = e.clientX;
      lastMouseY = e.clientY;
    });
    window.addEventListener("mousemove", (e) => {
      if (!isDragging3D) return;
      camYawDeg += (e.clientX - lastMouseX) * 0.45;
      camPitchDeg = Math.max(-20, Math.min(75, camPitchDeg + (e.clientY - lastMouseY) * 0.35));
      lastMouseX = e.clientX;
      lastMouseY = e.clientY;
      if (latestTelemetry) renderHexapod3D(latestTelemetry.pose || {}, latestTelemetry.cmdAnglesRad || []);
    });
    window.addEventListener("mouseup", () => { isDragging3D = false; });
  }

  try {
    const res = await fetch(`/api/app/state?admin_token=${encodeURIComponent(ADMIN_TOKEN)}`);
    if (res.ok) applyFullState(await res.json());
  } catch (_err) {
    // WebSocket will hydrate state once server responds
  }

  connectAppWebSocket();
});
