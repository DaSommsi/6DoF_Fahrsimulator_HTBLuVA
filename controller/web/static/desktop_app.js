/**
 * HEXADRIVE Premium Holo-Glass Desktop UI Controller
 * Manages domain-grouped tabs, internal sub-tabs, integrated Settings Appearance engine,
 * SQLite Queue/Leaderboard controls, and 60 Hz /ws/app WebSocket DOM updates.
 */

const ADMIN_TOKEN = document.body.dataset.adminToken || "";
const THEME_STORAGE_KEY = "hexadrive_desktop_theme";
const LAYOUT_STORAGE_KEY = "hexadrive_desktop_layout";
const BLUR_STORAGE_KEY = "hexadrive_desktop_blur";
const ANIM_STORAGE_KEY = "hexadrive_desktop_anim";
const SUBTAB_STORAGE_PREFIX = "hexadrive_subtab_";

const TAB_TITLES = {
  tabDashboard: "Dashboard Overview",
  tabSimtools: "SimTools 6DoF Studio",
  tabMesse: "Messe & Stand-Betrieb",
  tabDatabase: "SQLite Datenbank & Queue",
  tabTournament: "Turnier & K.O.-Events",
  tabDevSim: "1:1 Digital Twin & Dev Simulator",
  tabSettings: "App & GUI Settings",
};

const VALID_THEMES = [
  "theme-oled",
  "theme-racing-red",
  "theme-nordic-ice",
  "theme-esport-neon",
  "theme-industrial",
  "theme-moza",
  "theme-light-auto",
];

const VALID_LAYOUTS = [
  "layout-1",
  "layout-2",
  "layout-3",
  "layout-5",
  "layout-6",
  "layout-9",
];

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

const MASTER_TUNING_SPECS = [
  { key: "masterIntensity", label: "Master-Intensität", min: 0.0, max: 2.0, step: 0.05 },
  { key: "smoothingAlpha", label: "EMA Signalglättung (Alpha)", min: 0.05, max: 1.0, step: 0.05 },
];

const AXIS_TUNING_SPECS = [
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

const PROTECTION_TOGGLE_SPECS = [
  { key: "antiOscillationEnabled", label: "Anti-Oscillation (Kinder Lenk-Pendel-Schutz)" },
  { key: "antiPogoEnabled", label: "Anti-Pogo (Gas/Bremse Hüpf-Schutz)" },
  { key: "softRampEnabled", label: "Soft-Ramp (Sanfter Start / Stopp)" },
  { key: "softKneeEnabled", label: "Soft-Knee (Sanfte Endanschlags-Kompression)" },
];

const PROTECTION_SLIDER_SPECS = [
  { key: "oscillationReversalThreshold", label: "Pendel-Schwelle (Wechsel)", min: 2, max: 8, step: 1, decimals: 0 },
  { key: "oscillationDampingPct", label: "Pendel-Restamplitude", min: 0.15, max: 1.0, step: 0.05, decimals: 2 },
  { key: "maxAngularSlewRadPerSec", label: "Max. Dreh-Slew (rad/s)", min: 1.0, max: 8.0, step: 0.25, decimals: 2 },
];

const COMFORT_TOGGLE_SPECS = [
  { key: "washoutEnabled", label: "Washout Filter (Lange Kurven/G zurückführen)" },
  { key: "roadTextureEnabled", label: "Road & Curb Texture (Kerbs & Asphalt)" },
  { key: "rpmVibrationEnabled", label: "Motor-RPM Feinvibration" },
  { key: "speedScalingEnabled", label: "Speed-Scaling (Schutz bei Höchsttempo)" },
];

const COMFORT_SLIDER_SPECS = [
  { key: "washoutDecayHz", label: "Washout Decay (Hz)", min: 0.05, max: 1.5, step: 0.05, decimals: 2 },
  { key: "roadTextureGain", label: "Road/Curb Gain", min: 0.0, max: 1.5, step: 0.05, decimals: 2 },
  { key: "rpmVibrationGain", label: "RPM-Vibration Gain", min: 0.0, max: 1.0, step: 0.05, decimals: 2 },
  { key: "speedScalingGain", label: "Speed-Scaling Stärke", min: 0.0, max: 1.0, step: 0.05, decimals: 2 },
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
let wsReconnectTimerId = null;
let wsHeartbeatTimerId = null;
let camYawDeg = 38;
let camPitchDeg = 22;
let isDragging3D = false;
let lastMouseX = 0;
let lastMouseY = 0;
let manualPoseDraft = { surgeCm: 0, swayCm: 0, heaveCm: 0, rollDeg: 0, pitchDeg: 0, yawDeg: 0 };

function setText(id, val) {
  const el = document.getElementById(id);
  if (el) el.textContent = String(val ?? "");
}

function setChecked(id, val) {
  const el = document.getElementById(id);
  if (el) el.checked = Boolean(val);
}

/**
 * Displays a brief floating status notification toast.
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
 * Replays staggered fadeInUp entry animations inside the given container element.
 */
function replayContainerAnimations(containerEl) {
  if (!containerEl) return;
  containerEl.querySelectorAll(".stagger").forEach((el) => {
    el.style.animation = "none";
    void el.offsetHeight;
    el.style.animation = "";
  });
}

/**
 * Switches primary sidebar tab and replays entry animations cleanly.
 */
function switchTab(tabId) {
  document.querySelectorAll("#app-nav .nav-item[data-tab]").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.tab === tabId);
  });

  document.querySelectorAll(".view-panel").forEach((panel) => {
    const isTarget = panel.id === tabId;
    panel.classList.toggle("active", isTarget);
    if (isTarget) replayContainerAnimations(panel);
  });

  setText("hdrViewLabel", TAB_TITLES[tabId] || tabId);
}

/**
 * Switches internal pill sub-tabs inside grouped domain modules (SimTools, Messe, Database, Settings).
 */
function switchSubTab(groupName, subTabId) {
  document.querySelectorAll(`.subnav-bar[data-subtab-group="${groupName}"] .subnav-btn`).forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.subtab === subTabId);
  });

  document.querySelectorAll(`.subtab-pane[data-subtab-group="${groupName}"]`).forEach((pane) => {
    const isTarget = pane.id === subTabId;
    pane.classList.toggle("active", isTarget);
    if (isTarget) replayContainerAnimations(pane);
  });

  localStorage.setItem(`${SUBTAB_STORAGE_PREFIX}${groupName}`, subTabId);
}

const THEME_LABELS = {
  "": "Holo Glass",
  "theme-oled": "OLED Neon",
  "theme-racing-red": "Racing Red",
  "theme-nordic-ice": "Nordic Ice",
  "theme-esport-neon": "Esport Neon",
  "theme-industrial": "Industrial",
  "theme-moza": "Moza Racing",
  "theme-light-auto": "Auto Light",
};

const THEME_WINDOW_COLORS = {
  "": "#090c1c",
  "theme-oled": "#03070b",
  "theme-racing-red": "#120608",
  "theme-nordic-ice": "#071022",
  "theme-esport-neon": "#110620",
  "theme-industrial": "#14120c",
  "theme-moza": "#120d09",
  "theme-light-auto": "#f1f5f9",
};

/**
 * Syncs browser theme-color (titlebar tint), dynamic SVG/ICO/PNG favicons, and manifest URL.
 */
function syncThemeBrandingAssets(themeClass) {
  const cleanTheme = VALID_THEMES.includes(themeClass) ? themeClass : "";
  const winColor = THEME_WINDOW_COLORS[cleanTheme] || "#090c1c";
  const bust = Date.now();
  const q = `theme=${encodeURIComponent(cleanTheme)}&t=${bust}`;

  const metaEl = document.getElementById("metaThemeColor");
  if (metaEl) metaEl.setAttribute("content", winColor);

  const icoEl = document.getElementById("appFaviconIco");
  if (icoEl) icoEl.setAttribute("href", `/favicon.ico?${q}`);

  const svgEl = document.getElementById("appFaviconSvg");
  if (svgEl) svgEl.setAttribute("href", `/api/app/logo.svg?${q}`);

  const pngEl = document.getElementById("appFaviconPng");
  if (pngEl) pngEl.setAttribute("href", `/api/app/icon.png?${q}&size=256`);

  const manEl = document.getElementById("appManifestLink");
  if (manEl) manEl.setAttribute("href", `/api/app/manifest.webmanifest?${q}`);
}

/**
 * Toggles the header hardware diagnostic popover on click.
 */
function toggleHeaderStatusPopover(evt) {
  if (evt) evt.stopPropagation();
  const wrap = document.getElementById("headerStatusWrap");
  if (wrap) wrap.classList.toggle("open");
}

document.addEventListener("click", (evt) => {
  const wrap = document.getElementById("headerStatusWrap");
  if (wrap && !wrap.contains(evt.target)) {
    wrap.classList.remove("open");
  }
});

/**
 * Applies CSS color theme class to the Desktop App and persists optionally to backend.
 */
function applyTheme(themeClass, persistRemote = false) {
  const cleanTheme = VALID_THEMES.includes(themeClass) ? themeClass : "";
  [document.documentElement, document.body].forEach((el) => {
    if (!el) return;
    VALID_THEMES.forEach((cls) => el.classList.remove(cls));
    if (cleanTheme) el.classList.add(cleanTheme);
  });
  localStorage.setItem(THEME_STORAGE_KEY, cleanTheme);
  syncThemeBrandingAssets(cleanTheme);

  document.querySelectorAll(".theme-picker").forEach((card) => {
    card.classList.toggle("active", (card.dataset.theme || "") === cleanTheme);
  });

  if (persistRemote) {
    sendAppAction("update_hud_settings", { appTheme: cleanTheme });
  }
}

/**
 * Updates Website, Leaderboard, Mobile Ticket, and Share Card color theme independently.
 */
function syncWebThemePickers(themeClass) {
  const cleanTheme = VALID_THEMES.includes(themeClass) ? themeClass : "";
  document.querySelectorAll(".web-theme-picker").forEach((card) => {
    card.classList.toggle("active", (card.dataset.webTheme || "") === cleanTheme);
  });
  setText("webThemeActiveBadge", THEME_LABELS[cleanTheme] || "Holo Glass");
}

function applyWebTheme(themeClass) {
  const cleanTheme = VALID_THEMES.includes(themeClass) ? themeClass : "";
  syncWebThemePickers(cleanTheme);
  sendAppAction("update_hud_settings", { webTheme: cleanTheme });
}

/**
 * Switches CSS Grid layout structure while preserving active theme and animation flags.
 */
function applyLayout(layoutClass) {
  VALID_LAYOUTS.forEach((cls) => document.body.classList.remove(cls));
  const target = VALID_LAYOUTS.includes(layoutClass) ? layoutClass : "layout-1";
  document.body.classList.add(target);
  localStorage.setItem(LAYOUT_STORAGE_KEY, target);

  document.querySelectorAll(".layout-picker").forEach((card) => {
    card.classList.toggle("active", card.dataset.layout === target);
  });
}

/**
 * Updates glassmorphism backdrop blur intensity via CSS root variable.
 */
function applyUiBlur(blurPx) {
  const num = Math.max(8, Math.min(36, parseInt(blurPx || "20", 10)));
  document.documentElement.style.setProperty("--glass-blur", `${num}px`);
  localStorage.setItem(BLUR_STORAGE_KEY, String(num));

  const slider = document.getElementById("uiBlurSlider");
  if (slider && document.activeElement !== slider) slider.value = String(num);
  setText("uiBlurVal", `${num} px`);
}

/**
 * Enables or disables fade-in-up tab animations across the interface.
 */
function toggleUiAnimations(enabled) {
  const on = Boolean(enabled);
  document.body.classList.toggle("no-animations", !on);
  localStorage.setItem(ANIM_STORAGE_KEY, on ? "1" : "0");
  setChecked("uiAnimToggle", on);
}

/**
 * Resets GUI Theme, Layout, Glass Blur, and Animations back to Holo Glass defaults.
 */
function resetUiAppearanceDefaults() {
  applyTheme("", true);
  applyWebTheme("");
  applyLayout("layout-1");
  applyUiBlur(20);
  toggleUiAnimations(true);
  showToast("GUI- & Website-Erscheinungsbild auf Holo Standard zurückgesetzt");
}

/**
 * Updates live Server/WebSocket status pill in the global header.
 */
function setServerConnectionStatus(connected, labelText) {
  const dot = document.getElementById("headerServerDot");
  const txt = document.getElementById("headerServerText");
  if (dot) dot.className = "pulse-dot " + (connected ? "online" : "alarm");
  if (txt && labelText) txt.textContent = labelText;
}

/**
 * Sends an authenticated action payload to /api/app/action and applies returned state.
 */
async function sendAppAction(action, payload = {}) {
  let res;
  try {
    const headers = { "Content-Type": "application/json" };
    if (ADMIN_TOKEN) headers["Authorization"] = `Bearer ${ADMIN_TOKEN}`;
    res = await fetch("/api/app/action", {
      method: "POST",
      headers,
      credentials: "same-origin",
      body: JSON.stringify({ action, payload }),
    });
  } catch (netErr) {
    console.error("[HEXADRIVE Action Network]", action, netErr);
    setServerConnectionStatus(false, "SERVER: OFFLINE");
    showToast("Verbindungsfehler zum lokalen Server");
    return null;
  }

  const data = await res.json().catch(() => ({}));
  if (res.status === 401) {
    setServerConnectionStatus(false, "SERVER: AUTH");
    showToast("Sitzung abgelaufen — Seite wird neu geladen");
    setTimeout(() => location.reload(), 650);
    return null;
  }
  if (!res.ok) {
    setServerConnectionStatus(true, "SERVER: LIVE");
    showToast(data.detail || `Server-Fehler (HTTP ${res.status})`);
    return null;
  }

  setServerConnectionStatus(true, "SERVER: LIVE");
  if (data.message) showToast(data.message);
  if (data.state) {
    try {
      applyFullState(data.state);
    } catch (uiErr) {
      console.error("[HEXADRIVE UI Render]", action, uiErr);
      showToast("UI-Anzeigefehler (siehe Browser-Konsole)");
    }
  }
  return data;
}

/**
 * Generates dynamic SimTools tuning rows, manual sliders, single-motor sliders, and debug monitors.
 */
function buildDynamicControls() {
  const masterBox = document.getElementById("masterTuningSliders");
  if (masterBox) masterBox.innerHTML = MASTER_TUNING_SPECS.map((s) => renderTuningSliderHtml(s, false)).join("");

  const axisBox = document.getElementById("axisTuningSliders");
  if (axisBox) axisBox.innerHTML = AXIS_TUNING_SPECS.map((s) => renderTuningSliderHtml(s, true)).join("");

  const cueBox = document.getElementById("cueingTuningSliders");
  if (cueBox) cueBox.innerHTML = CUE_TUNING_SPECS.map((s) => renderTuningSliderHtml(s, false)).join("");

  const protBox = document.getElementById("protectionTuningControls");
  if (protBox) {
    protBox.innerHTML =
      PROTECTION_TOGGLE_SPECS.map((t) => renderTuningToggleHtml(t)).join("")
      + PROTECTION_SLIDER_SPECS.map((s) => renderTuningSliderHtml(s, false)).join("");
  }

  const comfBox = document.getElementById("comfortFilterControls");
  if (comfBox) {
    comfBox.innerHTML =
      COMFORT_TOGGLE_SPECS.map((t) => renderTuningToggleHtml(t)).join("")
      + COMFORT_SLIDER_SPECS.map((s) => renderTuningSliderHtml(s, false)).join("");
  }

  const poseBox = document.getElementById("manualPoseSliders");
  if (poseBox) {
    poseBox.innerHTML = MANUAL_POSE_SPECS.map((s) => `
      <div class="slider-row">
        <span class="slider-label">${s.label}</span>
        <input type="range" class="glass-slider" id="pose_${s.key}" min="${s.min}" max="${s.max}" step="${s.step}" value="0"
          oninput="onManualPoseInput('${s.key}', this.value)" />
        <span id="poseVal_${s.key}" class="slider-val font-mono">0.0</span>
      </div>
    `).join("");
  }

  const singleGrid = document.getElementById("singleMotorsGrid");
  if (singleGrid) {
    singleGrid.innerHTML = Array.from({ length: 6 }, (_, i) => `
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

  const sensorGrid = document.getElementById("sensorGrid");
  if (sensorGrid) {
    sensorGrid.innerHTML = Array.from({ length: 6 }, (_, i) => `
      <div id="sensorBadge${i}" class="sensor-pill font-mono" style="text-align:center; padding:0.45rem 0.4rem;">H${i + 1}</div>
    `).join("");
  }

  const cmdGrid = document.getElementById("cmdAnglesGrid");
  if (cmdGrid) {
    cmdGrid.innerHTML = Array.from({ length: 6 }, (_, i) => `
      <div class="motor-row">
        <span class="font-mono" style="color:var(--color-text-muted); font-size:0.8rem;">M${i + 1}</span>
        <div class="motor-track"><div id="motorBar${i}" class="motor-fill"></div></div>
        <span id="motorVal${i}" class="font-mono" style="font-size:0.76rem; text-align:right;">+0.100 rad</span>
        <span id="actMotorVal${i}" class="font-mono" style="font-size:0.72rem; color:var(--color-text-dim);">Ist +0.00</span>
      </div>
    `).join("");
  }
}

function renderTuningToggleHtml(spec) {
  return `
    <div style="display:flex; align-items:center; justify-content:space-between; padding:0.35rem 0; border-bottom:1px solid var(--color-border-subtle, rgba(255,255,255,0.06));">
      <span class="slider-label">${spec.label}</span>
      <input type="checkbox" id="toggle_${spec.key}" class="premium-toggle"
        onchange="sendAppAction('update_tuning', { key: '${spec.key}', value: this.checked })" />
    </div>
  `;
}

function renderTuningSliderHtml(spec, hasDir) {
  const dirHtml = hasDir && spec.dirKey
    ? `<input type="checkbox" id="dir_${spec.dirKey}" class="premium-toggle" title="Invertieren"
         onchange="sendAppAction('toggle_invert', { key: '${spec.dirKey}', inverted: this.checked })" />`
    : "";
  const decimals = spec.decimals !== undefined ? spec.decimals : 2;
  return `
    <div class="slider-row">
      <span class="slider-label">${spec.label}</span>
      <input type="range" class="glass-slider" id="tune_${spec.key}" min="${spec.min}" max="${spec.max}" step="${spec.step}" value="1"
        oninput="onTuningInput('${spec.key}', this.value, ${decimals})" />
      <div class="slider-meta">
        <span id="tuneVal_${spec.key}" class="slider-val font-mono">1.00</span>
        ${dirHtml}
      </div>
    </div>
  `;
}

function onTuningInput(key, rawVal, decimals = 2) {
  const val = parseFloat(rawVal);
  setText(`tuneVal_${key}`, val.toFixed(decimals));
  if (key === "masterIntensity") {
    const pct = `${Math.round(val * 100)}%`;
    setText("tuningMasterPctBadge", pct);
    setText("dashMasterBadge", pct);
  }
  sendAppAction("update_tuning", { key, value: val });
}

function onIntervalSliderInput(key, rawVal) {
  const us = Math.max(1000, parseInt(rawVal || "3200", 10));
  const degSec = (90000.0 / us).toFixed(1);
  setText(`tuneVal_${key}`, `${us} µs (${degSec}°/s)`);
  sendAppAction("update_tuning", { key, value: us });
}

function onManualPoseInput(key, rawVal) {
  const val = parseFloat(rawVal);
  manualPoseDraft[key] = val;
  setText(`poseVal_${key}`, val.toFixed(1));
  sendAppAction("set_manual_pose", manualPoseDraft);
}

function onSingleMotorInput(idx, rawVal) {
  const val = parseFloat(rawVal);
  const slider = document.getElementById(`sm_${idx}`);
  if (slider && document.activeElement !== slider) slider.value = val;
  setText(`smVal_${idx}`, `${val >= 0 ? "+" : ""}${val.toFixed(2)} rad`);
  sendAppAction("set_single_motor", { motorIdx: idx, angleRad: val });
}

function formatCountdownSec(secVal) {
  const sec = Math.max(0, Math.round(Number(secVal || 0)));
  const m = String(Math.floor(sec / 60)).padStart(2, "0");
  const s = String(sec % 60).padStart(2, "0");
  return `${m}:${s}`;
}

/**
 * Updates high-frequency 60 Hz DOM elements, status indicators, and 3D canvas without DOM rebuilds.
 */
function applyFastTelemetry(frame) {
  latestTelemetry = frame;
  const esp = frame.espState || {};
  const g = frame.gForces || {};
  const p = frame.pose || {};
  const estopLatched = Boolean(esp.eStopActive || esp.stateId === 9 || frame.sessionPhase === "EMERGENCY_STOP");

  const comDot = document.getElementById("headerComDot");
  if (comDot) comDot.className = "pulse-dot" + (estopLatched ? " alarm" : esp.connected ? " online" : "");
  setText("headerComText", esp.connected ? `COM: ${esp.port}` : "COM: DRY-RUN");
  setText("headerEspState", `ESP32: ${esp.stateName || "WARTET"}`);
  setText("headerUdpBadge", `UDP: ${Number(frame.udpRateHz || 0).toFixed(1)} Hz`);
  if (frame.sessionPhase) setText("headerPhaseBadge", frame.sessionPhase);

  const navEstop = document.getElementById("navEstopBtn");
  if (navEstop) navEstop.classList.toggle("estop-latched", estopLatched);
  setText("navEstopTip", estopLatched ? "NOT-STOPP QUITT." : "NOT-STOPP AUSLÖSEN");

  setChecked("headerMesseToggle", frame.messeMode);
  setText("hdrMesseLbl", frame.messeMode ? "MESSE" : "FREIZEIT");
  setChecked("dashUdpToggle", frame.udpRunning);
  setChecked("f1UdpToggle", frame.udpRunning);
  setChecked("dashMockToggle", frame.mockF1Running);
  setChecked("mockF1Toggle", frame.mockF1Running);
  if (frame.mockF1ForceInvalid !== undefined) setChecked("mockForceInvalidToggle", frame.mockF1ForceInvalid);
  if (frame.mockF1ForceDnf !== undefined) setChecked("mockForceDnfToggle", frame.mockF1ForceDnf);
  setChecked("overlayToggle", frame.overlayVisible);

  const udpPortNum = frame.udpPort || 4123;
  setText("dashUdpPort", udpPortNum);
  const udpDescEl = document.getElementById("dashUdpDesc");
  if (udpDescEl) {
    const rate = Number(frame.udpRateHz || 0).toFixed(1);
    udpDescEl.textContent = frame.udpRunning
      ? `UDP Port ${udpPortNum} aktiv · ${rate} Hz`
      : `UDP Port ${udpPortNum} pausiert · ${rate} Hz`;
  }

  setText("dashEngineDesc", esp.connected
    ? `ESP32 (${esp.port}) Status: ${esp.stateName || "BEREIT"}`
    : `Simulation / Dry-Run · Status: ${esp.stateName || "WARTET"}`);

  const heroTitle = document.getElementById("dashHeroTitle");
  if (heroTitle) {
    if (estopLatched) {
      heroTitle.innerHTML = 'Emergency <span class="text-brand" style="font-weight:500;">Stop</span>';
    } else if (frame.sessionPhase === "ACTIVE_DRIVING" || frame.udpReceiving) {
      heroTitle.innerHTML = 'Motion <span class="text-brand" style="font-weight:500;">Live</span>';
    } else {
      heroTitle.innerHTML = 'Ready to <span class="text-brand" style="font-weight:500;">Drive</span>';
    }
  }

  setText("gLongVal", `${Number(g.long || 0) >= 0 ? "+" : ""}${Number(g.long || 0).toFixed(2)}`);
  setText("gLatVal", `${Number(g.lat || 0) >= 0 ? "+" : ""}${Number(g.lat || 0).toFixed(2)}`);
  setText("gVertVal", `${Number(g.vert || 0) >= 0 ? "+" : ""}${Number(g.vert || 0).toFixed(2)}`);
  setText("lastPacketBadge", frame.lastPacketStr || "");

  setText("setComStatus", `${esp.port || "COM6"} · ${esp.baudRate || 115200}`);
  setText("setUdpStatus", `${udpPortNum} · ${Number(frame.udpRateHz || 0).toFixed(1)} Hz`);
  if (frame.wheelbaseFfb !== undefined && frame.wheelbaseFfb !== null) {
    setText("setWheelbaseStatus", `${frame.wheelbaseFfb}%`);
  }

  const cmdAngles = frame.cmdAnglesRad || [0.1, 0.1, 0.1, 0.1, 0.1, 0.1];
  const actAngles = frame.actAnglesRad || [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
  const sensors = frame.sensors || [false, false, false, false, false, false];
  for (let i = 0; i < 6; i++) {
    const rad = Number(cmdAngles[i] ?? 0.1);
    const act = Number(actAngles[i] ?? 0.0);
    const pct = Math.max(0, Math.min(100, ((rad - (-0.9)) / (1.5 - (-0.9))) * 100));
    const bar = document.getElementById(`motorBar${i}`);
    const sensEl = document.getElementById(`sensorBadge${i}`);
    if (bar) bar.style.width = `${pct.toFixed(1)}%`;
    setText(`motorVal${i}`, `${rad >= 0 ? "+" : ""}${rad.toFixed(3)} rad`);
    setText(`actMotorVal${i}`, `Ist ${act >= 0 ? "+" : ""}${act.toFixed(2)}`);
    if (sensEl) sensEl.classList.toggle("homed", Boolean(sensors[i]));
  }

  const csvInfo = frame.csv || {};
  const csvBtn = document.getElementById("csvToggleBtn");
  if (csvBtn) csvBtn.textContent = csvInfo.active ? "CSV Stoppen" : "CSV Starten";
  setText("csvStatusText", csvInfo.active ? `AKTIV (${csvInfo.rows || 0} Zeilen)` : "Inaktiv");
  setText("csvPathText", csvInfo.path || "Keine aktive Datei");

  const oscEl = document.getElementById("oscStatusBadge");
  if (oscEl && frame.filterDiagnostics) {
    const oscPct = Math.round(Number(frame.filterDiagnostics.latDampingPct ?? 100));
    const pogoPct = Math.round(Number(frame.filterDiagnostics.longDampingPct ?? 100));
    const minPct = Math.min(oscPct, pogoPct);
    const loadPct = Math.round(Number(frame.filterDiagnostics.motorLoadPct ?? 0));
    oscEl.textContent = minPct < 90
      ? `Kinder-Schutz aktiv: ${minPct}% · Motorlast ${loadPct}%`
      : `Schutzfilter Bereit · 100% · Last ${loadPct}%`;
    oscEl.style.color = minPct < 90 ? "var(--color-warn, #f59e0b)" : "var(--color-ok, #10b981)";
  }

  const watchdogEl = document.getElementById("headerWatchdogPill");
  if (watchdogEl && frame.watchdog) {
    watchdogEl.textContent = frame.watchdog.healthy ? "WATCHDOG: OK" : `WARNUNG: ${(frame.watchdog.alerts || [])[0] || "Check"}`;
    watchdogEl.style.color = frame.watchdog.healthy ? "var(--color-ok, #10b981)" : "#ef4444";
  }

  const summaryBtn = document.getElementById("headerStatusSummaryBtn");
  const isWarn = Boolean(frame.watchdog && !frame.watchdog.healthy);
  if (summaryBtn) summaryBtn.classList.toggle("alert", estopLatched || isWarn);
  if (estopLatched) {
    setText("headerSummaryText", "NOT-STOPP AKTIV");
  } else if (isWarn) {
    setText("headerSummaryText", "WARNUNG · CHECK");
  } else {
    const hwTxt = esp.connected ? esp.port : "DRY-RUN";
    setText("headerSummaryText", `${hwTxt} · ${Number(frame.udpRateHz || 0).toFixed(0)} Hz`);
  }

  if (frame.pause) {
    setText("pauseCountdownLbl", frame.pause.active ? `PAUSE ${frame.pause.countdownFormatted}` : "KEINE PAUSE");
  }

  try {
    renderHexapod3D(p, cmdAngles);
  } catch (err) {
    console.error("[HEXADRIVE 3D Canvas]", err);
  }
  if (frame.trackMap && window.HexaTrackMapRenderer) {
    try {
      window.HexaTrackMapRenderer.updateAll(frame.trackMap);
      setText("dashTrackMapSub", `${frame.trackMap.trackName || "--"} · Δ ${frame.trackMap.deltaFormatted || "--"} · ${frame.trackMap.rideCount || 0} Fahrten gelernt`);
    } catch (err) {
      console.error("[HEXADRIVE TrackMap Render]", err);
    }
  }
  if (frame.twin && window.HexaDigitalTwin) {
    try {
      window.HexaDigitalTwin.update(frame.twin);
    } catch (err) {
      console.error("[HEXADRIVE DigitalTwin Render]", err);
    }
  }
}

/**
 * Hydrates presets, sliders, queue, leaderboard, settings, and serial logs cleanly.
 */
function applyFullState(state) {
  latestState = state;
  const studio = state.studio || {};
  const session = state.session || {};
  const pub = state.public || {};
  const adminQueue = state.adminQueue || {};
  const settings = state.settings || adminQueue.settings || pub.settings || {};
  const recentHistory = state.recentHistory || adminQueue.adminQueue?.recentHistory || adminQueue.recentHistory || [];
  const tuning = studio.tuning || {};

  applyFastTelemetry({
    ...studio,
    twin: state.twin,
    trackMap: state.trackMap || pub.trackMap,
    watchdog: state.watchdog,
    pause: pub.pause || state.pause,
    sessionPhase: session.phase,
    messeMode: state.messeMode,
    overlayVisible: state.overlayVisible,
    mockF1Running: state.mockF1Running,
    mockF1ForceInvalid: state.mockF1ForceInvalid,
    mockF1ForceDnf: state.mockF1ForceDnf,
    wheelbaseFfb: session.wheelbaseFfbPercent,
  });

  // Dashboard Driver & Presets
  syncSelectOptions("dashPresetSelect", studio.presetNames || [], studio.activePreset);
  syncSelectOptions("presetSelect", studio.presetNames || [], studio.activePreset);
  syncSelectOptions("dbNewDriverPreset", studio.presetNames || [], "Standard");
  syncSelectOptions("dashGameSelect", studio.availableGames || ["F1 24"], studio.selectedGame);
  syncSelectOptions("gameSelect", studio.availableGames || ["F1 24"], studio.selectedGame);

  setText("dashPresetName", studio.activePreset || "Standard");
  setText("dashGameTitle", `${studio.selectedGame || "F1 24"} Telemetrie`);
  const masterPct = `${Math.round(Number(tuning.masterIntensity ?? 1.0) * 100)}%`;
  setText("dashMasterBadge", masterPct);
  setText("tuningMasterPctBadge", masterPct);

  const driver = session.driver || pub.activeDriver;
  const driverLabel = driver ? `#${driver.ticketNumber} ${driver.nickname}` : (state.messeMode ? "Bereit für nächsten Fahrer" : "Freizeit Direktbetrieb");
  setText("dashDriverName", driverLabel);
  setText("dashSessionPhase", `Phase: ${session.phase || "IDLE"} · FFB ${session.wheelbaseFfbPercent ?? 70}%`);
  setText("dashLapProgress", `${session.completedFlyingLaps ?? 0} / ${session.targetLaps ?? settings.targetLaps ?? 3}`);
  setText("dashTimeLeft", formatCountdownSec(session.raceRemainingSec));
  setText("dashQueueCount", String(pub.queueCount ?? (pub.waitingQueue || []).length));

  // Hero subtitle reflects active mode
  setText("dashHeroSub", state.messeMode
    ? "Messe-Autopilot aktiv — Warteschlange, F1 UDP & In-Game Overlay gekoppelt."
    : "Freizeit-Modus aktiv — Uneingeschränktes direktes 6DoF Fahren.");

  // Tuning sliders & protection toggles
  [...MASTER_TUNING_SPECS, ...AXIS_TUNING_SPECS, ...CUE_TUNING_SPECS, ...PROTECTION_SLIDER_SPECS, ...COMFORT_SLIDER_SPECS].forEach((spec) => {
    syncSliderValue(`tune_${spec.key}`, `tuneVal_${spec.key}`, tuning[spec.key], spec.decimals !== undefined ? spec.decimals : 2);
    if (spec.dirKey) {
      setChecked(`dir_${spec.dirKey}`, Number(tuning[spec.dirKey] || 1) < 0);
    }
  });
  [...PROTECTION_TOGGLE_SPECS, ...COMFORT_TOGGLE_SPECS].forEach((spec) => {
    setChecked(`toggle_${spec.key}`, tuning[spec.key]);
  });
  ["runningIntervalUs", "transitIntervalUs"].forEach((intKey) => {
    const val = Number(tuning[intKey] ?? (intKey === "runningIntervalUs" ? 3200 : 4000));
    const el = document.getElementById(`tune_${intKey}`);
    if (el && document.activeElement !== el) el.value = val;
    setText(`tuneVal_${intKey}`, `${val} µs (${(90000.0 / Math.max(1000, val)).toFixed(1)}°/s)`);
  });

  // Single motors & Sine state
  const singleMotors = studio.singleMotorsRad || [0.1, 0.1, 0.1, 0.1, 0.1, 0.1];
  for (let i = 0; i < 6; i++) {
    const rad = Number(singleMotors[i] ?? 0.1);
    const slider = document.getElementById(`sm_${i}`);
    if (slider && document.activeElement !== slider) slider.value = rad;
    setText(`smVal_${i}`, `${rad >= 0 ? "+" : ""}${rad.toFixed(2)} rad`);
  }

  const sine = studio.sine || {};
  setText("sineToggleBtn", sine.active ? "Sinus STOPPEN" : "Sinus STARTEN");
  syncSelectValue("sineAxisSelect", sine.axis || "heaveCm");
  syncSliderValue("sineFreqSlider", "sineFreqVal", sine.freqHz, 1, " Hz");
  syncSliderValue("sineAmpSlider", "sineAmpVal", sine.amp, 1);

  // Hardware Config
  const hw = studio.hardware || {};
  const comOpts = (studio.comPorts || []).map((c) => c.port);
  if (hw.serialPort && !comOpts.includes(hw.serialPort)) comOpts.unshift(hw.serialPort);
  syncSelectOptions("comPortSelect", comOpts, hw.serialPort);
  syncSelectValue("baudRateSelect", String(hw.baudRate || 115200));
  setChecked("autoReconnectToggle", hw.autoReconnect);
  setChecked("setAutoReconnectToggle", hw.autoReconnect);
  syncInputNumber("hwRunUs", hw.runningIntervalUs);
  syncInputNumber("hwTransitUs", hw.transitIntervalUs);
  syncInputNumber("hwHomeUs", hw.homeIntervalUs);
  syncInputNumber("udpPortInput", hw.f1UdpPort);
  syncInputNumber("hwNormalRad", hw.normalPositionRad);
  syncInputNumber("hwBaseRad", hw.basePositionRad);

  // Messe & Session Controls
  setChecked("autoCycleToggle", session.autoCycleEnabled);
  document.querySelectorAll("#sessionStepper .step-node").forEach((node) => {
    node.classList.toggle("active", node.dataset.step === session.phase);
  });
  setText("sessionDriverText", driver ? `#${driver.ticketNumber} ${driver.nickname}` : "Kein Fahrer");
  setText("sessionPhaseText", session.phase || "IDLE");
  setText("sessionLapText", `${session.completedFlyingLaps ?? 0} / ${session.targetLaps ?? settings.targetLaps ?? 3}`);
  setText("sessionTimeText", formatCountdownSec(session.raceRemainingSec));

  syncInputNumber("targetLapsInput", settings.targetLaps);
  syncInputNumber("slotDurationInput", settings.slotDurationSec);
  syncInputNumber("changeoverSecInput", settings.changeoverSec);
  syncInputNumber("overlayCountdownInput", settings.overlayCountdownSec);
  syncInputNumber("endScreenDurationInput", settings.endScreenDurationSec);
  const trackList = Array.isArray(settings.availableTracks) && settings.availableTracks.length
    ? [...settings.availableTracks]
    : ["Red Bull Ring (Spielberg)"];
  if (settings.activeTrack && !trackList.includes(settings.activeTrack)) trackList.unshift(settings.activeTrack);
  syncSelectOptions("activeTrackSelect", trackList, settings.activeTrack);
  setChecked("countOutLapToggle", settings.countOutLap);
  setChecked("allowInvalidLapsToggle", settings.allowInvalidLapsInLeaderboard);
  setChecked("autoEspStopToggle", settings.autoEspStopOnComplete);

  syncSelectValue("hudDeltaRefSelect", settings.hudDeltaReference || "session_best");
  setChecked("hudPodCenter", settings.hudShowCenterTiming !== false);
  setChecked("hudPodLeft", settings.hudShowLeftSectorsG !== false);
  setChecked("hudPodRight", settings.hudShowRightTelemetry !== false);
  setChecked("hudPodRecord", settings.hudShowBestRecord !== false);
  setChecked("hudPodStatus", settings.hudShowHexaStatus !== false);

  syncSelectValue("operatingModeSelect", settings.operatingMode || "MESSE");
  setChecked("checkinEnabledToggle", settings.checkinEnabled !== false);
  syncSelectValue("leaderboardScopeSelect", settings.leaderboardScope || "today");
  syncWebThemePickers(settings.webTheme || "");
  if (localStorage.getItem(THEME_STORAGE_KEY) === null && settings.appTheme !== undefined) {
    applyTheme(settings.appTheme || "", false);
  }

  const ngrokBase = state.ngrokUrl || settings.publicBaseUrl || location.origin || "http://127.0.0.1:8000";
  const checkinFullUrl = `${ngrokBase.replace(/\/$/, "")}/checkin`;
  setText("ngrokUrlText", checkinFullUrl);
  const qrImg = document.getElementById("messeQrImg");
  if (qrImg && qrImg.dataset.url !== checkinFullUrl) {
    qrImg.dataset.url = checkinFullUrl;
    qrImg.src = `/api/qr.png?url=${encodeURIComponent(checkinFullUrl)}`;
  }
  const onlineLink = document.getElementById("linkOnlineAdmin");
  if (onlineLink && state.localUrls?.admin) onlineLink.href = state.localUrls.admin;
  const testLabAdminLink = document.getElementById("testLabAdminLink");
  if (testLabAdminLink && state.localUrls?.admin) testLabAdminLink.href = state.localUrls.admin;

  // Queue, Leaderboard, History, Virtual Phones & Tournament Panels
  renderQueueTable(pub, studio);
  renderLeaderboardTable(pub);
  renderDatabaseKpis(pub, recentHistory);
  renderRecentHistoryTable(recentHistory);
  renderVirtualPhonesPanel(pub, recentHistory, state.tournament || pub.tournament);
  renderTournamentPanel(state.tournament || pub.tournament);
  renderPreFlightAndPause(state.preFlight, pub.pause, settings);

  // Serial Console & TX log
  setChecked("logTxToggle", studio.logPacketTx);
  const consoleEl = document.getElementById("serialConsoleBox");
  if (consoleEl && Array.isArray(studio.serialLogs)) {
    const prevAtBottom = consoleEl.scrollHeight - consoleEl.scrollTop <= consoleEl.clientHeight + 24;
    consoleEl.textContent = studio.serialLogs.length ? studio.serialLogs.join("\n") : "Keine seriellen Ausgaben.";
    if (prevAtBottom) consoleEl.scrollTop = consoleEl.scrollHeight;
  }
}

function renderQueueTable(pub, studio) {
  const rows = [];
  if (pub.activeDriver) rows.push(pub.activeDriver);
  (pub.calledDrivers || []).forEach((d) => rows.push(d));
  (pub.waitingQueue || []).forEach((d) => rows.push(d));

  setText("queueCountsBadge", `${(pub.waitingQueue || []).length} wartend · ${(pub.calledDrivers || []).length} aufgerufen`);
  const tbody = document.getElementById("queueTableBody");
  if (!tbody) return;

  if (!rows.length) {
    tbody.innerHTML = '<tr><td colspan="5" style="color:var(--color-text-dim); text-align:center;">Warteschlange leer</td></tr>';
    return;
  }

  const presetNames = (studio && Array.isArray(studio.presetNames) && studio.presetNames.length)
    ? studio.presetNames
    : ["Sanft / Besucher", "Standard", "Intensiv / Racer", "Ferner Modus"];

  tbody.innerHTML = rows.map((d) => {
    const vipTag = d.isVip ? ' <span class="header-sub-pill" style="color:var(--color-brand); border-color:var(--color-brand);">VIP</span>' : "";
    const arrivedTag = d.arrivedAtStand ? ' <span class="header-sub-pill" style="color:#10b981; border-color:#10b981;">Am Stand ✓</span>' : "";
    const isEditable = (d.status === "WAITING" || d.status === "CALLED" || d.status === "ACTIVE");
    const presetCell = isEditable
      ? `<select class="glass-select" style="padding:0.28rem 1.7rem 0.28rem 0.55rem; font-size:0.78rem;" onchange="changeDriverLiveAction(${d.id}, null, this.value)">${presetNames.map((p) => `<option value="${escapeHtml(p)}"${p === d.experiencePreset ? " selected" : ""}>${escapeHtml(p)}</option>`).join("")}</select>`
      : escapeHtml(d.experiencePreset);

    const ticketBtn = d.token
      ? `<a href="/ticket/${encodeURIComponent(d.token)}" target="_blank" class="btn-glass btn-sm" title="Besucher-Handy Ansicht öffnen">Ticket ↗</a>`
      : "";
    const actionsHtml = d.status !== "ACTIVE"
      ? `
        ${ticketBtn}
        <button type="button" class="btn-glass btn-sm" title="Name ändern" onclick="editDriverNickPrompt(${d.id}, '${escapeHtml(d.nickname)}')">Edit</button>
        <button type="button" class="btn-glass btn-sm" title="Nach oben" onclick="moveDriverOrderAction(${d.id}, 'up')">↑</button>
        <button type="button" class="btn-glass btn-sm" title="Nach unten" onclick="moveDriverOrderAction(${d.id}, 'down')">↓</button>
        <button type="button" class="btn-glass btn-sm" onclick="callDriverByIdAction(${d.id})">Aufrufen</button>
        <button type="button" class="btn-glass btn-ok btn-sm" onclick="startDriverByIdAction(${d.id})">Start</button>
        <button type="button" class="btn-glass btn-sm" onclick="requeueDriverAction(${d.id})">Ans Ende</button>
        <button type="button" class="btn-glass btn-danger btn-sm" title="Entfernen / No-Show" onclick="removeDriverAction(${d.id})">✕</button>
      `
      : `
        ${ticketBtn}
        <button type="button" class="btn-glass btn-sm" title="Name ändern" onclick="editDriverNickPrompt(${d.id}, '${escapeHtml(d.nickname)}')">Edit</button>
        <button type="button" class="btn-glass btn-accent btn-sm" onclick="completeDriverByIdAction(${d.id})">Abschließen</button>
      `;
    return `
      <tr>
        <td class="font-mono">#${d.ticketNumber}</td>
        <td>${escapeHtml(d.nickname)}${vipTag}${arrivedTag}</td>
        <td class="font-mono">${escapeHtml(d.status)}</td>
        <td>${presetCell}</td>
        <td style="text-align:right; display:flex; justify-content:flex-end; gap:0.35rem; flex-wrap:wrap;">${actionsHtml}</td>
      </tr>
    `;
  }).join("");
}

function renderLeaderboardTable(pub) {
  const tbody = document.getElementById("leaderboardTableBody");
  if (!tbody) return;
  const rows = pub.leaderboard || [];
  if (!rows.length) {
    tbody.innerHTML = '<tr><td colspan="5" style="color:var(--color-text-dim); text-align:center;">Noch keine validen Rundenzeiten erfasst</td></tr>';
    return;
  }
  tbody.innerHTML = rows.map((r) => `
    <tr>
      <td class="font-mono">#${r.rank}</td>
      <td>${escapeHtml(r.nickname)}</td>
      <td class="font-mono text-brand">${escapeHtml(r.lapTimeFormatted)}</td>
      <td>${escapeHtml(r.experiencePreset)}</td>
      <td>${escapeHtml(r.trackName)}</td>
    </tr>
  `).join("");
}

function renderDatabaseKpis(pub, recentHistory) {
  const waitingTotal = (pub.waitingQueue || []).length + (pub.calledDrivers || []).length;
  const recentCompleted = (recentHistory || []).filter((r) => r.status === "COMPLETED").length;
  const boardCount = (pub.leaderboard || []).length;
  const estMin = Math.round(Number(pub.nextCheckinWaitSec || 0) / 60);

  setText("dbStatWaiting", waitingTotal);
  setText("dbStatCompleted", recentCompleted);
  setText("dbStatLeaderboardCount", boardCount);
  setText("dbStatAvgWait", `${estMin} min`);
  const ds = pub.dailyStats || {};
  setText("dbStatDistKm", `${Number(ds.totalDistanceKm || 0).toFixed(1)} km`);
  setText("dbStatThroughput", `${Number(ds.driversPerHour || 0).toFixed(1)} /h`);
}

function renderRecentHistoryTable(recentHistory) {
  const tbody = document.getElementById("recentHistoryTableBody");
  if (!tbody) return;
  const rows = recentHistory || [];
  if (!rows.length) {
    tbody.innerHTML = '<tr><td colspan="5" style="color:var(--color-text-dim); text-align:center;">Noch keine Historie vorhanden</td></tr>';
    return;
  }
  tbody.innerHTML = rows.map((r) => `
    <tr>
      <td class="font-mono">#${r.ticketNumber}</td>
      <td>${escapeHtml(r.nickname)}</td>
      <td class="font-mono">${escapeHtml(r.status)}</td>
      <td class="font-mono text-brand">${escapeHtml(r.bestLapFormatted || "—")}</td>
      <td>${escapeHtml(r.trackName || "")}</td>
    </tr>
  `).join("");
}

/**
 * Triggers the mobile "Ich stehe am Stand" ping directly from the 1-PC Test Lab.
 */
async function simulateTicketArrivedFromPc(token) {
  if (!token) return;
  try {
    const res = await fetch(`/api/ticket/${encodeURIComponent(token)}/arrived`, { method: "POST" });
    if (res.ok) {
      showToast("Smartphone 'Am Stand ✓' Ping simuliert!");
      const stRes = await fetch(`/api/app/state?admin_token=${encodeURIComponent(ADMIN_TOKEN)}`, { credentials: "same-origin" });
      if (stRes.ok) applyFullState(await stRes.json());
    }
  } catch (err) {
    console.error("[HEXADRIVE Sim Arrive]", err);
  }
}

/**
 * Lists all active queue & tournament tickets with 1-click browser phone & share-card previews.
 */
function renderVirtualPhonesPanel(pub, recentHistory, trn) {
  const host = document.getElementById("demoVirtualPhonesList");
  if (!host) return;
  const items = [];
  if (pub?.activeDriver?.token) items.push({ ...pub.activeDriver, group: "MESSE AKTIV" });
  (pub?.calledDrivers || []).forEach((d) => { if (d.token) items.push({ ...d, group: "MESSE AUFGERUFEN" }); });
  (pub?.waitingQueue || []).forEach((d) => { if (d.token) items.push({ ...d, group: "MESSE WARTEND" }); });
  (recentHistory || []).slice(0, 3).forEach((d) => { if (d.token) items.push({ ...d, group: "ABGESCHLOSSEN" }); });
  (trn?.participants || []).slice(0, 6).forEach((p) => { if (p.token) items.push({ ...p, group: "TURNIER" }); });

  if (!items.length) {
    host.innerHTML = '<span class="card-subtitle">Noch keine aktiven Queue- oder Turnier-Tickets — klicke oben auf „Demo-Szenarien“.</span>';
    return;
  }

  host.innerHTML = items.map((it) => `
    <div style="display:flex; align-items:center; justify-content:space-between; gap:0.75rem; flex-wrap:wrap; padding:0.55rem 0.75rem; border-radius:0.75rem; border:1px solid var(--color-border); background:rgba(255,255,255,0.03);">
      <div>
        <span class="header-sub-pill font-mono" style="font-size:0.7rem;">${escapeHtml(it.group)}</span>
        <strong style="margin-left:0.45rem;">#${it.ticketNumber} ${escapeHtml(it.nickname)}</strong>
        ${it.arrivedAtStand ? '<span class="header-sub-pill" style="color:#10b981; border-color:#10b981; margin-left:0.35rem;">Am Stand ✓</span>' : ''}
      </div>
      <div style="display:flex; gap:0.45rem; flex-wrap:wrap;">
        <a href="/ticket/${encodeURIComponent(it.token)}" target="_blank" class="btn-glass btn-accent btn-sm">Handy-Ticket öffnen ↗</a>
        ${it.group.startsWith("MESSE") && !it.arrivedAtStand
          ? `<button type="button" class="btn-glass btn-ok btn-sm" onclick="simulateTicketArrivedFromPc('${escapeHtml(it.token)}')">Am Stand ✓ simulieren</button>`
          : ''}
        <a href="/api/ticket/${encodeURIComponent(it.token)}/share-card.png" target="_blank" class="btn-glass btn-sm">9:16 PNG ↗</a>
      </div>
    </div>
  `).join("");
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

function syncSelectValue(selectId, value) {
  const sel = document.getElementById(selectId);
  if (sel && value !== undefined && document.activeElement !== sel) sel.value = String(value);
}

function syncSliderValue(sliderId, valId, value, decimals, suffix = "") {
  if (value === undefined || value === null) return;
  const num = Number(value);
  const sEl = document.getElementById(sliderId);
  if (sEl && document.activeElement !== sEl) sEl.value = num;
  setText(valId, `${num.toFixed(decimals)}${suffix}`);
}

function syncInputNumber(inputId, value) {
  const el = document.getElementById(inputId);
  if (el && value !== undefined && document.activeElement !== el) el.value = value;
}

function escapeHtml(txt) {
  return String(txt ?? "").replace(/[&<>"']/g, (ch) => ({
    "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
  }[ch]));
}

/* ============================================================================
   UI ACTION HANDLERS
   ============================================================================ */

function handleEstopButton() {
  const esp = latestTelemetry?.espState || {};
  const estopActive = Boolean(esp.eStopActive || esp.stateId === 9 || latestTelemetry?.sessionPhase === "EMERGENCY_STOP");
  sendAppAction(estopActive ? "clear_estop" : "trigger_estop");
}

function createCustomPreset() {
  const inp = document.getElementById("newPresetNameInput");
  const name = inp ? inp.value.trim() : "";
  if (!name) {
    showToast("Bitte einen Namen für das neue Preset eingeben");
    return;
  }
  sendAppAction("save_new_preset", { name });
  inp.value = "";
}

function deleteSelectedPreset() {
  const sel = document.getElementById("presetSelect");
  if (sel && sel.value) sendAppAction("delete_preset", { presetName: sel.value });
}

function onSineParamInput() {
  const freq = parseFloat(document.getElementById("sineFreqSlider")?.value || "0.8");
  const amp = parseFloat(document.getElementById("sineAmpSlider")?.value || "4.0");
  setText("sineFreqVal", `${freq.toFixed(1)} Hz`);
  setText("sineAmpVal", amp.toFixed(1));
  configureSineLive();
}

function configureSineLive() {
  sendAppAction("configure_sine", {
    axis: document.getElementById("sineAxisSelect")?.value || "heaveCm",
    freqHz: parseFloat(document.getElementById("sineFreqSlider")?.value || "0.8"),
    amp: parseFloat(document.getElementById("sineAmpSlider")?.value || "4.0"),
  });
}

function toggleSineTest() {
  sendAppAction("toggle_sine", {
    axis: document.getElementById("sineAxisSelect")?.value || "heaveCm",
    freqHz: parseFloat(document.getElementById("sineFreqSlider")?.value || "0.8"),
    amp: parseFloat(document.getElementById("sineAmpSlider")?.value || "4.0"),
  });
}

function connectConfiguredSerial() {
  sendAppAction("connect_serial", {
    port: document.getElementById("comPortSelect")?.value,
    baudRate: parseInt(document.getElementById("baudRateSelect")?.value || "115200", 10),
  });
}

function applyEspHardwareLive() {
  sendAppAction("update_esp_hardware", {
    runningIntervalUs: parseInt(document.getElementById("hwRunUs")?.value || "1800", 10),
    transitIntervalUs: parseInt(document.getElementById("hwTransitUs")?.value || "2500", 10),
    homeIntervalUs: parseInt(document.getElementById("hwHomeUs")?.value || "4000", 10),
    f1UdpPort: parseInt(document.getElementById("udpPortInput")?.value || "4123", 10),
    normalPositionRad: parseFloat(document.getElementById("hwNormalRad")?.value || "0.10"),
    basePositionRad: parseFloat(document.getElementById("hwBaseRad")?.value || "-0.45"),
  });
}

function onMockFaultChange() {
  sendAppAction("configure_mock_f1", {
    forceInvalid: Boolean(document.getElementById("mockForceInvalidToggle")?.checked),
    forceDnf: Boolean(document.getElementById("mockForceDnfToggle")?.checked),
  });
}

function saveSessionParams() {
  sendAppAction("update_hud_settings", {
    targetLaps: parseInt(document.getElementById("targetLapsInput")?.value || "3", 10),
    slotDurationSec: parseInt(document.getElementById("slotDurationInput")?.value || "300", 10),
    changeoverSec: parseInt(document.getElementById("changeoverSecInput")?.value || "60", 10),
    activeTrack: (document.getElementById("activeTrackSelect")?.value || "").trim(),
    overlayCountdownSec: parseInt(document.getElementById("overlayCountdownInput")?.value || "10", 10),
    endScreenDurationSec: parseInt(document.getElementById("endScreenDurationInput")?.value || "15", 10),
    countOutLap: Boolean(document.getElementById("countOutLapToggle")?.checked),
    allowInvalidLapsInLeaderboard: Boolean(document.getElementById("allowInvalidLapsToggle")?.checked),
    autoEspStopOnComplete: Boolean(document.getElementById("autoEspStopToggle")?.checked),
  });
}

function copyTextToClipboard(text, successMsg) {
  if (!text) return;
  if (navigator.clipboard && navigator.clipboard.writeText) {
    navigator.clipboard.writeText(text).then(() => showToast(successMsg)).catch(() => showToast(text));
  } else {
    showToast(text);
  }
}

function copyCheckinUrl() {
  const txt = document.getElementById("ngrokUrlText")?.textContent?.trim();
  copyTextToClipboard(txt, "Check-in URL kopiert");
}

function copyTvUrl() {
  const tvUrl = `${location.origin}/tv`;
  copyTextToClipboard(tvUrl, "Stand-TV URL kopiert");
}

function syncHudPods() {
  sendAppAction("update_hud_settings", {
    hudDeltaReference: document.getElementById("hudDeltaRefSelect")?.value || "session_best",
    hudShowBestRecord: Boolean(document.getElementById("hudPodRecord")?.checked),
    hudShowCenterTiming: Boolean(document.getElementById("hudPodCenter")?.checked),
    hudShowHexaStatus: Boolean(document.getElementById("hudPodStatus")?.checked),
    hudShowLeftSectorsG: Boolean(document.getElementById("hudPodLeft")?.checked),
    hudShowRightTelemetry: Boolean(document.getElementById("hudPodRight")?.checked),
  });
}

function syncBoothDisplaySettings() {
  sendAppAction("update_hud_settings", {
    operatingMode: document.getElementById("operatingModeSelect")?.value || "MESSE",
    checkinEnabled: Boolean(document.getElementById("checkinEnabledToggle")?.checked),
  });
}

function submitNewQueueDriver() {
  const nameEl = document.getElementById("dbNewDriverName");
  const nickname = nameEl ? nameEl.value.trim() : "";
  if (!nickname) {
    showToast("Bitte einen Fahrernamen eingeben");
    return;
  }
  const preset = document.getElementById("dbNewDriverPreset")?.value || "Standard";
  const isVip = Boolean(document.getElementById("dbNewDriverVipToggle")?.checked);
  sendAppAction("queue_add_driver", { nickname, experiencePreset: preset, isVip });
  nameEl.value = "";
  setChecked("dbNewDriverVipToggle", false);
}

function callDriverByIdAction(entryId) {
  sendAppAction("queue_call_id", { entryId });
}

function startDriverByIdAction(entryId) {
  sendAppAction("queue_start_id", { entryId });
}

function completeDriverByIdAction(entryId) {
  sendAppAction("queue_complete_id", { entryId });
}

function moveDriverOrderAction(entryId, direction) {
  sendAppAction("queue_move_id", { entryId, direction });
}

function changeDriverPresetAction(entryId, presetName) {
  sendAppAction("queue_update_preset", { entryId, presetName });
}

function requeueDriverAction(entryId) {
  sendAppAction("queue_requeue_id", { entryId });
}

function removeDriverAction(entryId) {
  sendAppAction("queue_noshow_id", { entryId });
}

function exportDatabaseCsv() {
  window.open(`/api/admin/export.csv?admin_token=${encodeURIComponent(ADMIN_TOKEN)}`, "_blank");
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

function exportConfigJson() {
  window.open(`/api/app/config.json?admin_token=${encodeURIComponent(ADMIN_TOKEN)}`, "_blank");
}

async function importConfigJson(input) {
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

/* ============================================================================
   3D STEWART HEXAPOD CANVAS RENDERER
   ============================================================================ */

function renderHexapod3D(pose, anglesRad) {
  const canvas = document.getElementById("hexapodCanvas");
  if (!canvas) return;
  const ctx = canvas.getContext("2d");
  const w = canvas.width;
  const h = canvas.height;
  ctx.clearRect(0, 0, w, h);

  const brand = getComputedStyle(document.body).getPropertyValue("--color-brand").trim() || "#a855f7";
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
  ctx.lineWidth = 2.5;
  ctx.shadowColor = brand;
  ctx.shadowBlur = 12;
  drawPolygon(ctx, topProj);
  ctx.shadowBlur = 0;

  topProj.forEach(([px, py], i) => {
    ctx.fillStyle = (anglesRad[i] || 0) > 0.25 ? brand : "#f8fafc";
    ctx.beginPath();
    ctx.arc(px, py, 3.8, 0, Math.PI * 2);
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

/* ============================================================================
   WEBSOCKET CONNECTION & BOOTSTRAP
   ============================================================================ */

function renderTournamentPanel(trn) {
  const host = document.getElementById("trnBracketSvgHost");
  if (!trn || !trn.active) {
    setText("trnStatusBadge", "KEIN TURNIER");
    setText("trnSummaryMeta", "Noch kein Turnier angelegt");
    setText("trnNextCtaBtn", "Nächsten Lauf starten");
    if (host && window.HexaTournamentUI) window.HexaTournamentUI.renderBracketSvg(host, trn);
    return;
  }
  setText("trnStatusBadge", `${trn.formatLabel} · ${trn.status}`);
  setText("trnSummaryMeta", `${trn.name} · ${(trn.participants || []).length} Teilnehmer · Preset Lock: ${trn.lockedPreset}`);
  setText("trnNextCtaBtn", trn.ctaLabel || "Nächsten Lauf starten");
  if (trn.activeHeat && trn.activeHeat.participant) {
    const oppTxt = trn.activeHeat.opponentGhost ? ` · Hot-Seat Ghost: ${trn.activeHeat.opponentGhost.nickname}` : "";
    setText("trnActiveHeatHint", `Aktiver Lauf: ${trn.activeHeat.participant.nickname}${oppTxt}`);
  } else {
    setText("trnActiveHeatHint", "Bereit — grünen Start-Button klicken");
  }
  if (host && window.HexaTournamentUI) {
    window.HexaTournamentUI.renderBracketSvg(host, trn);
  }
}

async function createTournamentAction() {
  const reqTeam = Boolean(document.getElementById("trnReqTeamToggle")?.checked);
  await sendAppAction("tournament_create", {
    name: document.getElementById("trnNameInput")?.value || "HEXADRIVE Cup",
    format: document.getElementById("trnFormatSelect")?.value || "QUALI_KO",
    bracketSize: parseInt(document.getElementById("trnSizeSelect")?.value || "8", 10),
    lockedPreset: document.getElementById("trnPresetSelect")?.value || "Standard",
    trackLimitRule: document.getElementById("trnRuleSelect")?.value || "PENALTY_2S",
    lapsPerRun: parseInt(document.getElementById("trnLapsInput")?.value || "2", 10),
    requireTeam: reqTeam,
    requireClass: reqTeam,
    activateMode: true,
  });
}

async function registerTournamentPlayerAction() {
  const nickEl = document.getElementById("trnAddNick");
  const teamEl = document.getElementById("trnAddTeam");
  const nickname = (nickEl?.value || "").trim();
  if (!nickname) {
    showToast("Bitte Fahrer-Nickname eingeben");
    return;
  }
  await sendAppAction("tournament_register", { nickname, schoolClass: (teamEl?.value || "").trim(), teamName: (teamEl?.value || "").trim() });
  if (nickEl) nickEl.value = "";
}

async function submitTournamentResultAction(isValid) {
  const lapStr = (document.getElementById("trnResultLapInput")?.value || "").trim() || "1:15.200";
  await sendAppAction("tournament_submit_result", { lapTimeStr: lapStr, isValid });
}

async function rerunActiveMatchAction() {
  const trn = latestState?.tournament;
  const activeId = trn?.activeMatch?.id || trn?.activeHeat?.matchId;
  if (!activeId) {
    showToast("Kein aktives Match zum Wiederholen ausgewählt");
    return;
  }
  await sendAppAction("tournament_rerun_match", { matchId: activeId });
}

function renderPreFlightAndPause(preFlight, pause, settings) {
  if (pause) {
    setText("pauseCountdownLbl", pause.active ? `PAUSE ${pause.countdownFormatted}` : "KEINE PAUSE");
    setChecked("pauseAllowCheckin", pause.allowCheckin !== false);
  }
  if (settings && settings.operatorHotkeysEnabled !== undefined) {
    setChecked("hotkeysToggle", settings.operatorHotkeysEnabled);
  }
  const grid = document.getElementById("preFlightChecksGrid");
  if (preFlight && grid) {
    setText("preFlightBadge", preFlight.status || "BEREIT");
    grid.innerHTML = (preFlight.checks || []).map((c) => `
      <div class="stat-tile" style="padding:0.45rem 0.6rem; border-color:${c.ok ? '#10b981' : '#ef4444'};">
        <div class="font-mono" style="font-weight:700; color:${c.ok ? '#10b981' : '#ef4444'};">${c.ok ? '✓' : '✕'} ${escapeHtml(c.label)}</div>
        <div style="font-size:0.72rem; color:var(--color-text-muted);">${escapeHtml(c.detail)}</div>
      </div>
    `).join("");
  }
}

async function startPauseAction(fixedMinutes = null) {
  const mins = fixedMinutes !== null ? fixedMinutes : parseFloat(document.getElementById("pauseCustomMins")?.value || "10");
  const reason = (document.getElementById("pauseReasonInput")?.value || "").trim();
  const allowCheckin = Boolean(document.getElementById("pauseAllowCheckin")?.checked);
  await sendAppAction("set_pause", { active: true, durationMinutes: mins, reason, allowCheckin });
}

async function changeDriverLiveAction(entryId, nickname, presetName) {
  await sendAppAction("update_driver_live", { entryId, nickname, experiencePreset: presetName });
}

async function editDriverNickPrompt(entryId, curNick) {
  const next = prompt("Neuer Fahrer-Nickname:", curNick || "");
  if (next && next.trim() && next.trim() !== curNick) {
    await changeDriverLiveAction(entryId, next.trim(), null);
  }
}

async function syncHotkeysSetting() {
  await sendAppAction("update_hud_settings", { operatorHotkeysEnabled: Boolean(document.getElementById("hotkeysToggle")?.checked) });
}

window.addEventListener("keydown", (evt) => {
  if (window.HexaTutorial && window.HexaTutorial.isActive()) return;
  const enabled = latestState?.settings?.operatorHotkeysEnabled !== false;
  if (!enabled) return;
  const tag = (evt.target && evt.target.tagName) || "";
  if (["INPUT", "SELECT", "TEXTAREA"].includes(tag)) return;
  if (evt.key === "F8") { evt.preventDefault(); sendAppAction("session_prepare_next"); }
  else if (evt.key === "F9") { evt.preventDefault(); sendAppAction("session_confirm"); }
  else if (evt.key === "F10") { evt.preventDefault(); startPauseAction(5); }
  else if (evt.key === "F12") { evt.preventDefault(); handleEstopButton(); }
});

function connectAppWebSocket() {
  if (wsReconnectTimerId) {
    clearTimeout(wsReconnectTimerId);
    wsReconnectTimerId = null;
  }
  if (wsHeartbeatTimerId) {
    clearInterval(wsHeartbeatTimerId);
    wsHeartbeatTimerId = null;
  }
  if (wsSocket && (wsSocket.readyState === WebSocket.OPEN || wsSocket.readyState === WebSocket.CONNECTING)) {
    try { wsSocket.close(); } catch (_err) {}
  }

  const proto = location.protocol === "https:" ? "wss" : "ws";
  const url = `${proto}://${location.host}/ws/app?admin_token=${encodeURIComponent(ADMIN_TOKEN)}`;
  setServerConnectionStatus(false, "SERVER: VERBINDE");
  wsSocket = new WebSocket(url);

  wsSocket.onopen = () => {
    setServerConnectionStatus(true, "SERVER: LIVE");
    wsHeartbeatTimerId = setInterval(() => {
      if (wsSocket && wsSocket.readyState === WebSocket.OPEN) {
        try { wsSocket.send("ping"); } catch (_err) {}
      }
    }, 15000);
  };

  wsSocket.onmessage = (evt) => {
    if (evt.data === "pong") return;
    let msg;
    try {
      msg = JSON.parse(evt.data);
    } catch (parseErr) {
      console.error("[HEXADRIVE WS JSON]", parseErr);
      return;
    }
    try {
      if (msg.type === "app_state" && msg.data) {
        applyFullState(msg.data);
      } else if (msg.type === "app_telemetry" && msg.data) {
        requestAnimationFrame(() => {
          try {
            applyFastTelemetry(msg.data);
          } catch (telErr) {
            console.error("[HEXADRIVE Telemetry Render]", telErr);
          }
        });
      }
    } catch (renderErr) {
      console.error("[HEXADRIVE WS Render]", renderErr);
    }
  };

  wsSocket.onerror = (err) => {
    console.warn("[HEXADRIVE WS Error]", err);
    setServerConnectionStatus(false, "SERVER: STÖRUNG");
  };

  wsSocket.onclose = (evt) => {
    if (wsHeartbeatTimerId) {
      clearInterval(wsHeartbeatTimerId);
      wsHeartbeatTimerId = null;
    }
    if (evt && evt.code === 4001) {
      setServerConnectionStatus(false, "SERVER: AUTH");
      showToast("Admin-Token abgelaufen — Seite bitte neu laden");
      return;
    }
    setServerConnectionStatus(false, "SERVER: VERBINDE...");
    wsReconnectTimerId = setTimeout(connectAppWebSocket, 1500);
  };
}

document.addEventListener("DOMContentLoaded", async () => {
  applyTheme(localStorage.getItem(THEME_STORAGE_KEY) || "");
  applyLayout(localStorage.getItem(LAYOUT_STORAGE_KEY) || "layout-1");
  applyUiBlur(localStorage.getItem(BLUR_STORAGE_KEY) || "20");
  toggleUiAnimations(localStorage.getItem(ANIM_STORAGE_KEY) !== "0");
  buildDynamicControls();
  if (window.HexaTrackMapRenderer) {
    window.HexaTrackMapRenderer.attach("dashTrackMapCanvas");
  }
  if (window.HexaDigitalTwin) {
    window.HexaDigitalTwin.mount("devSimRoot", { standalone: false, adminToken: ADMIN_TOKEN });
  }

  ["simtools", "messe", "database", "settings"].forEach((group) => {
    const saved = localStorage.getItem(`${SUBTAB_STORAGE_PREFIX}${group}`);
    if (saved) switchSubTab(group, saved);
  });

  document.querySelectorAll("#app-nav .nav-item[data-tab]").forEach((btn) => {
    btn.addEventListener("click", () => switchTab(btn.dataset.tab));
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

  const initialJsonEl = document.getElementById("initialAppState");
  if (initialJsonEl && initialJsonEl.textContent.trim()) {
    try {
      applyFullState(JSON.parse(initialJsonEl.textContent));
    } catch (initErr) {
      console.error("[HEXADRIVE Initial State]", initErr);
    }
  }

  try {
    const res = await fetch(`/api/app/state?admin_token=${encodeURIComponent(ADMIN_TOKEN)}`, { credentials: "same-origin" });
    if (res.ok) {
      applyFullState(await res.json());
      setServerConnectionStatus(true, "SERVER: LIVE");
    } else {
      console.warn("[HEXADRIVE Initial Fetch] HTTP", res.status);
      setServerConnectionStatus(false, `SERVER: HTTP ${res.status}`);
    }
  } catch (fetchErr) {
    console.error("[HEXADRIVE Initial Fetch]", fetchErr);
    setServerConnectionStatus(false, "SERVER: OFFLINE");
  }

  connectAppWebSocket();
});
