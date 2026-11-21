/**
 * HEXADRIVE Interactive Spotlight-Guided App Tutorial
 * Automatically navigates through all tabs, sub-tabs, and core controls in /app,
 * highlighting live DOM elements with a dim spotlight backdrop and Holo-Glass card.
 */
(function (global) {
  "use strict";

  const STORAGE_COMPLETED_KEY = "hexadrive_tutorial_completed";

  const TUTORIAL_STEPS = [
    {
      tab: "tabDashboard",
      selector: "#app-nav",
      area: "Navigation",
      title: "1. Hauptnavigation & Übersicht",
      body: "Über die linke Seitenleiste erreichst du alle 7 Arbeitsbereiche von HEXADRIVE in einem einzigen Klick.",
      bullets: [
        "Dashboard: Live-Überblick, Spielwahl, Fahrer-Leiste & 2D Streckenkarte",
        "SimTools Studio: Hardware-Ports, Presets, 6DoF Tuning, 3D & Konsole",
        "Messe & HUD / Datenbank / Turnier: Event-Ablauf, Queue, Pause & K.O.-Baum",
        "Digital Twin / Settings: 1:1 Simulator-Teststand, Dual-Themes & dieses Tutorial",
      ],
    },
    {
      tab: "tabDashboard",
      selector: "#headerStatusWrap",
      area: "Globaler Header",
      title: "2. System-Status & MESSE / FREIZEIT",
      body: "Oben rechts bleibt der Header bewusst aufgeräumt — alle Detail-Telemetrien liegen ordentlich im kompakten Status-Menü.",
      bullets: [
        "Klick/Hover auf Status-Pill: Zeigt Webserver, COM-Port, ESP32-Zustand, UDP-Hz, Watchdog & Phase",
        "Warnlampen: Bei Not-Stopp oder Watchdog-Alarm färbt sich die Pill sofort rot/amber",
        "Schalter MESSE / FREIZEIT: Wechselt mit 1 Klick zwischen Event-Queue und freiem Fahren",
      ],
    },
    {
      tab: "tabDashboard",
      selector: "#dashHeroCardsGrid",
      area: "Dashboard",
      title: "3. Dashboard: Spiel, 6DoF Engine & Preset",
      body: "Die drei Hauptkarten steuern Quelle, Bewegung und Intensität des Simulators.",
      bullets: [
        "Spiel-Karte: Wechsle zwischen F1 24/23, ACC, EA Sports WRC, Forza oder Generic UDP + Mock-Test",
        "6DoF Motion Engine: START fährt die Plattform hoch (Homing), PARK fährt sanft in Einstiegsposition",
        "Preset-Karte: Wähle Sanft / Besucher, Standard, Intensiv / Racer oder Ferner Modus",
      ],
    },
    {
      tab: "tabDashboard",
      selector: "#dashDriverBar",
      area: "Dashboard",
      title: "4. Fahrer-Steuerleiste (Nächster & Bestätigen)",
      body: "Hier bedienst du im Messe-Alltag den aktuellen Fahrer in Sekunden.",
      bullets: [
        "Nächster: Holt den ersten Wartenden aus der Queue und öffnet das Begrüßungs-Overlay",
        "Bestätigen: Bestätigt stellvertretend Profilwahl oder Briefing, falls der Gast kein Lenkrad drückt",
        "Beenden & 2D Karte: Parkt sauber in IDLE oder springt direkt zur Live-Streckenkarte",
      ],
    },
    {
      tab: "tabMesse",
      subTabGroup: "messe",
      subTab: "messeSubTrackMap",
      selector: "#dashTrackMapCard",
      area: "Messe & Betrieb · 2/4",
      title: "5. Live 2D Streckenkarte & Battle-Zoom",
      body: "Lernt automatisch aus mehreren echten Fahrten die Streckenform inklusive Ausreißer-Filter (±25 m).",
      bullets: [
        "Grüner Punkt = Aktiver Fahrer · Blauer Punkt = Tagesrekord oder 1v1 Ghost-Gegner",
        "Oben links: Live-Zeitdelta und realer Abstand in Metern",
        "Rechts oben: Dynamische ±120m Battle-Zoom Lupe + 1-Klick Demo-Spur zum Testen",
      ],
    },
    {
      tab: "tabSimtools",
      subTabGroup: "simtools",
      subTab: "simSubHardware",
      selector: "#simSubHardware",
      area: "SimTools Studio · 1/4",
      title: "6. SimTools: ESP32 Ports, Multi-Game & Timings",
      body: "Konfiguriere die USB-Verbindung zum ESP32 sowie den UDP/Shared-Memory-Empfänger deines Rennspiels.",
      bullets: [
        "Ports scannen / Verbinden: COM-Port, Baudrate (115200) und Auto-Reconnect",
        "Aktives Spiel & Mock-F1: Inklusive Fehlersimulation (Ungültige Runde / DNF) für Trockentests",
        "Stepper-Timings (µs): Live an den ESP32 senden — ganz ohne Firmware neu zu flashen",
      ],
    },
    {
      tab: "tabSimtools",
      subTabGroup: "simtools",
      subTab: "simSubPresets",
      selector: "#simSubPresets",
      area: "SimTools Studio · 2/4",
      title: "7. Presets, 50:1 Motor-Speed & Kinder-Schutz",
      body: "Jedes Fahrer-Preset speichert eigene Motor-Geschwindigkeiten, Schutzfilter und Achs-Gains.",
      bullets: [
        "Motor-Speed & Transit (µs): Sanft langsam für Besucher, extrem agil im Fernen Modus (Cap 90°/s)",
        "Anti-Oscillation & Anti-Pogo: Dämpfen automatisches Lenk-Pendeln und Gas/Bremse-Aufschwingen bei Kindern",
        "Washout, Road/Curb & RPM: Führen Dauer-G zurück und ergänzen Kerb-/Motorgefühl",
      ],
    },
    {
      tab: "tabSimtools",
      subTabGroup: "simtools",
      subTab: "simSubManual",
      selector: "#simSubManual",
      area: "SimTools Studio · 3/4",
      title: "8. 3D Hexapod, Test-Manöver & Sinus-Generator",
      body: "Prüfe die inverse Kinematik und fahre gezielte Testbewegungen sicher vom PC aus.",
      bullets: [
        "3D Vorschau: Per Maus drehbar, zeigt Live-Kurbelwinkel der 6 Arme",
        "Schnell-Manöver & Sollpose: Vollbremsung, Kurven, Hub oder exakte ±cm/° Schieber",
        "Sinus-Generator & Einzelmotoren M1–M6: Dauerschwingung oder gezieltes Bewegen einzelner Aktuatoren",
      ],
    },
    {
      tab: "tabSimtools",
      subTabGroup: "simtools",
      subTab: "simSubDebug",
      selector: "#simSubDebug",
      area: "SimTools Studio · 4/4",
      title: "9. Debugging, Induktiv-Sensoren & Konsole",
      body: "Alle Hard- und Software-Diagnosen an einem Ort für Techniker.",
      bullets: [
        "Induktive Endschalter H1–H6: Zeigen Homing-Treffer direkt aus dem ESP32 STAT:-Paket",
        "Soll- vs. Ist-Balken: Vergleichen berechnete Winkel mit realem Schrittmotor-Fortschritt",
        "CSV-Logger & ASCII-Konsole: Daten aufzeichnen oder Rohbefehle wie S500X/CSTATX absetzen",
      ],
    },
    {
      tab: "tabMesse",
      subTabGroup: "messe",
      subTab: "messeSubSession",
      selector: "#messeSubSession",
      area: "Messe & Betrieb · 1/3",
      title: "10. Messe Session-Autopilot & „Später & Nächsten“",
      body: "Automatisiert den kompletten Ablauf vom Gast-Aufruf bis zur Bestzeiten-Wertung.",
      bullets: [
        "5-Phasen-Stepper (IDLE -> AUFGERUFEN -> BRIEFING -> FAHRT AKTIV -> PARKEN)",
        "Später & Nächsten laden: Überspringt verspätete Gäste mit 1 Klick ohne Verlust ihres Platzes",
        "Runden-, Zeit-, Strecken- und Auto-Park-Vorgaben lassen sich jederzeit speichern",
      ],
    },
    {
      tab: "tabMesse",
      subTabGroup: "messe",
      subTab: "messeSubSession",
      selector: "#messePausePreflightRow",
      area: "Messe & Betrieb · 1/3",
      title: "11. Variable Standpause, Hotkeys & Pre-Flight Check",
      body: "Alles für geordnete Pausen und einen sicheren Start am Morgen.",
      bullets: [
        "Variable Standpause: 5/10/15/30 Min oder 1–120 Min frei mit Live-Countdown auf TV & Handy",
        "10s Pre-Flight Check: Prüft ESP32, 6x Sensoren, UDP & MOZA + sendet 4s Test-Manöver zur Freigabe",
        "Hotkeys F8–F12: F8 Nächster · F9 Bestätigen · F10 5-Min-Pause · F12 Not-Stopp (hier abschaltbar)",
      ],
    },
    {
      tab: "tabMesse",
      subTabGroup: "messe",
      subTab: "messeSubHud",
      selector: "#messeSubHud",
      area: "Messe & Betrieb · 2/3",
      title: "12. Win32 In-Game Cockpit HUD Overlay",
      body: "Blendet gestochen scharfe Telemetrie-Widgets und Vollbild-Willkommen direkt über dem Spiel ein.",
      bullets: [
        "Overlay sichtbar: Schaltet das klick-transparente Windows ULW_ALPHA Overlay ein/aus",
        "Live Delta Referenz: Vergleich gegen Stand-Tagesrekord oder eigene Bestrunde",
        "Alle 5 HUD-Zonen (Timing, Sektoren/G, Gang/RPM, Rekord, Status) einzeln aktivierbar",
      ],
    },
    {
      tab: "tabMesse",
      subTabGroup: "messe",
      subTab: "messeSubDisplays",
      selector: "#messeSubDisplays",
      area: "Messe & Betrieb · 3/3",
      title: "13. QR Check-in, Ngrok, Stand-TV & Betriebsmodi",
      body: "Verbindet Smartphones der Besucher und den zweiten Messe-Monitor automatisch.",
      bullets: [
        "Live-QR & Ngrok: Öffentliche Check-in URL erkennen, kopieren oder direkt testen",
        "Stand-TV (/tv) & Online Web-Panel (/): Direktlinks inklusive Auto-Admin-Token",
        "Betriebsmodus: Wechsle zwischen MESSE, TURNIER, FREE_PLAY oder WARTUNG",
      ],
    },
    {
      tab: "tabDatabase",
      subTabGroup: "database",
      subTab: "dbSubQueue",
      selector: "#dbSubQueue",
      area: "Datenbank & Queue · 1/3",
      title: "14. Datenbank: Queue, VIP, Live-Edit & „Am Stand ✓“",
      body: "Verwalte die SQLite-Warteschlange in Echtzeit — perfekt auch für spontane Walk-in Gäste.",
      bullets: [
        "Schnelleintrag: Fahrer mit Preset und optionalem VIP #1 Priority direkt einbuchen",
        "Live-Edit & Sortierung: Nickname/Preset sofort im Betrieb ändern oder ↑/↓ schieben",
        "Handy-Ping „Am Stand ✓“: Grün markierte Gäste stehen bereits direkt vor dem Simulator",
      ],
    },
    {
      tab: "tabDatabase",
      subTabGroup: "database",
      subTab: "dbSubMaintenance",
      selector: "#dbSubMaintenance",
      area: "Datenbank & Queue · 3/3",
      title: "15. Tagesstatistik, CSV-Export & DSGVO-Cleanup",
      body: "Live-Auswertung des Event-Tags und datenschutzkonformes Aufräumen auf Knopfdruck.",
      bullets: [
        "Tages-KPIs: Wartende, Abgeschlossene, Gesamtkilometer und Durchsatz (Fahrer/h)",
        "CSV Export: Lädt alle Fahrten und Bestzeiten sauber als UTF-8 Tabelle herunter",
        "DSGVO Anonymisierung: Entfernt Telefon/E-Mail/IPs, behält aber alle Leaderboard-Rekorde",
      ],
    },
    {
      tab: "tabTournament",
      selector: "#tabTournament",
      area: "Turnier & K.O.",
      title: "16. Eigenständiger Turnier-Modus & SVG Turnierbaum",
      body: "Komplett unabhängig vom Messe-Betrieb für Schul-Cups, Events und 1v1 Duelle.",
      bullets: [
        "6 Formate: Quali+K.O., Direktes 1v1 K.O., Time-Attack, Schulklassen/Team-Cup, Eliminator, King of the Hill",
        "Locked Preset & Track-Limit Regeln (+2s Strafe oder DQ) garantieren 100% Chancengleichheit",
        "1-Klick Start-Button oben rechts, 1v1 Hot-Seat Ghost Duell, Re-Run und Live SVG-Turnierbaum",
      ],
    },
    {
      tab: "tabDevSim",
      selector: "#tabDevSim",
      area: "Digital Twin",
      title: "17. 1:1 Digital Twin & Entwickler-Simulator",
      body: "Teste Hardware, ESP32-Zustände und Telemetrie 1:1 am PC — ganz ohne echte Motoren zu bewegen.",
      bullets: [
        "Isolated Sandbox vs. Full System Bridge: Trockentest oder Live-Kopplung ins Gesamtsystem",
        "Virtueller Schaltschrank: Pilz-Not-Aus (GPIO 21), START/STOP-Taster & 6 Induktiv-Sensor-Faults",
        "A/B Ghost Wireframe, Multi-Game Autopilot, CSV-Replay, 6-Kanal Oszilloskop, Step-Loss-Wächter & E2E-Tests",
      ],
    },
    {
      tab: "tabSettings",
      subTabGroup: "settings",
      subTab: "setSubAppearance",
      selector: "#setTutorialCard",
      area: "Settings & Sicherheit",
      title: "18. Settings, Dual-Themes, Backup & NOT-STOPP",
      body: "Passe Desktop-App und Besucher-Webseiten getrennt an dein Event-Branding an — und finde Hilfe jederzeit hier.",
      bullets: [
        "Dual-Themes: Desktop-App (/app) + Logo/Taskbar/Fenster & Website/TV/Handy sind unabhängig anpassbar",
        "1-PC Test- & Demo-Labor (Sub-Tab 4): Simuliert Messe, Turnier & Handys komplett ohne Telefone",
        "Links ganz unten leuchtet immer der rote NOT-STOPP — im Notfall jederzeit sofort drücken!",
      ],
    },
  ];

  let overlayEl = null;
  let clickShieldEl = null;
  let spotlightEl = null;
  let cardEl = null;
  let currentIdx = -1;
  let active = false;
  let settleTimerA = null;
  let settleTimerB = null;

  function ensureDom() {
    if (overlayEl) return;
    overlayEl = document.createElement("div");
    overlayEl.id = "hexaTutorialLayer";
    overlayEl.className = "hexa-tut-layer hidden";
    overlayEl.setAttribute("role", "dialog");
    overlayEl.setAttribute("aria-modal", "true");
    overlayEl.setAttribute("aria-label", "HEXADRIVE Interaktives Tutorial");

    clickShieldEl = document.createElement("div");
    clickShieldEl.className = "hexa-tut-click-shield";

    spotlightEl = document.createElement("div");
    spotlightEl.id = "hexaTutorialSpotlight";
    spotlightEl.className = "hexa-tut-spotlight";

    cardEl = document.createElement("div");
    cardEl.id = "hexaTutorialCard";
    cardEl.className = "hexa-tut-card";

    overlayEl.appendChild(clickShieldEl);
    overlayEl.appendChild(spotlightEl);
    overlayEl.appendChild(cardEl);
    document.body.appendChild(overlayEl);

    window.addEventListener("resize", () => {
      if (active) positionCurrentTarget(false);
    });
    window.addEventListener("keydown", onKeyDown, true);
  }

  function onKeyDown(evt) {
    if (!active) return;
    if (evt.key === "Escape") {
      evt.preventDefault();
      evt.stopPropagation();
      stop(false);
    } else if (evt.key === "ArrowRight" || evt.key === "Enter") {
      evt.preventDefault();
      evt.stopPropagation();
      next();
    } else if (evt.key === "ArrowLeft") {
      evt.preventDefault();
      evt.stopPropagation();
      prev();
    }
  }

  function updateStatusBadge() {
    const pill = document.getElementById("tutorialStatusPill");
    if (!pill) return;
    const done = localStorage.getItem(STORAGE_COMPLETED_KEY) === "1";
    pill.textContent = done
      ? `${TUTORIAL_STEPS.length} Schritte · Abgeschlossen ✓`
      : `${TUTORIAL_STEPS.length} Schritte · Bereit`;
  }

  function esc(str) {
    return String(str ?? "").replace(/[&<>"']/g, (ch) => ({
      "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;",
    }[ch]));
  }

  function getTargetElement(step) {
    if (!step) return null;
    if (step.selector) {
      const node = document.querySelector(step.selector);
      if (node) return node;
    }
    if (step.tab) {
      return document.getElementById(step.tab);
    }
    return document.querySelector(".view-panel.active");
  }

  function positionCardRelativeToRect(rect) {
    if (!cardEl) return;
    const vw = window.innerWidth;
    const vh = window.innerHeight;
    const cardRect = cardEl.getBoundingClientRect();
    const cw = cardRect.width || Math.min(440, vw - 24);
    const ch = cardRect.height || 280;
    const gap = 16;
    const pad = 12;

    let top;
    let left;

    // Prefer right side if target is narrow/left-aligned (e.g. sidebar)
    if (rect.width < vw * 0.42 && rect.right + gap + cw <= vw - pad) {
      left = rect.right + gap;
      top = Math.max(pad, Math.min(vh - ch - pad, rect.top + 12));
    } else if (rect.bottom + gap + ch <= vh - pad) {
      top = rect.bottom + gap;
      left = Math.max(pad, Math.min(vw - cw - pad, rect.left + (rect.width - cw) * 0.5));
    } else if (rect.top - gap - ch >= pad) {
      top = rect.top - gap - ch;
      left = Math.max(pad, Math.min(vw - cw - pad, rect.left + (rect.width - cw) * 0.5));
    } else {
      // Target fills vertical viewport: dock floating card neatly bottom-right
      top = Math.max(pad, vh - ch - 18);
      left = Math.max(pad, vw - cw - 18);
    }

    cardEl.style.top = `${Math.round(top)}px`;
    cardEl.style.left = `${Math.round(left)}px`;
  }

  function positionCurrentTarget(shouldScroll) {
    if (!active || currentIdx < 0 || currentIdx >= TUTORIAL_STEPS.length) return;
    const step = TUTORIAL_STEPS[currentIdx];
    const targetEl = getTargetElement(step);
    if (!targetEl || !spotlightEl) return;

    if (shouldScroll && typeof targetEl.scrollIntoView === "function") {
      try {
        targetEl.scrollIntoView({ behavior: "smooth", block: "center", inline: "nearest" });
      } catch (_err) {
        targetEl.scrollIntoView();
      }
    }

    const rawRect = targetEl.getBoundingClientRect();
    const vw = window.innerWidth;
    const vh = window.innerHeight;
    const pad = 6;
    const top = Math.max(4, Math.min(vh - 40, rawRect.top - pad));
    const left = Math.max(4, Math.min(vw - 60, rawRect.left - pad));
    const bottom = Math.min(vh - 4, rawRect.bottom + pad);
    const right = Math.min(vw - 4, rawRect.right + pad);
    const width = Math.max(48, right - left);
    const height = Math.max(36, bottom - top);

    spotlightEl.style.top = `${Math.round(top)}px`;
    spotlightEl.style.left = `${Math.round(left)}px`;
    spotlightEl.style.width = `${Math.round(width)}px`;
    spotlightEl.style.height = `${Math.round(height)}px`;

    positionCardRelativeToRect({ top, left, right: left + width, bottom: top + height, width, height });
  }

  function renderCard(idx) {
    const step = TUTORIAL_STEPS[idx];
    const total = TUTORIAL_STEPS.length;
    const pct = Math.round(((idx + 1) / total) * 100);
    const isLast = idx === total - 1;

    const dotsHtml = TUTORIAL_STEPS.map((_, i) => `
      <button type="button" class="hexa-tut-dot${i === idx ? " active" : ""}"
        aria-label="Schritt ${i + 1}" title="Schritt ${i + 1}"
        onclick="window.HexaTutorial.goToStep(${i})"></button>
    `).join("");

    const bulletsHtml = (step.bullets || []).length
      ? `<div class="hexa-tut-tip"><strong>Wichtige Funktionen:</strong><ul>${step.bullets.map((b) => `<li>${esc(b)}</li>`).join("")}</ul></div>`
      : "";

    cardEl.innerHTML = `
      <div class="hexa-tut-head">
        <span class="hexa-tut-kicker font-mono">${esc(step.area)}</span>
        <span class="header-sub-pill font-mono">Schritt ${idx + 1} / ${total}</span>
      </div>
      <div class="hexa-tut-progress-track">
        <div class="hexa-tut-progress-fill" style="width:${pct}%"></div>
      </div>
      <h4 class="hexa-tut-title">${esc(step.title)}</h4>
      <p class="hexa-tut-body">${esc(step.body)}</p>
      ${bulletsHtml}
      <div class="hexa-tut-footer">
        <button type="button" class="btn-glass btn-sm" onclick="window.HexaTutorial.stop(false)">Beenden</button>
        <div class="hexa-tut-dots">${dotsHtml}</div>
        <div style="display:flex; gap:0.45rem;">
          <button type="button" class="btn-glass btn-sm" ${idx === 0 ? "disabled style='opacity:0.45; cursor:default;'" : ""}
            onclick="window.HexaTutorial.prev()">Zurück</button>
          <button type="button" class="btn-glass btn-accent btn-sm" onclick="window.HexaTutorial.next()">
            ${isLast ? "Abschließen ✓" : "Weiter"}
          </button>
        </div>
      </div>
    `;
  }

  function goToStep(idx) {
    ensureDom();
    if (idx < 0 || idx >= TUTORIAL_STEPS.length) {
      stop(idx >= TUTORIAL_STEPS.length);
      return;
    }

    currentIdx = idx;
    active = true;
    const step = TUTORIAL_STEPS[idx];

    if (typeof global.switchTab === "function" && step.tab) {
      global.switchTab(step.tab);
    }
    if (typeof global.switchSubTab === "function" && step.subTabGroup && step.subTab) {
      global.switchSubTab(step.subTabGroup, step.subTab);
    }

    overlayEl.classList.remove("hidden");
    renderCard(idx);

    if (settleTimerA) clearTimeout(settleTimerA);
    if (settleTimerB) clearTimeout(settleTimerB);
    requestAnimationFrame(() => {
      positionCurrentTarget(true);
      settleTimerA = setTimeout(() => positionCurrentTarget(false), 120);
      settleTimerB = setTimeout(() => positionCurrentTarget(false), 320);
    });
  }

  function start(startIdx = 0) {
    goToStep(startIdx);
  }

  function next() {
    if (!active) return;
    if (currentIdx + 1 >= TUTORIAL_STEPS.length) {
      stop(true);
      return;
    }
    goToStep(currentIdx + 1);
  }

  function prev() {
    if (!active || currentIdx <= 0) return;
    goToStep(currentIdx - 1);
  }

  function stop(completed = false) {
    active = false;
    currentIdx = -1;
    if (settleTimerA) clearTimeout(settleTimerA);
    if (settleTimerB) clearTimeout(settleTimerB);
    if (overlayEl) overlayEl.classList.add("hidden");
    if (completed) {
      localStorage.setItem(STORAGE_COMPLETED_KEY, "1");
      updateStatusBadge();
      if (typeof global.showToast === "function") {
        global.showToast("Interaktives HEXADRIVE Tutorial abgeschlossen ✓");
      }
    }
  }

  document.addEventListener("DOMContentLoaded", () => {
    updateStatusBadge();
  });

  global.HexaTutorial = {
    start,
    stop,
    next,
    prev,
    goToStep,
    isActive: () => active,
    getSteps: () => TUTORIAL_STEPS.map((s) => ({ ...s })),
  };
  global.startInteractiveTutorial = () => start(0);
})(window);
