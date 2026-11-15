"""Motorsport-grade Always-on-Top Cockpit Overlay & Live Race HUD for F1 24."""

import math
import time
import tkinter as tk
from typing import Any, Dict, List, Optional

from controller.config import PRESET_RUNNING_INTERVAL_US
from controller.web.database import QueueError
from controller.web.server import HexaDriveWebServer
from controller.wheelbase import PRESET_FFB_LEVELS


PRESET_UI_SPECS = [
    {
        "name": "Sanft / Besucher",
        "short": "WEICH",
        "tag": "EINSTEIGER",
        "gainPct": 65,
        "accent": "#10b981",
        "desc": "Sanfte Neigungen, leichtes Force Feedback",
    },
    {
        "name": "Standard",
        "short": "STANDARD",
        "tag": "MESSE-MIX",
        "gainPct": 100,
        "accent": "#38bdf8",
        "desc": "Ausgewogenes 6DoF F1-Erlebnis (Default)",
    },
    {
        "name": "Intensiv / Racer",
        "short": "INTENSIV",
        "tag": "PRO RACER",
        "gainPct": 135,
        "accent": "#f59e0b",
        "desc": "Schnelle Kerbs, harte Brems-G-Kräfte",
    },
    {
        "name": "Ferner Modus",
        "short": "FERNER",
        "tag": "BRUTAL / LEHRER",
        "gainPct": 175,
        "accent": "#ef4444",
        "desc": "Maximaler Ausschlag · 2200µs Speed · 100% FFB",
    },
]


class InGameMiniOverlay:
    """
    Canvas-rendered F1 broadcast Always-on-Top cockpit HUD:
      - WELCOME_PREP / HOMING_WAIT: Centered Sim-Experience & Safety Briefing card
        with MOZA paddles, Keyboard, and Mouse selection + Red Right-Side E-Stop arrow
      - RACING / IDLE: Compact top-right F1 telemetry strip + G-Force friction circle
      - SESSION_END: 10s Best-Lap & Rank celebration screen
      - EMERGENCY_STOP: Full-contrast safety banner with reset control
    """

    WELCOME_W  = 1040
    WELCOME_H  = 650
    HUD_W      = 580
    HUD_H      = 154
    END_W      = 780
    END_H      = 400
    ESTOP_W    = 820
    ESTOP_H    = 330
    SCREEN_PAD = 18

    def __init__(
        self,
        parentRoot: tk.Tk,
        webServer: HexaDriveWebServer,
        sessionEngine: Any = None,
    ):
        self._parentRoot = parentRoot
        self._webServer  = webServer
        self._engine     = sessionEngine or getattr(webServer, "sessionEngine", None)

        self._window: Optional[tk.Toplevel] = None
        self._canvas: Optional[tk.Canvas] = None
        self._currentLayoutKey: str = ""
        self._dragOriginX = 0
        self._dragOriginY = 0
        self._feedbackMsg = "HEXADRIVE Cockpit-HUD bereit"
        self._feedbackUntil = 0.0
        self._lastDrawTs = 0.0

    @property
    def isVisible(self) -> bool:
        """Returns True when the overlay window exists and is currently mapped."""
        if self._window is None:
            return False
        try:
            return bool(self._window.winfo_exists() and self._window.state() != "withdrawn")
        except tk.TclError:
            return False

    def toggle(self) -> bool:
        """Toggles visibility and returns the updated visible flag."""
        if self.isVisible:
            self.hide()
            return False
        self.show()
        return True

    def show(self) -> None:
        """Creates or restores the cockpit HUD overlay."""
        if self._window is None or not self._windowExists():
            self._buildWindow()
        if self._window is not None:
            self._window.deiconify()
            self._window.lift()
            self._window.attributes("-topmost", True)
            publicState = self._webServer.db.getPublicState(self._webServer.getHardwareSnapshot())
            self.refreshFromState(publicState)

    def hide(self) -> None:
        """Hides the overlay cleanly."""
        if self._window is not None and self._windowExists():
            self._window.withdraw()

    def destroy(self) -> None:
        """Destroys the overlay window during application shutdown."""
        if self._window is not None and self._windowExists():
            self._window.destroy()
        self._window = None
        self._canvas = None

    def _windowExists(self) -> bool:
        """Safely verifies whether the Tk Toplevel still exists."""
        try:
            return self._window is not None and bool(self._window.winfo_exists())
        except tk.TclError:
            return False

    def _buildWindow(self) -> None:
        """Creates the borderless Always-on-Top Canvas window and keyboard/mouse bindings."""
        win = tk.Toplevel(self._parentRoot)
        win.overrideredirect(True)
        win.attributes("-topmost", True)
        try:
            win.attributes("-alpha", 0.94)
        except tk.TclError:
            pass

        canvas = tk.Canvas(win, bg="#090d16", highlightthickness=0, bd=0)
        canvas.pack(fill="both", expand=True)

        win.bind("<Left>",   lambda _e: self._handlePresetNav("prev"))
        win.bind("<Right>",  lambda _e: self._handlePresetNav("next"))
        win.bind("<Return>", lambda _e: self._handleConfirmOrStart())
        win.bind("<space>",  lambda _e: self._handleConfirmOrStart())
        win.bind("<Key-1>",  lambda _e: self._handleSelectByIndex(0))
        win.bind("<Key-2>",  lambda _e: self._handleSelectByIndex(1))
        win.bind("<Key-3>",  lambda _e: self._handleSelectByIndex(2))
        win.bind("<Key-4>",  lambda _e: self._handleSelectByIndex(3))
        win.bind("<Escape>", lambda _e: self.hide())

        canvas.bind("<ButtonPress-1>", self._onCanvasDragStart)
        canvas.bind("<B1-Motion>",     self._onCanvasDragMotion)

        self._window = win
        self._canvas = canvas
        self._currentLayoutKey = ""

    def _resolveEngine(self) -> Any:
        """Lazily binds to HexaDriveWebServer.sessionEngine if attached after construction."""
        if self._engine is None:
            self._engine = getattr(self._webServer, "sessionEngine", None)
        return self._engine

    def refreshFromState(self, publicState: Dict[str, Any]) -> None:
        """Redraws the active Cockpit HUD phase smoothly without blocking F1 24."""
        engine    = self._resolveEngine()
        engineSnap = engine.getEngineSnapshot() if engine is not None else None
        phase      = engineSnap["phase"] if engineSnap else "IDLE"

        # Auto-surface overlay when a driver enters Welcome, End-Screen, or Emergency Stop
        if not self.isVisible:
            if phase in ("WELCOME_PREP", "HOMING_WAIT", "SESSION_END", "EMERGENCY_STOP"):
                self.show()
            return

        if self._window is None or self._canvas is None:
            return

        now = time.time()
        if (now - self._lastDrawTs) < 0.045:
            return
        self._lastDrawTs = now

        if self._feedbackUntil and now > self._feedbackUntil:
            self._feedbackUntil = 0.0
            track = publicState.get("settings", {}).get("activeTrack", "Red Bull Ring")
            self._feedbackMsg = f"Strecke: {track}"

        self._applyGeometryForPhase(phase)

        if phase in ("WELCOME_PREP", "HOMING_WAIT"):
            self._renderWelcomeCanvas(publicState, engineSnap)
        elif phase == "SESSION_END":
            self._renderSessionEndCanvas(engineSnap)
        elif phase == "EMERGENCY_STOP":
            self._renderEmergencyCanvas(engineSnap)
        else:
            self._renderRacingHudCanvas(publicState, engineSnap)

    def _applyGeometryForPhase(self, phase: str) -> None:
        """Repositions and resizes the overlay cleanly when transitioning between phases."""
        if self._window is None:
            return

        if phase in ("WELCOME_PREP", "HOMING_WAIT"):
            layoutKey, w, h, centered = ("WELCOME", self.WELCOME_W, self.WELCOME_H, True)
        elif phase == "SESSION_END":
            layoutKey, w, h, centered = ("END", self.END_W, self.END_H, True)
        elif phase == "EMERGENCY_STOP":
            layoutKey, w, h, centered = ("ESTOP", self.ESTOP_W, self.ESTOP_H, True)
        else:
            layoutKey, w, h, centered = ("HUD", self.HUD_W, self.HUD_H, False)

        if layoutKey == self._currentLayoutKey:
            return

        self._currentLayoutKey = layoutKey
        screenW = self._window.winfo_screenwidth()
        screenH = self._window.winfo_screenheight()

        if centered:
            posX = max(0, (screenW - w) // 2)
            posY = max(0, (screenH - h) // 2)
            self._window.focus_force()
        else:
            posX = max(0, screenW - w - self.SCREEN_PAD)
            posY = self.SCREEN_PAD

        self._window.geometry(f"{w}x{h}+{posX}+{posY}")
        self._window.lift()
        self._window.attributes("-topmost", True)

    # =========================================================================
    # MODE A: WELCOME, PRESET SELECTION & SAFETY BRIEFING (WITH RED ARROW)
    # =========================================================================

    def _renderWelcomeCanvas(self, publicState: Dict[str, Any], engineSnap: Dict[str, Any]) -> None:
        """Draws the motorsport Welcome Card, 4 preset cards, safety diagram, and homing bar."""
        c = self._canvas
        if c is None:
            return
        c.delete("all")
        w, h = self.WELCOME_W, self.WELCOME_H

        # Outer chassis & F1 red top stripe
        c.create_rectangle(0, 0, w, h, fill="#090d16", outline="#1e293b", width=2)
        c.create_rectangle(0, 0, w, 6, fill="#ef4444", outline="")
        c.create_rectangle(0, 6, w, 74, fill="#0f172a", outline="")

        driver      = engineSnap.get("driver") or {}
        nick        = str(driver.get("nickname") or "FAHRER").upper()
        ticketNo    = driver.get("ticketNumber", "--")
        phase       = engineSnap.get("phase", "WELCOME_PREP")
        remSec      = float(engineSnap.get("countdownRemainingSec", 15.0))
        totalSec    = max(1.0, float(engineSnap.get("countdownTotalSec", 15.0)))
        activeName  = engineSnap.get("selectedPreset", "Standard")
        hw          = publicState.get("hardware", {})

        c.create_text(
            26, 26, anchor="w",
            text="HEXADRIVE 6DoF COCKPIT // SIM EXPERIENCE",
            fill="#94a3b8", font=("Consolas", 10, "bold"),
        )
        c.create_text(
            26, 52, anchor="w",
            text=f"WILLKOMMEN #{ticketNo}  {nick}",
            fill="#f8fafc", font=("Segoe UI", 20, "bold"),
        )

        # Top-right ESP32 Homing status badge
        hwStateId = int(hw.get("stateId", 0))
        hwReady   = (not hw.get("connected")) or (hwStateId == 5)
        hwColor   = "#10b981" if hwReady else "#f59e0b"
        hwLabel   = (
            "● 6DoF PLATTFORM STARTKLAR"
            if hwReady
            else f"⚙ PLATTFORM HOMING ({hw.get('stateName', 'LÄUFT')})..."
        )
        c.create_rectangle(w - 390, 20, w - 70, 56, fill="#1e293b", outline=hwColor, width=2)
        c.create_text(
            w - 230, 38, text=hwLabel, fill=hwColor, font=("Consolas", 10, "bold")
        )
        self._drawCanvasButton(c, w - 56, 20, w - 20, 56, "×", "#1e293b", "#f8fafc", "btn_close", self.hide)

        # Preset selection section title
        c.create_text(
            26, 96, anchor="w",
            text="WÄHLE DEIN FAHR-PROFIL (SCHALTWIPPEN / TASTATUR 1–4 / MAUS-KLICK):",
            fill="#cbd5e1", font=("Segoe UI", 11, "bold"),
        )

        cardGap = 16
        cardW   = (w - 52 - 3 * cardGap) // 4
        cardY1  = 118
        cardY2  = 322

        for idx, spec in enumerate(PRESET_UI_SPECS):
            x1 = 26 + idx * (cardW + cardGap)
            x2 = x1 + cardW
            isSelected = (spec["name"] == activeName)
            accent     = spec["accent"]
            bg         = "#162033" if isSelected else "#111827"
            borderCol  = accent if isSelected else "#1e293b"
            borderW    = 3 if isSelected else 1
            tag        = f"preset_card_{idx}"

            c.create_rectangle(x1, cardY1, x2, cardY2, fill=bg, outline=borderCol, width=borderW, tags=(tag,))
            c.create_rectangle(x1, cardY1, x2, cardY1 + 7, fill=accent, outline="", tags=(tag,))

            c.create_text(
                x1 + 14, cardY1 + 26, anchor="w",
                text=f"[{idx + 1}]  {spec['tag']}",
                fill=accent, font=("Consolas", 10, "bold"), tags=(tag,),
            )
            c.create_text(
                x1 + 14, cardY1 + 54, anchor="w",
                text=spec["short"],
                fill="#f8fafc", font=("Segoe UI", 18, "bold"), tags=(tag,),
            )

            speedUs = PRESET_RUNNING_INTERVAL_US.get(spec["name"], 3200)
            ffbPct  = PRESET_FFB_LEVELS.get(spec["name"], 70)
            c.create_text(
                x1 + 14, cardY1 + 88, anchor="w",
                text=f"Motion-Gain:  {spec['gainPct']}%",
                fill="#e2e8f0", font=("Consolas", 10), tags=(tag,),
            )
            c.create_text(
                x1 + 14, cardY1 + 110, anchor="w",
                text=f"ESP-Speed:    {speedUs} µs",
                fill="#cbd5e1", font=("Consolas", 10), tags=(tag,),
            )
            c.create_text(
                x1 + 14, cardY1 + 132, anchor="w",
                text=f"MOZA FFB:     {ffbPct}%",
                fill="#cbd5e1", font=("Consolas", 10), tags=(tag,),
            )

            # Bar meter
            barW = cardW - 28
            fillW = int(barW * min(1.0, spec["gainPct"] / 175.0))
            c.create_rectangle(x1 + 14, cardY1 + 152, x1 + 14 + barW, cardY1 + 162, fill="#090d16", outline="", tags=(tag,))
            c.create_rectangle(x1 + 14, cardY1 + 152, x1 + 14 + fillW, cardY1 + 162, fill=accent, outline="", tags=(tag,))

            c.create_text(
                x1 + 14, cardY1 + 184, anchor="w", width=cardW - 28,
                text=spec["desc"], fill="#94a3b8", font=("Segoe UI", 9), tags=(tag,),
            )
            c.tag_bind(tag, "<Button-1>", lambda _e, p=spec["name"]: self._handleSelectPreset(p))

        # Safety briefing box + giant right-hand E-Stop diagram (bottom half)
        safeY1, safeY2 = 344, 542
        c.create_rectangle(26, safeY1, w - 26, safeY2, fill="#111827", outline="#334155", width=1)
        c.create_rectangle(26, safeY1, 34, safeY2, fill="#ef4444", outline="")

        c.create_text(
            52, safeY1 + 26, anchor="w",
            text="SICHERHEITS-EINWEISUNG VOR DER FAHRT",
            fill="#f8fafc", font=("Segoe UI", 13, "bold"),
        )
        c.create_text(
            52, safeY1 + 60, anchor="w",
            text="1. Sicherheitsgurt geschlossen halten · Arme im Cockpit lassen.",
            fill="#cbd5e1", font=("Segoe UI", 11),
        )
        c.create_text(
            52, safeY1 + 92, anchor="w", width=480,
            text="2. Bei Unwohlsein sofort dem Personal Bescheid sagen ODER den ROTEN NOT-AUS-KNOPF auf der RECHTEN SEITE drücken!",
            fill="#fca5a5", font=("Segoe UI", 11, "bold"),
        )
        c.create_text(
            52, safeY1 + 154, anchor="w",
            text="Bedienung: [MOZA Schaltwippen ←/→] Profil · [X/A oder ENTER] Starten",
            fill="#38bdf8", font=("Consolas", 10, "bold"),
        )

        # Giant Right-Side E-Stop Visual Arrow Diagram (for crystal-clear left/right orientation)
        diagX1, diagY1, diagX2, diagY2 = 558, safeY1 + 14, w - 44, safeY2 - 14
        c.create_rectangle(diagX1, diagY1, diagX2, diagY2, fill="#090d16", outline="#475569", width=1)
        c.create_text(
            diagX1 + 76, diagY1 + 26, text="COCKPIT / SITZ", fill="#94a3b8", font=("Consolas", 9, "bold")
        )
        # Driver wheel symbol on left side of diagram
        c.create_oval(diagX1 + 42, diagY1 + 44, diagX1 + 110, diagY1 + 112, outline="#38bdf8", width=4)
        c.create_line(diagX1 + 44, diagY1 + 78, diagX1 + 108, diagY1 + 78, fill="#38bdf8", width=3)
        c.create_line(diagX1 + 76, diagY1 + 78, diagX1 + 76, diagY1 + 110, fill="#38bdf8", width=3)
        c.create_text(diagX1 + 76, diagY1 + 132, text="DU HIER", fill="#cbd5e1", font=("Consolas", 9, "bold"))

        # Giant bright RED ARROW pointing right ->
        c.create_line(
            diagX1 + 130, diagY1 + 78, diagX2 - 126, diagY1 + 78,
            fill="#ef4444", width=10, arrow=tk.LAST, arrowshape=(22, 26, 12),
        )
        c.create_text(
            (diagX1 + 130 + diagX2 - 126) // 2, diagY1 + 46,
            text="RECHTE SEITE!", fill="#ef4444", font=("Segoe UI", 12, "bold"),
        )

        # Glowing Red Physical E-Stop Knob Icon on the far right
        bx = diagX2 - 68
        by = diagY1 + 78
        c.create_oval(bx - 36, by - 36, bx + 36, by + 36, fill="#450a0a", outline="#ef4444", width=3)
        c.create_oval(bx - 24, by - 24, bx + 24, by + 24, fill="#dc2626", outline="#fca5a5", width=2)
        c.create_text(bx, by, text="STOP", fill="#ffffff", font=("Segoe UI", 10, "bold"))
        c.create_text(bx, diagY1 + 132, text="NOT-AUS RECHTS", fill="#fca5a5", font=("Consolas", 9, "bold"))

        # Bottom countdown bar + Start CTA button
        barX1, barX2 = 26, w - 340
        c.create_rectangle(barX1, 566, barX2, 586, fill="#1e293b", outline="")
        progressRatio = max(0.0, min(1.0, remSec / totalSec))
        fillPx = int((barX2 - barX1) * progressRatio)
        if fillPx > 0:
            c.create_rectangle(barX1, 566, barX1 + fillPx, 586, fill="#38bdf8", outline="")

        statusNote = (
            "⚙ Homing abgeschlossen — bereit zum F1-Restart..."
            if phase == "HOMING_WAIT"
            else f"Auto-Start mit '{activeName}' in {int(math.ceil(remSec))} Sek. (Tipp auf Wippe setzt Timer zurück)"
        )
        c.create_text(barX1, 610, anchor="w", text=statusNote, fill="#94a3b8", font=("Segoe UI", 10))

        ctaLabel = (
            "⚙ WARTE AUF 6DoF..."
            if phase == "HOMING_WAIT"
            else "▶ BESTÄTIGEN & STARTEN (ENTER)"
        )
        self._drawCanvasButton(
            c, w - 320, 562, w - 26, 622,
            ctaLabel, "#16a34a" if phase == "WELCOME_PREP" else "#0284c7", "#ffffff",
            "btn_confirm_start", self._handleConfirmOrStart,
        )

    # =========================================================================
    # MODE B: F1 BROADCAST TELEMETRY BAR (ACTIVE RACE & STANDBY)
    # =========================================================================

    def _renderRacingHudCanvas(self, publicState: Dict[str, Any], engineSnap: Optional[Dict[str, Any]]) -> None:
        """Draws the sleek top-right live telemetry bar with 2D G-circle and lap status."""
        c = self._canvas
        if c is None:
            return
        c.delete("all")
        w, h = self.HUD_W, self.HUD_H

        c.create_rectangle(0, 0, w, h, fill="#090d16", outline="#1e293b", width=2)
        c.create_rectangle(0, 0, w, 4, fill="#38bdf8", outline="")

        active   = publicState.get("activeDriver")
        hw       = publicState.get("hardware", {})
        telem    = engineSnap.get("telemetry", {}) if engineSnap else {}
        gLong    = float(telem.get("gLong", 0.0))
        gLat     = float(telem.get("gLat", 0.0))

        # 1. Left: 2D G-Force Friction Circle Radar
        cx, cy, rad = 58, 60, 42
        c.create_oval(cx - rad, cy - rad, cx + rad, cy + rad, fill="#0f172a", outline="#334155", width=2)
        c.create_oval(cx - 21, cy - 21, cx + 21, cy + 21, outline="#1e293b", width=1)
        c.create_line(cx - rad, cy, cx + rad, cy, fill="#1e293b")
        c.create_line(cx, cy - rad, cx, cy + rad, fill="#1e293b")

        dotX = cx + max(-1.0, min(1.0, gLat / 2.5)) * (rad - 6)
        dotY = cy - max(-1.0, min(1.0, gLong / 2.5)) * (rad - 6)
        c.create_oval(dotX - 6, dotY - 6, dotX + 6, dotY + 6, fill="#38bdf8", outline="#ffffff", width=1)
        c.create_text(cx, 112, text=f"{gLong:+.1f} / {gLat:+.1f}G", fill="#94a3b8", font=("Consolas", 8))

        # 2. Center: Driver, Lap Counter, Lap Timer & Track Limits Badge
        if active:
            presetTxt = str(active.get("experiencePreset", "Standard")).upper()
            c.create_text(
                116, 22, anchor="w",
                text=f"#{active['ticketNumber']} {active['nickname']}  ·  [{presetTxt}]",
                fill="#f8fafc", font=("Segoe UI", 11, "bold"),
            )
            remSec = max(0, int(active.get("remainingSec", 0)))
            timerCol = "#ef4444" if remSec <= 15 else ("#f59e0b" if remSec <= 45 else "#10b981")
            c.create_rectangle(w - 144, 12, w - 48, 42, fill=timerCol, outline="")
            c.create_text(w - 96, 27, text=f"{remSec // 60:02d}:{remSec % 60:02d}", fill="#ffffff", font=("Consolas", 13, "bold"))
        else:
            queueCnt = int(publicState.get("queueCount", 0))
            c.create_text(
                116, 22, anchor="w",
                text=f"HEXADRIVE STANDBY  ·  WARTEND: {queueCnt}",
                fill="#cbd5e1", font=("Segoe UI", 11, "bold"),
            )

        self._drawCanvasButton(c, w - 40, 12, w - 12, 40, "×", "#1e293b", "#f8fafc", "btn_hud_close", self.hide)

        if engineSnap and engineSnap.get("phase") == "RACING":
            isOut   = engineSnap.get("isOutLap", False)
            comp    = int(engineSnap.get("completedFlyingLaps", 0))
            tgt     = int(engineSnap.get("targetLaps", 3))
            lapText = "OUT-LAP" if isOut else f"LAP {min(tgt, comp + 1)} / {tgt}"
            lapCol  = "#f59e0b" if isOut else "#38bdf8"
            c.create_text(116, 54, anchor="w", text=lapText, fill=lapCol, font=("Consolas", 13, "bold"))

            curLapStr  = telem.get("currentLapFormatted", "--:--.---")
            bestLapStr = engineSnap.get("bestValidLapFormatted", "--:--.---")
            c.create_text(245, 54, anchor="w", text=f"AKT: {curLapStr}  |  BEST: {bestLapStr}", fill="#e2e8f0", font=("Consolas", 10))

            if telem.get("currentLapInvalid"):
                c.create_rectangle(116, 72, 316, 94, fill="#991b1b", outline="#ef4444")
                c.create_text(216, 83, text="⚠ TRACK LIMITS (UNGÜLTIG)", fill="#ffffff", font=("Consolas", 9, "bold"))
            else:
                trackStr = telem.get("trackName") or publicState.get("settings", {}).get("activeTrack", "—")
                c.create_text(116, 82, anchor="w", text=f"Strecke: {trackStr}", fill="#94a3b8", font=("Segoe UI", 9))
        else:
            c.create_text(116, 56, anchor="w", text=self._feedbackMsg, fill="#38bdf8", font=("Consolas", 9))
            hwTxt = "ESP32: NOT-AUS" if hw.get("eStopActive") else ("ESP32: DRY-RUN" if not hw.get("connected") else f"ESP32: {hw.get('stateName', 'OK')}")
            c.create_text(116, 82, anchor="w", text=hwTxt, fill="#94a3b8", font=("Consolas", 9))

        # 3. Bottom Compact Operator & Testing Control Strip
        btnY1, btnY2 = 114, 144
        self._drawCanvasButton(c, 116, btnY1, 224, btnY2, "Welcome/Nächster", "#d97706", "#ffffff", "btn_hud_next", self._onPrepareNext)
        self._drawCanvasButton(c, 232, btnY1, 314, btnY2, "Start", "#16a34a", "#ffffff", "btn_hud_start", self._onStartNext)
        self._drawCanvasButton(c, 322, btnY1, 418, btnY2, "Soft-Stop", "#475569", "#ffffff", "btn_hud_end", self._onAbortOrComplete)
        self._drawCanvasButton(c, 426, btnY1, w - 12, btnY2, "NOT-STOPP", "#dc2626", "#ffffff", "btn_hud_estop", self._onEmergencyStop)

    # =========================================================================
    # MODE C & D: SESSION END (10S) & EMERGENCY ALERT
    # =========================================================================

    def _renderSessionEndCanvas(self, engineSnap: Optional[Dict[str, Any]]) -> None:
        """Draws the End-of-Session celebration card with Best Lap, Rank, and exit notice."""
        c = self._canvas
        if c is None:
            return
        c.delete("all")
        w, h = self.END_W, self.END_H

        summary = (engineSnap or {}).get("lastSummary") or {}
        remSec  = float((engineSnap or {}).get("endScreenRemainingSec", 10.0))

        c.create_rectangle(0, 0, w, h, fill="#090d16", outline="#10b981", width=3)
        c.create_rectangle(0, 0, w, 10, fill="#10b981", outline="")

        c.create_text(w // 2, 46, text="FAHRT BEENDET — BITTE AUSSTEIGEN", fill="#10b981", font=("Segoe UI", 22, "bold"))
        c.create_text(
            w // 2, 86,
            text=f"Fahrer #{summary.get('ticketNumber', '--')} · {summary.get('nickname', 'Gast')}  ({summary.get('reason', '')})",
            fill="#cbd5e1", font=("Segoe UI", 12),
        )

        c.create_rectangle(60, 120, w - 60, 260, fill="#111827", outline="#334155")
        c.create_text(w // 2, 150, text="DEINE BESTE RUNDENZEIT", fill="#94a3b8", font=("Consolas", 11, "bold"))
        c.create_text(w // 2, 198, text=summary.get("bestLapFormatted", "--:--.---"), fill="#38bdf8", font=("Consolas", 38, "bold"))

        if summary.get("dailyRank"):
            rankTxt = f"PLATZ #{summary['dailyRank']} VON {summary.get('dailyTotal', 1)} HEUTE"
            rankCol = "#10b981"
        elif summary.get("bestLapMs"):
            rankTxt = "ZEIT MIT TRACK-LIMITS (NICHT IM LEADERBOARD GEWERTET)"
            rankCol = "#f59e0b"
        else:
            rankTxt = "KEINE GEZEITETE RUNDE ERFASST"
            rankCol = "#94a3b8"

        c.create_text(w // 2, 242, text=rankTxt, fill=rankCol, font=("Consolas", 11, "bold"))
        c.create_text(
            w // 2, 294,
            text="Plattform fährt sanft herunter. Bitte kurz angeschnallt sitzen bleiben, bis sie ganz unten steht.",
            fill="#f8fafc", font=("Segoe UI", 11),
        )

        ratio = max(0.0, min(1.0, remSec / 10.0))
        c.create_rectangle(60, 326, w - 60, 342, fill="#1e293b", outline="")
        c.create_rectangle(60, 326, 60 + int((w - 120) * ratio), 342, fill="#10b981", outline="")
        c.create_text(w // 2, 368, text=f"Schließt automatisch in {int(math.ceil(remSec))} Sek.", fill="#94a3b8", font=("Consolas", 10))

    def _renderEmergencyCanvas(self, engineSnap: Optional[Dict[str, Any]]) -> None:
        """Draws the high-contrast red Emergency Stop alert banner."""
        c = self._canvas
        if c is None:
            return
        c.delete("all")
        w, h = self.ESTOP_W, self.ESTOP_H
        reason = (engineSnap or {}).get("emergencyReason") or "Not-Stopp ausgelöst!"

        c.create_rectangle(0, 0, w, h, fill="#450a0a", outline="#ef4444", width=4)
        c.create_text(w // 2, 66, text="NOT-STOPP AKTIV", fill="#ffffff", font=("Segoe UI", 30, "bold"))
        c.create_text(w // 2, 126, text="F1 24 PAUSIERT  ·  6DoF PLATTFORM GESTOPPT", fill="#fca5a5", font=("Consolas", 14, "bold"))
        c.create_text(w // 2, 178, text=reason, fill="#f8fafc", font=("Segoe UI", 12))
        self._drawCanvasButton(
            c, w // 2 - 160, 224, w // 2 + 160, 280,
            "NOT-STOPP QUITTIEIREN (RESET)", "#dc2626", "#ffffff",
            "btn_estop_clear", self._onClearEmergency,
        )

    # =========================================================================
    # INTERACTIVE HANDLERS (MOUSE / KEYBOARD / MOZA HOOKS)
    # =========================================================================

    @staticmethod
    def _drawCanvasButton(
        c: tk.Canvas,
        x1: int,
        y1: int,
        x2: int,
        y2: int,
        label: str,
        bgCol: str,
        fgCol: str,
        tag: str,
        callback,
    ) -> None:
        """Draws a sharp motorsport button directly on the HUD canvas with click binding."""
        c.create_rectangle(x1, y1, x2, y2, fill=bgCol, outline="#334155", width=1, tags=(tag,))
        c.create_text((x1 + x2) // 2, (y1 + y2) // 2, text=label, fill=fgCol, font=("Segoe UI", 9, "bold"), tags=(tag,))
        c.tag_bind(tag, "<Button-1>", lambda _e: callback())

    def _onCanvasDragStart(self, event: tk.Event) -> None:
        """Allows dragging the compact live telemetry bar across the F1 24 screen."""
        if self._window is None or self._currentLayoutKey != "HUD":
            return
        self._dragOriginX = event.x_root - self._window.winfo_x()
        self._dragOriginY = event.y_root - self._window.winfo_y()

    def _onCanvasDragMotion(self, event: tk.Event) -> None:
        """Moves the compact live HUD smoothly without dragging Welcome cards."""
        if self._window is None or self._currentLayoutKey != "HUD":
            return
        self._window.geometry(f"+{max(0, event.x_root - self._dragOriginX)}+{max(0, event.y_root - self._dragOriginY)}")

    def _setFeedback(self, message: str, durationSec: float = 3.5) -> None:
        """Displays transient status text on the standby telemetry bar."""
        self._feedbackMsg   = message
        self._feedbackUntil = time.time() + durationSec

    def _handlePresetNav(self, direction: str) -> None:
        engine = self._resolveEngine()
        if engine is not None:
            chosen = engine.navigateOverlayPreset(direction)
            self._setFeedback(f"Profil: {chosen}")

    def _handleSelectPreset(self, presetName: str) -> None:
        engine = self._resolveEngine()
        if engine is not None:
            engine.selectOverlayPresetByName(presetName)
            self._setFeedback(f"Profil gewählt: {presetName}")

    def _handleSelectByIndex(self, idx: int) -> None:
        if 0 <= idx < len(PRESET_UI_SPECS):
            self._handleSelectPreset(PRESET_UI_SPECS[idx]["name"])

    def _handleConfirmOrStart(self) -> None:
        engine = self._resolveEngine()
        if engine is not None and engine.phase.value == "WELCOME_PREP":
            try:
                engine.confirmDriverReady(fromFallback=False)
                self._setFeedback("Fahrt gestartet!")
            except QueueError as exc:
                self._setFeedback(str(exc))

    def _onPrepareNext(self) -> None:
        engine = self._resolveEngine()
        try:
            if engine is not None:
                entry = engine.prepareNextDriver()
            else:
                entry = self._webServer.triggerCallNext()
            self._setFeedback(f"Geladen: #{entry['ticketNumber']} {entry['nickname']}")
        except QueueError as exc:
            self._setFeedback(str(exc))

    def _onStartNext(self) -> None:
        engine = self._resolveEngine()
        try:
            if engine is not None and engine.phase.value == "WELCOME_PREP":
                engine.confirmDriverReady(fromFallback=False)
            else:
                entry = self._webServer.triggerStartNext()
                self._setFeedback(f"Start: {entry['nickname']}")
        except QueueError as exc:
            self._setFeedback(str(exc))

    def _onAbortOrComplete(self) -> None:
        engine = self._resolveEngine()
        try:
            if engine is not None and engine.phase.value in ("WELCOME_PREP", "HOMING_WAIT", "RACING"):
                engine.abortActiveSession()
                self._setFeedback("Session geordnet beendet (Soft-Stop)")
            else:
                entry = self._webServer.triggerCompleteActive()
                self._setFeedback(f"Beendet: #{entry['ticketNumber']}")
        except QueueError as exc:
            self._setFeedback(str(exc))

    def _onEmergencyStop(self) -> None:
        engine = self._resolveEngine()
        if engine is not None:
            engine.triggerEmergencyStop("Not-Stopp über Cockpit-Overlay gedrückt!")
        elif self._webServer.serialClient is not None:
            self._webServer.serialClient.sendRemoteStop()

    def _onClearEmergency(self) -> None:
        engine = self._resolveEngine()
        if engine is not None:
            engine.clearEmergencyStop()
            self._setFeedback("Not-Stopp quittiert")


SimExperienceOverlay = InGameMiniOverlay
