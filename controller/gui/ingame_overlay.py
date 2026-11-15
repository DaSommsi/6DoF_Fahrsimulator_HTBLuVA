"""Fullscreen Swiss-Motorsport cockpit overlay and 5-zone F1 24 Broadcast HUD."""

from __future__ import annotations

import ctypes
import math
import sys
import time
import tkinter as tk
from typing import Any, Callable, Dict, List, Optional, Tuple

from controller.input_macros import WindowsJoystickReader
from controller.session_engine import (
    AutomatedSessionEngine,
    OVERLAY_PRESET_ORDER,
)
from controller.web.database import QueueError
from controller.web.models import formatMsToLapTime


CHROMA_BG = "#010203"
MODAL_BG = "#080c14"
CARD_BG = "#0f172a"
CARD_ALT_BG = "#111c33"
TEXT_PRIMARY = "#f8fafc"
TEXT_MUTED = "#94a3b8"

GWL_EXSTYLE = -20
WS_EX_LAYERED = 0x00080000
WS_EX_TRANSPARENT = 0x00000020
MONITOR_DEFAULTTOPRIMARY = 1

PRESET_UI_SPECS: List[Dict[str, Any]] = [
    {
        "name": "Sanft / Besucher",
        "short": "SANFT",
        "tag": "EINSTEIGER",
        "gainPct": 40,
        "accent": "#38bdf8",
        "desc": "Sanfte Bewegungen · Ideal für erste Runden",
    },
    {
        "name": "Standard",
        "short": "STANDARD",
        "tag": "MESSE-MIX",
        "gainPct": 70,
        "accent": "#10b981",
        "desc": "Perfekte Balance · Empfohlen für alle Besucher",
    },
    {
        "name": "Intensiv / Racer",
        "short": "RACER",
        "tag": "PRO-SPORT",
        "gainPct": 100,
        "accent": "#ef4444",
        "desc": "Volle Dynamik & direktes Chassis-Feedback",
    },
    {
        "name": "Ferner Modus",
        "short": "FERNER MODUS",
        "tag": "EXTREM",
        "gainPct": 115,
        "accent": "#f59e0b",
        "desc": "Ungedämpftes Experten-Setup · Nur für Profis",
    },
]


class _Point(ctypes.Structure):
    _fields_ = [("x", ctypes.c_long), ("y", ctypes.c_long)]


class _Rect(ctypes.Structure):
    _fields_ = [
        ("left", ctypes.c_long),
        ("top", ctypes.c_long),
        ("right", ctypes.c_long),
        ("bottom", ctypes.c_long),
    ]


class _MonitorInfo(ctypes.Structure):
    _fields_ = [
        ("cbSize", ctypes.c_ulong),
        ("rcMonitor", _Rect),
        ("rcWork", _Rect),
        ("dwFlags", ctypes.c_ulong),
    ]


def enablePerMonitorDpiAwareness() -> None:
    """Enables Windows Per-Monitor DPI awareness so fullscreen coordinates stay 1:1 physical pixels."""
    if not sys.platform.startswith("win"):
        return

    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(2)
        return
    except Exception:
        pass

    try:
        ctypes.windll.user32.SetProcessDPIAware()
    except Exception:
        pass


def getPrimaryMonitorBounds(fallbackWidget: Optional[tk.Misc] = None) -> Tuple[int, int, int, int]:
    """Returns (left, top, width, height) of the primary monitor in physical pixels."""
    if sys.platform.startswith("win"):
        try:
            user32 = ctypes.windll.user32
            hMon = user32.MonitorFromPoint(_Point(0, 0), MONITOR_DEFAULTTOPRIMARY)
            info = _MonitorInfo()
            info.cbSize = ctypes.sizeof(_MonitorInfo)
            if user32.GetMonitorInfoW(hMon, ctypes.byref(info)):
                rc = info.rcMonitor
                w = max(800, int(rc.right - rc.left))
                h = max(600, int(rc.bottom - rc.top))
                return int(rc.left), int(rc.top), w, h
        except Exception:
            pass

    if fallbackWidget is not None:
        return 0, 0, max(800, int(fallbackWidget.winfo_screenwidth())), max(600, int(fallbackWidget.winfo_screenheight()))
    return 0, 0, 1920, 1080


def drawRoundedRect(
    canvas: tk.Canvas,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    radius: float = 14,
    fill: str = "",
    outline: str = "",
    width: int = 1,
    tags: Optional[Tuple[str, ...]] = None,
) -> int:
    """Draws a crisp smooth-cornered rounded rectangle on a Tkinter canvas."""
    r = max(2.0, min(radius, abs(x2 - x1) / 2.0, abs(y2 - y1) / 2.0))
    points = [
        x1 + r, y1,
        x1 + r, y1,
        x2 - r, y1,
        x2 - r, y1,
        x2, y1,
        x2, y1 + r,
        x2, y1 + r,
        x2, y2 - r,
        x2, y2 - r,
        x2, y2,
        x2 - r, y2,
        x2 - r, y2,
        x1 + r, y2,
        x1 + r, y2,
        x1, y2,
        x1, y2 - r,
        x1, y2 - r,
        x1, y1 + r,
        x1, y1 + r,
        x1, y1,
    ]
    kwargs: Dict[str, Any] = {"smooth": True, "fill": fill, "outline": outline, "width": width}
    if tags:
        kwargs["tags"] = tags
    return canvas.create_polygon(points, **kwargs)


class InGameMiniOverlay:
    """Fullscreen Swiss-Motorsport phase overlay and transparent click-through F1 24 HUD."""

    def __init__(self, parentRoot: tk.Tk, webServer: Any, sessionEngine: Optional[AutomatedSessionEngine] = None):
        self._parentRoot = parentRoot
        self._webServer = webServer
        self._sessionEngine = sessionEngine or getattr(webServer, "sessionEngine", None)

        self._window: Optional[tk.Toplevel] = None
        self._canvas: Optional[tk.Canvas] = None
        self._latestState: Dict[str, Any] = {}
        self._currentModeKey: str = ""
        self._clickThroughActive: Optional[bool] = None
        self._pollJobId: Optional[str] = None
        self._joystickReader = WindowsJoystickReader()
        self._feedbackMsg: str = ""
        self._feedbackUntil: float = 0.0
        self._lastSize: Tuple[int, int] = (1920, 1080)

    @property
    def isVisible(self) -> bool:
        return self._window is not None and self._window.winfo_exists()

    def toggle(self) -> bool:
        """Toggles fullscreen overlay visibility and returns True if now visible."""
        if self.isVisible:
            self.hide()
            return False
        self.show()
        return True

    def show(self) -> None:
        """Creates the fullscreen Always-on-Top canvas window matching the primary monitor."""
        if self.isVisible:
            self._window.lift()
            return

        enablePerMonitorDpiAwareness()
        x, y, w, h = getPrimaryMonitorBounds(self._parentRoot)
        self._lastSize = (w, h)

        win = tk.Toplevel(self._parentRoot)
        win.title("HEXADRIVE Cockpit Overlay")
        win.overrideredirect(True)
        win.attributes("-topmost", True)
        win.configure(bg=MODAL_BG)
        win.geometry(f"{w}x{h}+{x}+{y}")

        canvas = tk.Canvas(win, width=w, height=h, bg=MODAL_BG, highlightthickness=0, bd=0)
        canvas.pack(fill="both", expand=True)

        self._window = win
        self._canvas = canvas
        self._currentModeKey = ""
        self._clickThroughActive = None

        self._bindEvents(win)
        self.refreshFromState(self._fetchPublicState())
        self._schedulePoll()

    def hide(self) -> None:
        """Closes the overlay and cancels background timers cleanly."""
        if self._pollJobId is not None and self._parentRoot is not None:
            try:
                self._parentRoot.after_cancel(self._pollJobId)
            except tk.TclError:
                pass
            self._pollJobId = None

        if self._window is not None:
            try:
                self._window.destroy()
            except tk.TclError:
                pass
            self._window = None
            self._canvas = None
            self._clickThroughActive = None

    def destroy(self) -> None:
        self.hide()

    def _bindEvents(self, win: tk.Toplevel) -> None:
        """Binds keyboard and mouse interactions used during interactive modal screens."""
        win.bind("<Left>", lambda _e: self._handlePresetNav("prev"))
        win.bind("<Right>", lambda _e: self._handlePresetNav("next"))
        win.bind("<a>", lambda _e: self._handlePresetNav("prev"))
        win.bind("<d>", lambda _e: self._handlePresetNav("next"))
        win.bind("<Return>", lambda _e: self._handleConfirmOrStart())
        win.bind("<space>", lambda _e: self._handleConfirmOrStart())
        win.bind("1", lambda _e: self._handleSelectByIndex(0))
        win.bind("2", lambda _e: self._handleSelectByIndex(1))
        win.bind("3", lambda _e: self._handleSelectByIndex(2))
        win.bind("4", lambda _e: self._handleSelectByIndex(3))
        win.bind("<F12>", lambda _e: self.hide())

    def _resolveEngine(self) -> Optional[AutomatedSessionEngine]:
        if self._sessionEngine is None:
            self._sessionEngine = getattr(self._webServer, "sessionEngine", None)
        return self._sessionEngine

    def _fetchPublicState(self) -> Dict[str, Any]:
        """Retrieves latest public state safely across live web server or mock objects."""
        if self._webServer is None:
            return {}
        if hasattr(self._webServer, "getPublicStateSnapshot"):
            return self._webServer.getPublicStateSnapshot()
        if hasattr(self._webServer, "db") and hasattr(self._webServer, "getHardwareSnapshot"):
            return self._webServer.db.getPublicState(self._webServer.getHardwareSnapshot())
        return self._latestState

    def _schedulePoll(self) -> None:
        if self.isVisible:
            self._pollJobId = self._parentRoot.after(25, self._pollLoop)

    def _pollLoop(self) -> None:
        """Reads wheel buttons and refreshes live HUD telemetry at 25 Hz."""
        if not self.isVisible:
            return

        engine = self._resolveEngine()
        if engine is not None and engine.phase.value in ("WELCOME_PREP", "HOMING_WAIT"):
            for evt in self._joystickReader.readEvents():
                if evt == "left":
                    self._handlePresetNav("prev")
                elif evt == "right":
                    self._handlePresetNav("next")
                elif evt == "confirm":
                    self._handleConfirmOrStart()

        try:
            self.refreshFromState(self._fetchPublicState())
        except Exception:
            pass
        self._schedulePoll()

    def _setClickThroughMode(self, clickThrough: bool) -> None:
        """Switches between interactive solid-screen mode and transparent click-through HUD mode."""
        if self._window is None or self._canvas is None:
            return
        if self._clickThroughActive == clickThrough:
            return

        self._clickThroughActive = clickThrough
        bgCol = CHROMA_BG if clickThrough else MODAL_BG
        self._window.configure(bg=bgCol)
        self._canvas.configure(bg=bgCol)

        if not sys.platform.startswith("win"):
            return

        try:
            self._window.attributes("-transparentcolor", CHROMA_BG if clickThrough else "")
            self._window.update_idletasks()
            hwnd = ctypes.windll.user32.GetParent(self._window.winfo_id())
            if not hwnd:
                hwnd = self._window.winfo_id()
            style = ctypes.windll.user32.GetWindowLongW(hwnd, GWL_EXSTYLE)
            if clickThrough:
                newStyle = style | WS_EX_LAYERED | WS_EX_TRANSPARENT
            else:
                newStyle = (style | WS_EX_LAYERED) & ~WS_EX_TRANSPARENT
            ctypes.windll.user32.SetWindowLongW(hwnd, GWL_EXSTYLE, newStyle)
            self._window.update_idletasks()
        except Exception:
            pass

    def _syncWindowMode(self, modeKey: str, clickThrough: bool) -> None:
        """Ensures monitor bounds, transparency, and focus match the active session phase."""
        if self._window is None:
            return

        x, y, w, h = getPrimaryMonitorBounds(self._parentRoot)
        if (w, h) != self._lastSize or self._currentModeKey != modeKey:
            self._lastSize = (w, h)
            self._window.geometry(f"{w}x{h}+{x}+{y}")
            if self._canvas is not None:
                self._canvas.configure(width=w, height=h)

        self._setClickThroughMode(clickThrough)
        if not clickThrough and self._currentModeKey != modeKey:
            try:
                self._window.lift()
                self._window.focus_force()
            except tk.TclError:
                pass
        self._currentModeKey = modeKey

    def refreshFromState(self, publicState: Dict[str, Any]) -> None:
        """Re-renders the fullscreen overlay for the current AutomatedSessionEngine phase."""
        self._latestState = publicState
        if not self.isVisible or self._canvas is None:
            return

        engine = self._resolveEngine()
        engineSnap = (
            engine.getEngineSnapshot()
            if engine is not None
            else (publicState.get("session") or {})
        )
        phase = str(engineSnap.get("phase") or "IDLE")

        if phase == "EMERGENCY_STOP":
            self._syncWindowMode("EMERGENCY_STOP", clickThrough=False)
            self._renderEmergencyScreen(engineSnap)
        elif phase == "WELCOME_PREP":
            self._syncWindowMode("WELCOME_PREP", clickThrough=False)
            self._renderWelcomeScreen(publicState, engineSnap)
        elif phase == "HOMING_WAIT":
            self._syncWindowMode("HOMING_WAIT", clickThrough=False)
            self._renderBriefingScreen(publicState, engineSnap)
        elif phase == "SESSION_END":
            self._syncWindowMode("SESSION_END", clickThrough=False)
            self._renderEndScreen(engineSnap)
        else:
            self._syncWindowMode("HUD", clickThrough=True)
            self._renderDrivingHud(publicState, engineSnap)

    def _scaleMetrics(self) -> Tuple[int, int, float]:
        w, h = self._lastSize
        return w, h, min(w / 1920.0, h / 1080.0)

    # =========================================================================
    # SCREEN 1: CLEAN SWISS-MOTORSPORT WELCOME & PRESET SELECT
    # =========================================================================

    def _renderWelcomeScreen(self, publicState: Dict[str, Any], engineSnap: Dict[str, Any]) -> None:
        """Draws Screen 1 with 3 primary preset cards and hidden Ferner Modus."""
        c = self._canvas
        if c is None:
            return
        c.delete("all")
        w, h, s = self._scaleMetrics()

        c.create_rectangle(0, 0, w, h, fill=MODAL_BG, outline="")
        c.create_rectangle(0, 0, w, max(5, int(6 * s)), fill="#ef4444", outline="")

        driver = engineSnap.get("driver") or {}
        nick = str(driver.get("nickname") or "FAHRER").upper()
        ticketNo = driver.get("ticketNumber", "--")
        activeName = str(engineSnap.get("selectedPreset") or "Standard")
        queueCount = int(publicState.get("queueCount", len(publicState.get("waitingQueue") or [])))

        # Top status bar
        drawRoundedRect(
            c, 48 * s, 28 * s, 440 * s, 72 * s, radius=10 * s,
            fill=CARD_BG, outline="#1e293b", width=1,
        )
        c.create_text(
            70 * s, 50 * s, anchor="w",
            text="HEXADRIVE 6DoF // COCKPIT",
            fill="#94a3b8", font=("Consolas", max(10, int(13 * s)), "bold"),
        )
        drawRoundedRect(
            c, w - 340 * s, 28 * s, w - 48 * s, 72 * s, radius=10 * s,
            fill=CARD_BG, outline="#1e293b", width=1,
        )
        c.create_text(
            w - 194 * s, 50 * s,
            text=f"FAHRER #{ticketNo}  ·  {queueCount} IN QUEUE",
            fill="#cbd5e1", font=("Consolas", max(10, int(12 * s)), "bold"),
        )

        # Hero greeting
        c.create_text(
            w / 2, 165 * s,
            text=f"WILLKOMMEN, {nick}",
            fill=TEXT_PRIMARY, font=("Segoe UI", max(24, int(52 * s)), "bold"),
        )
        c.create_text(
            w / 2, 224 * s,
            text="Wähle dein Bewegungs-Profil per Schaltwippe (◀ ▶) und bestätige mit [OK / ENTER]",
            fill=TEXT_MUTED, font=("Segoe UI", max(11, int(18 * s))),
        )

        self._drawPresetCardsRow(c, w, h, s, activeName)

        # Bottom Confirm CTA & safe park status
        btnW, btnH = 540 * s, 76 * s
        bx1 = (w - btnW) / 2
        by1 = h - 185 * s
        drawRoundedRect(
            c, bx1, by1, bx1 + btnW, by1 + btnH, radius=16 * s,
            fill="#10b981", outline="#34d399", width=2, tags=("btn_confirm_welcome",),
        )
        c.create_text(
            w / 2, by1 + btnH / 2,
            text="PROFIL BESTÄTIGEN & WEITER  ➜",
            fill="#042f2e", font=("Segoe UI", max(13, int(20 * s)), "bold"),
            tags=("btn_confirm_welcome",),
        )
        c.tag_bind("btn_confirm_welcome", "<Button-1>", lambda _e: self._handleConfirmOrStart())

        c.create_text(
            w / 2, h - 72 * s,
            text="Plattform wartet sicher in Parkposition · Kein Zeitdruck beim Auswählen",
            fill="#64748b", font=("Consolas", max(10, int(13 * s))),
        )

    def _drawPresetCardsRow(
        self, c: tk.Canvas, w: int, h: int, s: float, activeName: str
    ) -> None:
        """Draws the 3 clean visitor cards, expanding to 4 only when Ferner Modus is selected."""
        showFerner = (activeName == "Ferner Modus")
        visibleSpecs = PRESET_UI_SPECS if showFerner else PRESET_UI_SPECS[:3]
        count = len(visibleSpecs)

        gap = 28 * s
        totalW = min(w - 140 * s, (390 * count + 28 * (count - 1)) * s)
        cardW = (totalW - gap * (count - 1)) / count
        startX = (w - totalW) / 2
        cardY1 = 290 * s
        cardY2 = h - 250 * s

        for idx, spec in enumerate(visibleSpecs):
            x1 = startX + idx * (cardW + gap)
            x2 = x1 + cardW
            isSelected = (spec["name"] == activeName)
            accent = spec["accent"]
            bgCol = "#132038" if isSelected else CARD_BG
            borderCol = accent if isSelected else "#1e293b"
            borderW = 3 if isSelected else 1
            tag = f"preset_card_{idx}"

            drawRoundedRect(
                c, x1, cardY1, x2, cardY2, radius=18 * s,
                fill=bgCol, outline=borderCol, width=borderW, tags=(tag,),
            )
            c.create_rectangle(
                x1 + 18 * s, cardY1 + 2 * s, x2 - 18 * s, cardY1 + 8 * s,
                fill=accent, outline="", tags=(tag,),
            )
            c.create_text(
                x1 + 28 * s, cardY1 + 42 * s, anchor="w",
                text=spec["tag"],
                fill=accent, font=("Consolas", max(10, int(13 * s)), "bold"), tags=(tag,),
            )
            c.create_text(
                x1 + 28 * s, cardY1 + 96 * s, anchor="w",
                text=spec["short"],
                fill=TEXT_PRIMARY, font=("Segoe UI", max(18, int(32 * s)), "bold"), tags=(tag,),
            )

            # Visual motion intensity gauge pill
            c.create_text(
                x1 + 28 * s, cardY1 + 160 * s, anchor="w",
                text=f"{spec['gainPct']}%",
                fill=accent, font=("Consolas", max(22, int(44 * s)), "bold"), tags=(tag,),
            )
            c.create_text(
                x1 + 28 * s, cardY1 + 206 * s, anchor="w",
                text="MOTION-INTENSITÄT",
                fill=TEXT_MUTED, font=("Consolas", max(9, int(11 * s)), "bold"), tags=(tag,),
            )

            # Segmented bar
            barX1, barX2 = x1 + 28 * s, x2 - 28 * s
            barY1, barY2 = cardY1 + 228 * s, cardY1 + 242 * s
            drawRoundedRect(c, barX1, barY1, barX2, barY2, radius=6 * s, fill="#1e293b", outline="", tags=(tag,))
            fillFrac = min(1.0, spec["gainPct"] / 115.0)
            drawRoundedRect(
                c, barX1, barY1, barX1 + (barX2 - barX1) * fillFrac, barY2,
                radius=6 * s, fill=accent, outline="", tags=(tag,),
            )

            c.create_text(
                x1 + 28 * s, cardY2 - 84 * s, anchor="w",
                text=spec["desc"], width=max(160, int(cardW - 56 * s)),
                fill="#cbd5e1", font=("Segoe UI", max(11, int(14 * s))), tags=(tag,),
            )

            badgeTxt = "✓  AUSGEWÄHLT" if isSelected else f"[{idx + 1}]  WÄHLEN"
            badgeBg = accent if isSelected else "#1e293b"
            badgeFg = "#090d16" if isSelected else "#cbd5e1"
            drawRoundedRect(
                c, x1 + 28 * s, cardY2 - 52 * s, x2 - 28 * s, cardY2 - 18 * s,
                radius=8 * s, fill=badgeBg, outline="", tags=(tag,),
            )
            c.create_text(
                (x1 + x2) / 2, cardY2 - 35 * s,
                text=badgeTxt, fill=badgeFg, font=("Consolas", max(10, int(12 * s)), "bold"), tags=(tag,),
            )
            c.tag_bind(tag, "<Button-1>", lambda _e, name=spec["name"]: self._handleSelectPreset(name))

        # Subtle hidden indicator in corner when Ferner Modus is collapsed
        if not showFerner:
            drawRoundedRect(
                c, w - 255 * s, h - 88 * s, w - 48 * s, h - 46 * s, radius=8 * s,
                fill="#0b1220", outline="#1e293b", width=1, tags=("preset_card_ferner",),
            )
            c.create_text(
                w - 151 * s, h - 67 * s,
                text="▶+  FERNER MODUS",
                fill="#475569", font=("Consolas", max(9, int(11 * s)), "bold"),
                tags=("preset_card_ferner",),
            )
            c.tag_bind("preset_card_ferner", "<Button-1>", lambda _e: self._handleSelectPreset("Ferner Modus"))

    # =========================================================================
    # SCREEN 2: SAFETY BRIEFING, PEDALS & PLATFORM HOMING (HOMING_WAIT)
    # =========================================================================

    def _renderBriefingScreen(self, publicState: Dict[str, Any], engineSnap: Dict[str, Any]) -> None:
        """Draws Screen 2 with Gas/Brake/Auto cards and red E-Stop warning while homing."""
        c = self._canvas
        if c is None:
            return
        c.delete("all")
        w, h, s = self._scaleMetrics()

        c.create_rectangle(0, 0, w, h, fill=MODAL_BG, outline="")
        c.create_rectangle(0, 0, w, max(5, int(6 * s)), fill="#f59e0b", outline="")

        hw = publicState.get("hardware", {})
        hwStateId = int(hw.get("stateId", 0))
        hwReady = (not hw.get("connected")) or (hwStateId == 5)
        hwColor = "#10b981" if hwReady else "#f59e0b"
        hwText = (
            "● 6DoF PLATTFORM BEREIT"
            if hwReady
            else f"⚙ PLATTFORM NULLT GERADE ({hw.get('stateName', 'HOMING')})..."
        )

        # Header
        c.create_text(
            64 * s, 68 * s, anchor="w",
            text="KURZE EINWEISUNG & STARTVORBEREITUNG",
            fill=TEXT_PRIMARY, font=("Segoe UI", max(20, int(36 * s)), "bold"),
        )
        c.create_text(
            64 * s, 114 * s, anchor="w",
            text=f"Gewähltes Profil: {str(engineSnap.get('selectedPreset', 'Standard')).upper()}",
            fill="#38bdf8", font=("Consolas", max(11, int(15 * s)), "bold"),
        )
        drawRoundedRect(
            c, w - 500 * s, 46 * s, w - 60 * s, 102 * s, radius=12 * s,
            fill=CARD_BG, outline=hwColor, width=2,
        )
        c.create_text(
            w - 280 * s, 74 * s,
            text=hwText, fill=hwColor, font=("Consolas", max(10, int(14 * s)), "bold"),
        )

        # 3 clean pedal & gearbox briefing cards
        briefCards = [
            {
                "icon": "RECHTES PEDAL",
                "title": "RECHTS: GAS",
                "accent": "#10b981",
                "desc": "Das rechte Pedal ist das Gaspedal. Vor allem aus engen Kurven sanft herausbeschleunigen.",
            },
            {
                "icon": "MITTLERES PEDAL",
                "title": "MITTE: BREMSE",
                "accent": "#f59e0b",
                "desc": "Das mittlere Pedal bremst stark. Rechtzeitig vor jeder Kurve geradeaus bremsen!",
            },
            {
                "icon": "GETRIEBE AUTOMATIK",
                "title": "NICHT SCHALTEN",
                "accent": "#38bdf8",
                "desc": "Automatik-Getriebe ist aktiv. Beide Hände sicher am Lenkrad lassen.",
            },
        ]
        gap = 30 * s
        totalW = w - 128 * s
        cardW = (totalW - 2 * gap) / 3
        y1, y2 = 165 * s, 540 * s

        for i, item in enumerate(briefCards):
            x1 = 64 * s + i * (cardW + gap)
            x2 = x1 + cardW
            acc = item["accent"]
            drawRoundedRect(c, x1, y1, x2, y2, radius=18 * s, fill=CARD_BG, outline="#1e293b", width=2)
            c.create_rectangle(x1 + 24 * s, y1 + 4 * s, x2 - 24 * s, y1 + 10 * s, fill=acc, outline="")

            # Graphic badge representing pedal or steering icon
            cx = (x1 + x2) / 2
            drawRoundedRect(c, cx - 72 * s, y1 + 46 * s, cx + 72 * s, y1 + 148 * s, radius=16 * s, fill="#132038", outline=acc, width=2)
            c.create_text(cx, y1 + 97 * s, text=item["icon"], fill=acc, font=("Consolas", max(10, int(13 * s)), "bold"))

            c.create_text(
                cx, y1 + 198 * s,
                text=item["title"], fill=TEXT_PRIMARY, font=("Segoe UI", max(16, int(28 * s)), "bold"),
            )
            c.create_text(
                cx, y1 + 275 * s, width=max(180, int(cardW - 60 * s)),
                text=item["desc"], fill="#cbd5e1", font=("Segoe UI", max(12, int(17 * s))), justify="center",
            )

        # Prominent Red Emergency Stop Hazard Banner
        hazY1, hazY2 = 576 * s, 770 * s
        drawRoundedRect(c, 64 * s, hazY1, w - 64 * s, hazY2, radius=18 * s, fill="#2b0910", outline="#ef4444", width=3)
        drawRoundedRect(c, 96 * s, hazY1 + 36 * s, 210 * s, hazY2 - 36 * s, radius=14 * s, fill="#ef4444", outline="")
        c.create_text(153 * s, (hazY1 + hazY2) / 2, text="!", fill="#ffffff", font=("Segoe UI", max(28, int(52 * s)), "bold"))
        c.create_text(
            246 * s, hazY1 + 58 * s, anchor="w",
            text="BEI UNWOHLSEIN ODER GEFAHR SOFORT STOPPEN:",
            fill="#fca5a5", font=("Consolas", max(12, int(18 * s)), "bold"),
        )
        c.create_text(
            246 * s, hazY1 + 114 * s, anchor="w",
            text="Drücke den GROSSEN ROTEN NOT-STOPP-KNOPF RECHTS neben dem Sitz und gib dem Personal Bescheid!",
            fill="#ffffff", font=("Segoe UI", max(14, int(24 * s)), "bold"),
        )

        # Progress bar + Launch button
        remSec = float(engineSnap.get("briefingRemainingSec", 0.0))
        totSec = max(1.0, float(engineSnap.get("briefingTotalSec", 8.0)))
        ratio = max(0.0, min(1.0, remSec / totSec))

        barY1, barY2 = h - 196 * s, h - 178 * s
        drawRoundedRect(c, 64 * s, barY1, w - 64 * s, barY2, radius=8 * s, fill="#1e293b", outline="")
        drawRoundedRect(
            c, 64 * s, barY1, 64 * s + (w - 128 * s) * ratio, barY2,
            radius=8 * s, fill="#10b981" if hwReady else "#f59e0b", outline="",
        )

        c.create_text(
            64 * s, h - 115 * s, anchor="w",
            text=f"Rennen startet automatisch in {max(0, int(math.ceil(remSec)))} Sek. (sobald Plattform bereit)",
            fill="#cbd5e1", font=("Consolas", max(12, int(17 * s)), "bold"),
        )

        drawRoundedRect(
            c, w - 420 * s, h - 146 * s, w - 64 * s, h - 76 * s, radius=14 * s,
            fill="#10b981", outline="#34d399", width=2, tags=("btn_launch_now",),
        )
        c.create_text(
            w - 242 * s, h - 111 * s,
            text="JETZT STARTEN  ▶", fill="#042f2e",
            font=("Segoe UI", max(13, int(19 * s)), "bold"), tags=("btn_launch_now",),
        )
        c.tag_bind("btn_launch_now", "<Button-1>", lambda _e: self._handleConfirmOrStart())

    # =========================================================================
    # SCREEN 3: 15-SECOND RESULT & FAREWELL SCREEN (SESSION_END)
    # =========================================================================

    def _renderEndScreen(self, engineSnap: Dict[str, Any]) -> None:
        """Draws the 15s Result/Farewell card showing Rank, Best Lap, Mode, and Safe Exit."""
        c = self._canvas
        if c is None:
            return
        c.delete("all")
        w, h, s = self._scaleMetrics()

        summary = engineSnap.get("lastSummary") or {}
        remSec = float(engineSnap.get("endScreenRemainingSec", 0.0))
        autoCycle = bool(engineSnap.get("autoCycleEnabled", True))

        c.create_rectangle(0, 0, w, h, fill=MODAL_BG, outline="")
        c.create_rectangle(0, 0, w, max(5, int(6 * s)), fill="#10b981", outline="")

        nick = str(summary.get("nickname") or "FAHRER").upper()
        c.create_text(
            w / 2, 105 * s,
            text="SESSION BEENDET  //  ZIELFLAGGE",
            fill="#10b981", font=("Consolas", max(12, int(18 * s)), "bold"),
        )
        c.create_text(
            w / 2, 175 * s,
            text=f"VIELEN DANK FÜR DEINE FAHRT, {nick}!",
            fill=TEXT_PRIMARY, font=("Segoe UI", max(22, int(46 * s)), "bold"),
        )

        # 3 Summary Stat Cards (Rank, Giant Best Lap, Mode)
        gap = 28 * s
        totalW = w - 160 * s
        sideW = totalW * 0.27
        centerW = totalW - 2 * sideW - 2 * gap
        y1, y2 = 250 * s, 600 * s
        cy = (y1 + y2) / 2

        # Left card: Daily Rank
        x1 = 80 * s
        drawRoundedRect(c, x1, y1, x1 + sideW, y2, radius=18 * s, fill=CARD_BG, outline="#334155", width=2)
        c.create_text(x1 + sideW / 2, y1 + 52 * s, text="TAGES-RANG", fill=TEXT_MUTED, font=("Consolas", max(11, int(15 * s)), "bold"))
        if summary.get("dailyRank"):
            rankStr = f"#{summary['dailyRank']}"
            subStr = f"VON {summary.get('dailyTotal', 1)} HEUTE"
            rankCol = "#fbbf24"
        elif summary.get("bestLapMs"):
            rankStr = "OFF-TRACK"
            subStr = "MIT TRACK-LIMITS"
            rankCol = "#f59e0b"
        else:
            rankStr = "--"
            subStr = "KEINE GEZEITETE RUNDE"
            rankCol = "#64748b"
        c.create_text(x1 + sideW / 2, cy - 8 * s, text=rankStr, fill=rankCol, font=("Consolas", max(28, int(58 * s)), "bold"))
        c.create_text(x1 + sideW / 2, y2 - 58 * s, text=subStr, fill="#cbd5e1", font=("Consolas", max(10, int(14 * s)), "bold"))

        # Center hero card: Best Lap
        cx1 = x1 + sideW + gap
        drawRoundedRect(c, cx1, y1 - 14 * s, cx1 + centerW, y2 + 14 * s, radius=22 * s, fill="#0c192c", outline="#38bdf8", width=3)
        c.create_text(cx1 + centerW / 2, y1 + 48 * s, text="DEINE BESTZEIT", fill="#38bdf8", font=("Consolas", max(12, int(18 * s)), "bold"))
        c.create_text(
            cx1 + centerW / 2, cy + 10 * s,
            text=str(summary.get("bestLapFormatted") or "--:--.---"),
            fill=TEXT_PRIMARY, font=("Consolas", max(36, int(74 * s)), "bold"),
        )
        c.create_text(
            cx1 + centerW / 2, y2 - 42 * s,
            text=f"FAHRER #{summary.get('ticketNumber', '--')}",
            fill=TEXT_MUTED, font=("Consolas", max(11, int(15 * s)), "bold"),
        )

        # Right card: Mode & Laps
        rx1 = cx1 + centerW + gap
        drawRoundedRect(c, rx1, y1, rx1 + sideW, y2, radius=18 * s, fill=CARD_BG, outline="#334155", width=2)
        c.create_text(rx1 + sideW / 2, y1 + 52 * s, text="MODUS", fill=TEXT_MUTED, font=("Consolas", max(11, int(15 * s)), "bold"))
        presetName = str(summary.get("preset") or engineSnap.get("selectedPreset") or "Standard").upper()
        c.create_text(rx1 + sideW / 2, cy - 8 * s, text=presetName, fill="#10b981", font=("Segoe UI", max(20, int(34 * s)), "bold"))
        lapsDone = int(summary.get("completedLaps", 0))
        c.create_text(rx1 + sideW / 2, y2 - 58 * s, text=f"{lapsDone} GÜLTIGE RUNDEN", fill="#cbd5e1", font=("Consolas", max(10, int(14 * s)), "bold"))

        # Safety exit banner
        drawRoundedRect(c, 80 * s, 660 * s, w - 80 * s, 770 * s, radius=16 * s, fill="#0d2620", outline="#10b981", width=2)
        c.create_text(
            w / 2, 696 * s,
            text="BITTE KURZ ANGESCHNALLT SITZEN BLEIBEN",
            fill="#6ee7b7", font=("Consolas", max(12, int(18 * s)), "bold"),
        )
        c.create_text(
            w / 2, 738 * s,
            text="Die 6DoF-Plattform fährt sanft in die Parkposition herunter. Danach bitte aussteigen.",
            fill=TEXT_PRIMARY, font=("Segoe UI", max(12, int(20 * s))),
        )

        # Share-card hint + 15s countdown bar
        c.create_text(
            w / 2, 835 * s,
            text="Tipp: Deine persönliche Share-Card & das Leaderboard siehst du jetzt am Stand-TV & auf deinem Ticket!",
            fill=TEXT_MUTED, font=("Segoe UI", max(11, int(16 * s))),
        )

        ratio = max(0.0, min(1.0, remSec / 15.0))
        drawRoundedRect(c, 160 * s, h - 140 * s, w - 160 * s, h - 122 * s, radius=8 * s, fill="#1e293b", outline="")
        drawRoundedRect(
            c, 160 * s, h - 140 * s, 160 * s + (w - 320 * s) * ratio, h - 122 * s,
            radius=8 * s, fill="#10b981" if autoCycle else "#f59e0b", outline="",
        )
        statusLine = (
            f"Nächster Fahrer wird geladen in {max(0, int(math.ceil(remSec)))} Sek."
            if autoCycle
            else "⏸ Auto-Zyklus vom Leitstand pausiert — warten auf Operator"
        )
        c.create_text(w / 2, h - 82 * s, text=statusLine, fill="#cbd5e1", font=("Consolas", max(11, int(16 * s)), "bold"))

    # =========================================================================
    # DRIVING HUD: 5-ZONE TRANSPARENT CLICK-THROUGH F1 BROADCAST HUD
    # =========================================================================

    def _renderDrivingHud(self, publicState: Dict[str, Any], engineSnap: Dict[str, Any]) -> None:
        """Draws the 5 floating F1 Broadcast HUD zones over the chroma-key background."""
        c = self._canvas
        if c is None:
            return
        c.delete("all")
        w, h, s = self._scaleMetrics()

        c.create_rectangle(0, 0, w, h, fill=CHROMA_BG, outline="")

        tel = engineSnap.get("telemetry") or {}
        hw = publicState.get("hardware", {})
        driver = engineSnap.get("driver")
        phase = str(engineSnap.get("phase") or "IDLE")

        self._drawHudTopLeftBest(c, s, engineSnap, tel)
        self._drawHudTopHalo(c, w, s, engineSnap, tel, driver, phase)
        self._drawHudTopRightStatus(c, w, s, engineSnap, tel, hw)
        self._drawHudLeftPanel(c, h, s, tel)
        self._drawHudRightPod(c, w, h, s, tel)

    def _drawHudTopLeftBest(self, c: tk.Canvas, s: float, engineSnap: Dict[str, Any], tel: Dict[str, Any]) -> None:
        """Zone 2: Top-Left Best Lap and Track pill."""
        drawRoundedRect(c, 22 * s, 18 * s, 290 * s, 88 * s, radius=14 * s, fill="#0b1220", outline="#1e293b", width=2)
        c.create_text(40 * s, 38 * s, anchor="w", text="BEST LAP", fill="#94a3b8", font=("Consolas", max(9, int(11 * s)), "bold"))
        c.create_text(
            40 * s, 66 * s, anchor="w",
            text=str(engineSnap.get("bestValidLapFormatted") or "--:--.---"),
            fill="#10b981", font=("Consolas", max(14, int(20 * s)), "bold"),
        )
        c.create_text(
            274 * s, 38 * s, anchor="e",
            text=str(tel.get("trackName") or "F1 24")[:14].upper(),
            fill="#64748b", font=("Consolas", max(8, int(10 * s)), "bold"),
        )

    def _drawHudTopHalo(
        self,
        c: tk.Canvas,
        w: int,
        s: float,
        engineSnap: Dict[str, Any],
        tel: Dict[str, Any],
        driver: Optional[Dict[str, Any]],
        phase: str,
    ) -> None:
        """Zone 1: Top-Center Halo Pill with Driver, Lap, Delta Bar, Live Time, and Countdown."""
        pillW = 760 * s
        x1 = (w - pillW) / 2
        x2 = x1 + pillW
        y1, y2 = 16 * s, 96 * s
        drawRoundedRect(c, x1, y1, x2, y2, radius=20 * s, fill="#0b1220", outline="#334155", width=2)

        # Left identity
        nick = str(driver.get("nickname") or "STANDBY").upper()[:12] if driver else "STANDBY"
        preset = str(engineSnap.get("selectedPreset") or "Standard").upper()
        c.create_text(x1 + 22 * s, y1 + 26 * s, anchor="w", text=nick, fill=TEXT_PRIMARY, font=("Segoe UI", max(11, int(15 * s)), "bold"))
        c.create_text(x1 + 22 * s, y1 + 54 * s, anchor="w", text=f"MODUS: {preset}", fill="#38bdf8", font=("Consolas", max(9, int(11 * s)), "bold"))

        # Center-left Lap badge + Live Delta
        cx = w / 2 - 40 * s
        isOutLap = bool(engineSnap.get("isOutLap", False))
        doneLaps = int(engineSnap.get("completedFlyingLaps", 0))
        targetLaps = int(engineSnap.get("targetLaps", 3))
        lapTxt = "OUT-LAP" if (phase == "RACING" and isOutLap) else f"LAP {min(targetLaps, doneLaps + 1)}/{targetLaps}"
        lapCol = "#f59e0b" if (phase == "RACING" and isOutLap) else "#f8fafc"
        c.create_text(cx - 88 * s, y1 + 26 * s, text=lapTxt, fill=lapCol, font=("Consolas", max(10, int(13 * s)), "bold"))

        deltaMs = int(tel.get("deltaToBestMs") or 0)
        deltaSign = "+" if deltaMs > 0 else ("-" if deltaMs < 0 else " ")
        deltaVal = f"{deltaSign}{abs(deltaMs) / 1000.0:.3f}"
        deltaCol = "#10b981" if deltaMs < 0 else ("#ef4444" if deltaMs > 0 else "#94a3b8")
        c.create_text(cx - 88 * s, y1 + 54 * s, text=deltaVal, fill=deltaCol, font=("Consolas", max(11, int(15 * s)), "bold"))

        # Center Live Lap Time (red on invalid)
        invalid = bool(tel.get("currentLapInvalid", False))
        timeCol = "#ef4444" if invalid else TEXT_PRIMARY
        c.create_text(
            cx + 76 * s, y1 + 38 * s,
            text=str(tel.get("currentLapFormatted") or "00:00.000"),
            fill=timeCol, font=("Consolas", max(18, int(28 * s)), "bold"),
        )
        if invalid:
            c.create_text(cx + 76 * s, y1 + 66 * s, text="INVALID LAP", fill="#ef4444", font=("Consolas", max(8, int(10 * s)), "bold"))

        # Right Session Countdown
        remSec = max(0, int(engineSnap.get("raceRemainingSec", 0)))
        remStr = f"{remSec // 60:02d}:{remSec % 60:02d}"
        c.create_text(x2 - 22 * s, y1 + 24 * s, anchor="e", text="RESTZEIT", fill=TEXT_MUTED, font=("Consolas", max(8, int(10 * s)), "bold"))
        c.create_text(
            x2 - 22 * s, y1 + 54 * s, anchor="e",
            text=remStr, fill="#fbbf24" if remSec <= 20 else "#f8fafc",
            font=("Consolas", max(15, int(22 * s)), "bold"),
        )

    def _drawHudTopRightStatus(
        self, c: tk.Canvas, w: int, s: float, engineSnap: Dict[str, Any], tel: Dict[str, Any], hw: Dict[str, Any]
    ) -> None:
        """Zone 3: Top-Right 6DoF Platform + UDP Rate Pill."""
        x1, x2 = w - 310 * s, w - 22 * s
        drawRoundedRect(c, x1, 18 * s, x2, 88 * s, radius=14 * s, fill="#0b1220", outline="#1e293b", width=2)
        hwConnected = bool(hw.get("connected"))
        dotCol = "#10b981" if (hwConnected or int(tel.get("packetRateHz", 0)) > 0) else "#f59e0b"
        c.create_oval(x1 + 18 * s, 32 * s, x1 + 30 * s, 44 * s, fill=dotCol, outline="")
        c.create_text(x1 + 40 * s, 38 * s, anchor="w", text="HEXADRIVE 6DoF", fill=TEXT_PRIMARY, font=("Consolas", max(10, int(13 * s)), "bold"))
        hz = int(tel.get("packetRateHz") or 0)
        gainPct = int(hw.get("motionGainPct") or 100)
        c.create_text(
            x1 + 18 * s, 66 * s, anchor="w",
            text=f"GAIN {gainPct}%  ·  UDP {hz} Hz",
            fill="#94a3b8", font=("Consolas", max(9, int(11 * s)), "bold"),
        )

    def _drawHudLeftPanel(self, c: tk.Canvas, h: int, s: float, tel: Dict[str, Any]) -> None:
        """Zone 4: Mid-Left Sector Splits, G-Force Radar, and DRS Pill."""
        x1, x2 = 22 * s, 260 * s
        y1 = h / 2 - 190 * s
        y2 = y1 + 380 * s
        drawRoundedRect(c, x1, y1, x2, y2, radius=16 * s, fill="#0b1220", outline="#1e293b", width=2)

        c.create_text(x1 + 18 * s, y1 + 26 * s, anchor="w", text="SECTOR SPLITS", fill="#94a3b8", font=("Consolas", max(9, int(11 * s)), "bold"))
        sectors = [
            ("S1", int(tel.get("sector1Ms") or 0), int(tel.get("bestSector1Ms") or 0)),
            ("S2", int(tel.get("sector2Ms") or 0), int(tel.get("bestSector2Ms") or 0)),
            ("S3", int(tel.get("sector3Ms") or 0), int(tel.get("bestSector3Ms") or 0)),
        ]
        for idx, (label, curMs, bestMs) in enumerate(sectors):
            sy = y1 + (56 + idx * 32) * s
            valStr = formatMsToLapTime(curMs)[-7:] if curMs > 0 else "--.---"
            if curMs <= 0:
                col = "#64748b"
            elif bestMs > 0 and curMs <= bestMs:
                col = "#c084fc"
            else:
                col = "#10b981"
            c.create_text(x1 + 20 * s, sy, anchor="w", text=label, fill="#cbd5e1", font=("Consolas", max(10, int(12 * s)), "bold"))
            c.create_text(x2 - 20 * s, sy, anchor="e", text=valStr, fill=col, font=("Consolas", max(11, int(14 * s)), "bold"))

        # G-Force Radar Circle
        cx = (x1 + x2) / 2
        cy = y1 + 225 * s
        rad = 56 * s
        c.create_oval(cx - rad, cy - rad, cx + rad, cy + rad, outline="#334155", width=1, fill="#080d17")
        c.create_oval(cx - rad * 0.5, cy - rad * 0.5, cx + rad * 0.5, cy + rad * 0.5, outline="#1e293b", width=1)
        c.create_line(cx - rad, cy, cx + rad, cy, fill="#1e293b")
        c.create_line(cx, cy - rad, cx, cy + rad, fill="#1e293b")

        gLat = max(-3.0, min(3.0, float(tel.get("gLat") or 0.0)))
        gLong = max(-3.0, min(3.0, float(tel.get("gLong") or 0.0)))
        dotX = cx + (gLat / 3.0) * (rad - 6 * s)
        dotY = cy - (gLong / 3.0) * (rad - 6 * s)
        c.create_oval(dotX - 6 * s, dotY - 6 * s, dotX + 6 * s, dotY + 6 * s, fill="#38bdf8", outline="#ffffff", width=1)
        c.create_text(cx, cy + rad + 18 * s, text=f"G-LAT {gLat:+.1f}  LONG {gLong:+.1f}", fill="#94a3b8", font=("Consolas", max(8, int(10 * s)), "bold"))

        # DRS Pill
        drsActive = bool(tel.get("drsActive", False))
        drsAllowed = bool(tel.get("drsAllowed", False))
        drsFill = "#10b981" if drsActive else ("#f59e0b" if drsAllowed else "#1e293b")
        drsTxtCol = "#042f2e" if (drsActive or drsAllowed) else "#64748b"
        drsLabel = "DRS AKTIV" if drsActive else ("DRS FREI" if drsAllowed else "DRS OFF")
        drawRoundedRect(c, x1 + 24 * s, y2 - 52 * s, x2 - 24 * s, y2 - 18 * s, radius=8 * s, fill=drsFill, outline="")
        c.create_text(cx, y2 - 35 * s, text=drsLabel, fill=drsTxtCol, font=("Consolas", max(10, int(13 * s)), "bold"))

    def _drawHudRightPod(self, c: tk.Canvas, w: int, h: int, s: float, tel: Dict[str, Any]) -> None:
        """Zone 5: Bottom-Right 15-LED Shift Bar, Gear, Speed, Throttle/Brake, and ERS Bar."""
        podW, podH = 340 * s, 210 * s
        x1 = w - podW - 22 * s
        y1 = h - podH - 22 * s
        x2, y2 = x1 + podW, y1 + podH
        drawRoundedRect(c, x1, y1, x2, y2, radius=18 * s, fill="#0b1220", outline="#1e293b", width=2)

        # 15-LED Shift Light Bar
        revPct = max(0, min(100, int(tel.get("revLightsPercent") or 0)))
        litLeds = int(round((revPct / 100.0) * 15))
        ledW = (podW - 44 * s - 14 * 4 * s) / 15.0
        for i in range(15):
            lx1 = x1 + 22 * s + i * (ledW + 4 * s)
            lx2 = lx1 + ledW
            onCol = "#10b981" if i < 5 else ("#ef4444" if i < 10 else "#38bdf8")
            fillCol = onCol if i < litLeds else "#1e293b"
            c.create_oval(lx1, y1 + 18 * s, lx2, y1 + 30 * s, fill=fillCol, outline="")

        # Gear & Speed readout
        gear = int(tel.get("gear") or 0)
        gearTxt = "R" if gear < 0 else ("N" if gear == 0 else str(gear))
        speedKmh = int(tel.get("speedKmh") or 0)
        c.create_text(x1 + 54 * s, y1 + 98 * s, text=gearTxt, fill="#fbbf24", font=("Consolas", max(32, int(60 * s)), "bold"))
        c.create_text(x1 + 178 * s, y1 + 88 * s, anchor="e", text=f"{speedKmh}", fill=TEXT_PRIMARY, font=("Consolas", max(26, int(46 * s)), "bold"))
        c.create_text(x1 + 178 * s, y1 + 124 * s, anchor="e", text="KM/H", fill=TEXT_MUTED, font=("Consolas", max(9, int(11 * s)), "bold"))

        # Vertical Brake (BRK) and Throttle (THR) pedal bars
        thr = max(0.0, min(1.0, float(tel.get("throttle") or 0.0)))
        brk = max(0.0, min(1.0, float(tel.get("brake") or 0.0)))
        barTop, barBot = y1 + 48 * s, y1 + 148 * s
        for barIdx, (lbl, val, col) in enumerate([("BRK", brk, "#ef4444"), ("THR", thr, "#10b981")]):
            bx = x2 - (92 - barIdx * 42) * s
            drawRoundedRect(c, bx, barTop, bx + 20 * s, barBot, radius=6 * s, fill="#1e293b", outline="")
            if val > 0.01:
                fillTop = barBot - (barBot - barTop) * val
                drawRoundedRect(c, bx, fillTop, bx + 20 * s, barBot, radius=6 * s, fill=col, outline="")
            c.create_text(bx + 10 * s, barBot + 14 * s, text=lbl, fill="#94a3b8", font=("Consolas", max(8, int(9 * s)), "bold"))

        # Bottom ERS Energy Bar
        ersPct = max(0, min(100, int(tel.get("ersPercent") or 100)))
        ex1, ex2 = x1 + 22 * s, x2 - 22 * s
        ey1, ey2 = y2 - 30 * s, y2 - 14 * s
        drawRoundedRect(c, ex1, ey1, ex2, ey2, radius=6 * s, fill="#1e293b", outline="")
        drawRoundedRect(c, ex1, ey1, ex1 + (ex2 - ex1) * (ersPct / 100.0), ey2, radius=6 * s, fill="#38bdf8", outline="")
        c.create_text(ex1 + 8 * s, (ey1 + ey2) / 2, anchor="w", text=f"ERS {ersPct}%", fill="#082f49" if ersPct > 25 else TEXT_PRIMARY, font=("Consolas", max(8, int(10 * s)), "bold"))

    # =========================================================================
    # EMERGENCY STOP SCREEN & INTERACTION HANDLERS
    # =========================================================================

    def _renderEmergencyScreen(self, engineSnap: Dict[str, Any]) -> None:
        """Draws the full-screen red Emergency Stop banner."""
        c = self._canvas
        if c is None:
            return
        c.delete("all")
        w, h, s = self._scaleMetrics()
        reason = str(engineSnap.get("emergencyReason") or "Not-Stopp ausgelöst!")

        c.create_rectangle(0, 0, w, h, fill="#3b0712", outline="#ef4444", width=6)
        c.create_text(w / 2, h * 0.34, text="NOT-STOPP AKTIV", fill="#ffffff", font=("Segoe UI", max(32, int(68 * s)), "bold"))
        c.create_text(w / 2, h * 0.45, text="F1 24 PAUSIERT  ·  6DoF PLATTFORM GESTOPPT", fill="#fca5a5", font=("Consolas", max(14, int(24 * s)), "bold"))
        c.create_text(w / 2, h * 0.54, text=reason, fill=TEXT_PRIMARY, font=("Segoe UI", max(12, int(20 * s))))

        drawRoundedRect(
            c, w / 2 - 240 * s, h * 0.64, w / 2 + 240 * s, h * 0.64 + 78 * s,
            radius=16 * s, fill="#dc2626", outline="#fca5a5", width=2, tags=("btn_estop_clear",),
        )
        c.create_text(
            w / 2, h * 0.64 + 39 * s,
            text="NOT-STOPP QUITTIEREN (RESET)", fill="#ffffff",
            font=("Segoe UI", max(12, int(18 * s)), "bold"), tags=("btn_estop_clear",),
        )
        c.tag_bind("btn_estop_clear", "<Button-1>", lambda _e: self._onClearEmergency())

    def _setFeedback(self, message: str, durationSec: float = 3.5) -> None:
        self._feedbackMsg = message
        self._feedbackUntil = time.time() + durationSec

    def _handlePresetNav(self, direction: str) -> None:
        engine = self._resolveEngine()
        if engine is not None and engine.phase.value == "WELCOME_PREP":
            chosen = engine.navigateOverlayPreset(direction)
            self._setFeedback(f"Profil: {chosen}")
            self.refreshFromState(self._fetchPublicState())

    def _handleSelectPreset(self, presetName: str) -> None:
        engine = self._resolveEngine()
        if engine is not None and engine.phase.value == "WELCOME_PREP":
            engine.selectOverlayPresetByName(presetName)
            self._setFeedback(f"Profil gewählt: {presetName}")
            self.refreshFromState(self._fetchPublicState())

    def _handleSelectByIndex(self, idx: int) -> None:
        if 0 <= idx < len(OVERLAY_PRESET_ORDER):
            self._handleSelectPreset(OVERLAY_PRESET_ORDER[idx])

    def _handleConfirmOrStart(self) -> None:
        engine = self._resolveEngine()
        if engine is None:
            return
        try:
            if engine.phase.value == "WELCOME_PREP":
                engine.confirmDriverReady(fromFallback=False)
                self._setFeedback("Einweisung & Plattform-Start!")
            elif engine.phase.value == "HOMING_WAIT":
                engine.confirmBriefingReady()
                self._setFeedback("Fahrt gestartet!")
            self.refreshFromState(self._fetchPublicState())
        except QueueError as exc:
            self._setFeedback(str(exc))

    def _onClearEmergency(self) -> None:
        engine = self._resolveEngine()
        if engine is not None:
            engine.clearEmergencyStop()
            self._setFeedback("Not-Stopp quittiert")
            self.refreshFromState(self._fetchPublicState())


SimExperienceOverlay = InGameMiniOverlay
