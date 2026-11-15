"""Compact Always-on-Top In-Game HUD Overlay for F1 24 booth operation."""

import time
import tkinter as tk
from typing import Any, Dict, Optional

from controller.web.database import QueueError
from controller.web.server import HexaDriveWebServer


class InGameMiniOverlay:
    """
    Borderless, draggable, Always-on-Top desktop overlay designed to float over
    the F1 24 simulator monitor so the booth operator can trigger queue transitions
    and monitor session countdowns and ESP32 state without Alt-Tabbing.
    """

    WINDOW_WIDTH  = 356
    WINDOW_HEIGHT = 176
    SCREEN_MARGIN = 18

    def __init__(self, parentRoot: tk.Tk, webServer: HexaDriveWebServer):
        self._parentRoot = parentRoot
        self._webServer  = webServer
        self._window: Optional[tk.Toplevel] = None

        self._dragOriginX = 0
        self._dragOriginY = 0
        self._feedbackUntil = 0.0

        self._activeVar   = tk.StringVar(value="Kein Fahrer aktiv")
        self._timerVar    = tk.StringVar(value="--:--")
        self._nextVar     = tk.StringVar(value="Nächster: — | Wartend: 0")
        self._hwVar       = tk.StringVar(value="ESP32: GETRENNT")
        self._feedbackVar = tk.StringVar(value="HEXADRIVE HUD bereit")

        self._hwLabel: Optional[tk.Label] = None
        self._timerLabel: Optional[tk.Label] = None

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
        """Toggles visibility and returns the new visible state."""
        if self.isVisible:
            self.hide()
            return False
        self.show()
        return True

    def show(self) -> None:
        """Creates or restores the borderless top-right Always-on-Top HUD."""
        if self._window is None or not self._windowExists():
            self._buildWindow()
        if self._window is not None:
            self._window.deiconify()
            self._window.lift()
            self._window.attributes("-topmost", True)
            publicState = self._webServer.db.getPublicState(self._webServer.getHardwareSnapshot())
            self.refreshFromState(publicState)

    def hide(self) -> None:
        """Hides the overlay without destroying its cached layout state."""
        if self._window is not None and self._windowExists():
            self._window.withdraw()

    def destroy(self) -> None:
        """Cleanly destroys the overlay window during application shutdown."""
        if self._window is not None and self._windowExists():
            self._window.destroy()
        self._window = None

    def _windowExists(self) -> bool:
        """Checks safely whether the underlying Tk Toplevel is still valid."""
        try:
            return self._window is not None and bool(self._window.winfo_exists())
        except tk.TclError:
            return False

    def _buildWindow(self) -> None:
        """Constructs the borderless HUD frame anchored to the top-right screen corner."""
        win = tk.Toplevel(self._parentRoot)
        win.overrideredirect(True)
        win.attributes("-topmost", True)
        try:
            win.attributes("-alpha", 0.94)
        except tk.TclError:
            pass

        screenW = win.winfo_screenwidth()
        posX    = max(0, screenW - self.WINDOW_WIDTH - self.SCREEN_MARGIN)
        win.geometry(f"{self.WINDOW_WIDTH}x{self.WINDOW_HEIGHT}+{posX}+{self.SCREEN_MARGIN}")
        win.configure(bg="#cbd5e1", padx=1, pady=1)

        container = tk.Frame(win, bg="#f8fafc")
        container.pack(fill="both", expand=True)

        self._buildHeaderBar(container)
        self._buildStatusBody(container)
        self._buildActionButtons(container)
        self._window = win

    def _buildHeaderBar(self, parent: tk.Frame) -> None:
        """Builds the draggable header bar with HEXADRIVE title, ESP32 pill, and close button."""
        header = tk.Frame(parent, bg="#0f172a", padx=8, pady=4, cursor="fleur")
        header.pack(fill="x")

        title = tk.Label(
            header,
            text="HEXADRIVE HUD",
            bg="#0f172a",
            fg="#f8fafc",
            font=("Segoe UI", 9, "bold"),
        )
        title.pack(side="left")

        closeBtn = tk.Button(
            header,
            text="×",
            bg="#1e293b",
            fg="#f8fafc",
            activebackground="#dc2626",
            activeforeground="#ffffff",
            bd=0,
            font=("Segoe UI", 10, "bold"),
            width=3,
            cursor="hand2",
            command=self.hide,
        )
        closeBtn.pack(side="right")

        self._hwLabel = tk.Label(
            header,
            textvariable=self._hwVar,
            bg="#334155",
            fg="#f8fafc",
            font=("Consolas", 8, "bold"),
            padx=6,
            pady=1,
        )
        self._hwLabel.pack(side="right", padx=(4, 6))

        for widget in (header, title):
            widget.bind("<ButtonPress-1>", self._onDragStart)
            widget.bind("<B1-Motion>", self._onDragMotion)

    def _buildStatusBody(self, parent: tk.Frame) -> None:
        """Builds the active driver readout, countdown badge, and next-in-line row."""
        body = tk.Frame(parent, bg="#ffffff", padx=10, pady=6)
        body.pack(fill="x")

        topRow = tk.Frame(body, bg="#ffffff")
        topRow.pack(fill="x")

        activeLbl = tk.Label(
            topRow,
            textvariable=self._activeVar,
            bg="#ffffff",
            fg="#0f172a",
            font=("Segoe UI", 10, "bold"),
            anchor="w",
        )
        activeLbl.pack(side="left", fill="x", expand=True)

        self._timerLabel = tk.Label(
            topRow,
            textvariable=self._timerVar,
            bg="#e2e8f0",
            fg="#0f172a",
            font=("Consolas", 11, "bold"),
            padx=8,
            pady=2,
        )
        self._timerLabel.pack(side="right")

        nextLbl = tk.Label(
            body,
            textvariable=self._nextVar,
            bg="#ffffff",
            fg="#475569",
            font=("Segoe UI", 9),
            anchor="w",
        )
        nextLbl.pack(fill="x", pady=(4, 0))

        feedbackLbl = tk.Label(
            body,
            textvariable=self._feedbackVar,
            bg="#ffffff",
            fg="#0284c7",
            font=("Consolas", 8),
            anchor="w",
        )
        feedbackLbl.pack(fill="x", pady=(2, 0))

    def _buildActionButtons(self, parent: tk.Frame) -> None:
        """Builds the 1-click Call, Start, and Complete booth operator controls."""
        row = tk.Frame(parent, bg="#f1f5f9", padx=8, pady=7)
        row.pack(fill="both", expand=True)

        specs = [
            ("Aufrufen", "#d97706", "#b45309", self._onCallNext),
            ("Start",    "#16a34a", "#15803d", self._onStartNext),
            ("Ende",     "#dc2626", "#b91c1c", self._onCompleteActive),
        ]
        for labelTxt, bgCol, activeCol, handler in specs:
            btn = tk.Button(
                row,
                text=labelTxt,
                bg=bgCol,
                fg="#ffffff",
                activebackground=activeCol,
                activeforeground="#ffffff",
                font=("Segoe UI", 9, "bold"),
                bd=0,
                pady=5,
                cursor="hand2",
                command=handler,
            )
            btn.pack(side="left", fill="x", expand=True, padx=3)

    def _onDragStart(self, event: tk.Event) -> None:
        """Captures initial cursor offset so the borderless HUD can be dragged smoothly."""
        if self._window is None:
            return
        self._dragOriginX = event.x_root - self._window.winfo_x()
        self._dragOriginY = event.y_root - self._window.winfo_y()

    def _onDragMotion(self, event: tk.Event) -> None:
        """Repositions the HUD window cleanly while keeping it on-screen."""
        if self._window is None:
            return
        newX = max(0, event.x_root - self._dragOriginX)
        newY = max(0, event.y_root - self._dragOriginY)
        self._window.geometry(f"+{newX}+{newY}")

    def _setFeedback(self, message: str, durationSec: float = 3.5) -> None:
        """Displays a transient non-blocking status message inside the HUD."""
        self._feedbackVar.set(message)
        self._feedbackUntil = time.time() + durationSec

    def _onCallNext(self) -> None:
        """Calls the next waiting visitor via the shared backend controller."""
        try:
            entry = self._webServer.triggerCallNext()
            self._setFeedback(f"Aufgerufen: #{entry['ticketNumber']} {entry['nickname']}")
        except QueueError as exc:
            self._setFeedback(str(exc))

    def _onStartNext(self) -> None:
        """Starts the next driver session and applies their Experience Preset."""
        try:
            entry = self._webServer.triggerStartNext()
            self._setFeedback(f"Fahrt gestartet: {entry['nickname']} ({entry['experiencePreset']})")
        except QueueError as exc:
            self._setFeedback(str(exc))

    def _onCompleteActive(self) -> None:
        """Ends the active session and triggers optional ESP soft-stop."""
        try:
            entry = self._webServer.triggerCompleteActive()
            self._setFeedback(f"Session beendet: #{entry['ticketNumber']} {entry['nickname']}")
        except QueueError as exc:
            self._setFeedback(str(exc))

    def refreshFromState(self, publicState: Dict[str, Any]) -> None:
        """Updates active driver timer, queue preview, and hardware pill from live state."""
        if not self.isVisible:
            return

        self._updateActiveSection(publicState.get("activeDriver"))
        self._updateNextSection(publicState)
        self._updateHardwarePill(publicState.get("hardware", {}))

        if self._feedbackUntil and time.time() > self._feedbackUntil:
            self._feedbackUntil = 0.0
            track = publicState.get("settings", {}).get("activeTrack", "Red Bull Ring")
            self._feedbackVar.set(f"Strecke: {track}")

    def _updateActiveSection(self, active: Optional[Dict[str, Any]]) -> None:
        """Formats active driver label and remaining countdown timer."""
        if not active:
            self._activeVar.set("Kein Fahrer aktiv")
            self._timerVar.set("--:--")
            if self._timerLabel is not None:
                self._timerLabel.configure(bg="#e2e8f0", fg="#0f172a")
            return

        remSec = max(0, int(active.get("remainingSec", 0)))
        mins   = remSec // 60
        secs   = remSec % 60
        preset = active.get("experiencePreset", "Standard")
        self._activeVar.set(f"#{active['ticketNumber']} {active['nickname']} [{preset}]")
        self._timerVar.set(f"{mins:02d}:{secs:02d}")

        if self._timerLabel is not None:
            if remSec <= 15:
                self._timerLabel.configure(bg="#dc2626", fg="#ffffff")
            elif remSec <= 45:
                self._timerLabel.configure(bg="#d97706", fg="#ffffff")
            else:
                self._timerLabel.configure(bg="#16a34a", fg="#ffffff")

    def _updateNextSection(self, publicState: Dict[str, Any]) -> None:
        """Updates the waiting counter and next called/waiting visitor summary."""
        queueCount = int(publicState.get("queueCount", 0))
        called     = publicState.get("calledDrivers") or []
        waiting    = publicState.get("waitingQueue") or []
        upcoming   = called[0] if called else (waiting[0] if waiting else None)

        if upcoming:
            prefix = "BEREIT" if upcoming in called else "Nächster"
            self._nextVar.set(
                f"{prefix}: #{upcoming['ticketNumber']} {upcoming['nickname']} | Wartend: {queueCount}"
            )
        else:
            self._nextVar.set(f"Nächster: — | Wartend: {queueCount}")

    def _updateHardwarePill(self, hw: Dict[str, Any]) -> None:
        """Refreshes the compact ESP32 status pill inside the HUD header."""
        if hw.get("eStopActive"):
            self._hwVar.set("ESP32: NOT-AUS!")
            bg = "#dc2626"
        elif not hw.get("connected"):
            self._hwVar.set("ESP32: DRY-RUN")
            bg = "#475569"
        elif hw.get("stateId") == 5:
            self._hwVar.set("ESP32: RUNNING")
            bg = "#16a34a"
        else:
            self._hwVar.set(f"ESP32: {hw.get('stateName', 'OK')}")
            bg = "#0284c7"

        if self._hwLabel is not None:
            self._hwLabel.configure(bg=bg, fg="#ffffff")
