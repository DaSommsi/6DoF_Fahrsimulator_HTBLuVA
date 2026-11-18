"""Main HEXADRIVE Control Hub (Launcher) coordinating motion studio, web queue, Stand-TV, overlay, and Ngrok."""

import glob
import os
import shutil
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk
from typing import Any, Dict, Optional
import webbrowser

from PIL import Image, ImageTk

from controller.games.f1_mock_sender import F1MockUdpSender
from controller.games.f1_telemetry import F1TelemetryModule
from controller.gui.app_window import SimulatorControlCenterApp
from controller.gui.ingame_overlay import InGameMiniOverlay
from controller.gui.platform_3d_view import StewartPlatform3DWindow
from controller.gui.tooltip import HoverToolTip
from controller.input_macros import GameMacroExecutor, WindowsJoystickReader
from controller.kinematics import StewartKinematics
from controller.profile_manager import ProfileManager
from controller.serial_client import EspSerialClient
from controller.session_engine import AutomatedSessionEngine
from controller.web.database import QueueError
from controller.web.qr_generator import detectNgrokPublicUrl, generateQrImage
from controller.web.server import HexaDriveWebServer
from controller.wheelbase import WheelbaseManager


class HexaDriveControlHubApp:
    """
    Central HEXADRIVE launcher window that connects shared hardware/telemetry instances
    to the decoupled 6DoF Motion Studio, Admin Web Control Center, 2nd-monitor Stand-TV,
    In-Game Mini-Overlay, and live Ngrok/QR tunnel diagnostics.
    """

    UI_REFRESH_MS     = 50
    QUEUE_REFRESH_SEC = 0.30
    AUTO_RECONNECT_MS = 3000
    QR_PREVIEW_PX     = 136
    NGROK_DOMAIN      = os.environ.get("HEXADRIVE_NGROK_DOMAIN", "").strip()

    def __init__(
        self,
        profileManager: Optional[ProfileManager] = None,
        webServer: Optional[HexaDriveWebServer] = None,
    ):
        self._profileMgr = profileManager or ProfileManager()
        self._kinematics = StewartKinematics(self._profileMgr.tuning)
        self._serial     = EspSerialClient(
            port=self._profileMgr.hardware.serialPort,
            baudRate=self._profileMgr.hardware.baudRate,
            allowDryRun=True,
        )
        self._f1Module   = F1TelemetryModule(
            kinematics=self._kinematics,
            serialClient=self._serial,
            udpPort=self._profileMgr.hardware.f1UdpPort,
        )
        self._wheelbaseMgr  = WheelbaseManager()
        self._macroExec     = GameMacroExecutor(dryRun=False)
        self._joystick      = WindowsJoystickReader()
        self._mockSender    = F1MockUdpSender(targetPort=self._profileMgr.hardware.f1UdpPort)
        self._platform3dWin = StewartPlatform3DWindow(
            kinematics=self._kinematics,
            onToggleMockRace=self._toggleMockRace,
        )

        self._webServer = webServer
        self._sessionEngine: Optional[AutomatedSessionEngine] = None
        if self._webServer is not None:
            self._webServer.serialClient = self._serial
            self._webServer.profileMgr   = self._profileMgr
            self._sessionEngine = AutomatedSessionEngine(
                dbManager=self._webServer.db,
                profileManager=self._profileMgr,
                serialClient=self._serial,
                f1Module=self._f1Module,
                wheelbaseMgr=self._wheelbaseMgr,
                macroExecutor=self._macroExec,
                joystickReader=self._joystick,
                mockSender=self._mockSender,
                onStateChanged=self._webServer._broadcastFromSyncThread,
            )
            self._webServer.attachAutomation(
                self._sessionEngine,
                f1Module=self._f1Module,
                mockSender=self._mockSender,
            )

        self._motionApp = SimulatorControlCenterApp(
            profileManager=self._profileMgr,
            kinematics=self._kinematics,
            serialClient=self._serial,
            f1Module=self._f1Module,
        )

        self._root: Optional[tk.Tk] = None
        self._miniOverlay: Optional[InGameMiniOverlay] = None
        self._updateLoopId: Optional[str] = None
        self._feedbackClearId: Optional[str] = None
        self._ngrokProc: Optional[subprocess.Popen] = None
        self._lastReconnectAttempt: float = 0.0
        self._lastQueueRefresh: float = 0.0
        self._cachedQrUrl: str = ""
        self._qrPhotoImage: Optional[ImageTk.PhotoImage] = None

    def run(self) -> None:
        """Creates the launcher window, connects hardware/UDP/Ngrok, and starts Tkinter."""
        win = tk.Tk()
        self.buildUi(win)
        self._attemptInitialConnection()
        if not self._f1Module.isRunning:
            self._f1Module.startBackground(udpPort=self._profileMgr.hardware.f1UdpPort)
        if self._sessionEngine is not None:
            self._sessionEngine.start()
            modeNow = self._webServer.db.getAllSettings().get("operatingMode", "MESSE") if self._webServer is not None else "FREE_PLAY"
            if modeNow != "MESSE":
                self._sessionEngine.enterFreePlayMode()
        self._autoStartNgrokTunnel()
        self._scheduleUiUpdate()
        win.mainloop()

    def buildUi(self, rootWin: tk.Tk) -> None:
        """Constructs styles, header quick-bar, Schnellstart strip, and the 5-tile Hub layout."""
        self._root = rootWin
        self._root.title("HEXADRIVE Control Hub — Launcher & Systemleitstand (HTBLuVA)")
        self._root.geometry("1180x810")
        self._root.minsize(1040, 720)
        self._root.configure(bg="#f8fafc")

        self._configureStyles()
        self._initTkVariables()
        self._buildHeaderBar()
        self._buildQuickStartStrip()
        self._buildTilesGrid()
        self._root.protocol("WM_DELETE_WINDOW", self._onCloseWindow)
        self._refreshQueueAndTunnelTiles(force=True)

    def _configureStyles(self) -> None:
        """Applies the consistent high-contrast light technical theme across Hub widgets."""
        style = ttk.Style(self._root)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass

        style.configure("TFrame", background="#f8fafc")
        style.configure("Card.TFrame", background="#ffffff")
        style.configure("TLabelframe", background="#ffffff", padding=10)
        style.configure(
            "TLabelframe.Label",
            background="#f8fafc",
            foreground="#0f172a",
            font=("Segoe UI", 10, "bold"),
        )
        style.configure("TLabel", background="#ffffff", foreground="#1e293b", font=("Segoe UI", 9))
        style.configure("Header.TLabel", background="#f8fafc", foreground="#0f172a", font=("Segoe UI", 10, "bold"))
        style.configure("Mono.TLabel", background="#ffffff", foreground="#0f172a", font=("Consolas", 9))
        style.configure("Muted.TLabel", background="#ffffff", foreground="#475569", font=("Segoe UI", 9))

    def _initTkVariables(self) -> None:
        """Initializes all StringVar/IntVar bindings after the Tk root exists."""
        self._portVar        = tk.StringVar(value=self._profileMgr.hardware.serialPort)
        self._udpStatusVar   = tk.StringVar(value="F1 UDP: Gestoppt")
        self._motionInfoVar  = tk.StringVar(value="Spiel: F1 24 | Preset: Standard")
        self._motionPoseVar  = tk.StringVar(value="G-Kraft: +0.00 / +0.00 / +0.00 G | Fenster: Geschlossen")
        self._queueActiveVar = tk.StringVar(value="Aktiver Fahrer: —")
        self._queueCountsVar = tk.StringVar(value="Wartend: 0 | Aufgerufen: 0 | Strecke: —")
        self._queueMsgVar    = tk.StringVar(value="Bereit.")
        self._tvModeVar      = tk.StringVar(value="Modus: MESSE | Check-in: OFFEN")
        self._tvLeaderVar    = tk.StringVar(value="Tagesbestzeit: Noch keine Rundenzeit")
        self._overlayInfoVar = tk.StringVar(value="In-Game HUD: Ausgeblendet")
        self._webLocalVar    = tk.StringVar(value=f"Lokal: http://127.0.0.1:{self._webServer.port}" if self._webServer else "Web-Server deaktiviert (--no-web)")
        self._publicUrlVar   = tk.StringVar(value="Check-in URL: —")
        self._tunnelNoteVar  = tk.StringVar(value="Ngrok: Wird beim Start geprüft...")
        self._hubFeedbackVar = tk.StringVar(value="Bereit · F1 UDP + Ngrok starten automatisch")

    def _buildHeaderBar(self) -> None:
        """Builds the persistent top bar for COM port, ESP32 START/STOP, E-Stop badge, and F1 UDP."""
        bar = tk.Frame(self._root, bg="#0f172a", padx=14, pady=10)
        bar.pack(fill="x")

        titleCol = tk.Frame(bar, bg="#0f172a")
        titleCol.pack(side="left", padx=(0, 16))
        tk.Label(
            titleCol,
            text="HEXADRIVE CONTROL HUB",
            bg="#0f172a",
            fg="#f8fafc",
            font=("Segoe UI", 13, "bold"),
        ).pack(anchor="w")
        tk.Label(
            titleCol,
            text="6DoF Stewart Motion System · HTBLuVA Salzburg",
            bg="#0f172a",
            fg="#94a3b8",
            font=("Segoe UI", 8),
        ).pack(anchor="w")

        self._buildHeaderHardwareControls(bar)
        self._buildHeaderActionButtons(bar)

    def _buildHeaderHardwareControls(self, parent: tk.Frame) -> None:
        """Builds COM port selector, connect button, and connection/ESP32 status badges."""
        hwBox = tk.Frame(parent, bg="#0f172a")
        hwBox.pack(side="left", padx=4)

        tk.Label(hwBox, text="COM:", bg="#0f172a", fg="#cbd5e1", font=("Segoe UI", 9)).pack(side="left", padx=(0, 4))
        self._portCombo = ttk.Combobox(hwBox, textvariable=self._portVar, width=10)
        self._portCombo.pack(side="left", padx=2)
        self._refreshComPorts()

        self._connectBtn = tk.Button(
            hwBox,
            text="Verbinden",
            bg="#1e293b",
            fg="#f8fafc",
            activebackground="#334155",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            padx=8,
            pady=3,
            bd=0,
            command=self._toggleSerialConnection,
        )
        self._connectBtn.pack(side="left", padx=4)

        self._connBadge = tk.Label(
            hwBox,
            text="GETRENNT",
            bg="#475569",
            fg="#ffffff",
            font=("Consolas", 9, "bold"),
            padx=8,
            pady=3,
        )
        self._connBadge.pack(side="left", padx=4)

        self._espBadge = tk.Label(
            hwBox,
            text="ESP32: WARTET",
            bg="#334155",
            fg="#ffffff",
            font=("Consolas", 9, "bold"),
            padx=8,
            pady=3,
        )
        self._espBadge.pack(side="left", padx=4)

    def _buildHeaderActionButtons(self, parent: tk.Frame) -> None:
        """Builds quick ESP32 START/STOP and F1 24 UDP telemetry buttons in the top bar."""
        actBox = tk.Frame(parent, bg="#0f172a")
        actBox.pack(side="right")

        self._f1ToggleBtn = tk.Button(
            actBox,
            text="F1 24 TELEMETRIE STARTEN",
            bg="#0284c7",
            fg="#ffffff",
            activebackground="#0369a1",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            padx=10,
            pady=4,
            bd=0,
            command=self._toggleF1Telemetry,
        )
        self._f1ToggleBtn.pack(side="left", padx=4)

        tk.Button(
            actBox,
            text="ESP32 START",
            bg="#16a34a",
            fg="#ffffff",
            activebackground="#15803d",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            padx=10,
            pady=4,
            bd=0,
            command=self._onRemoteStartClicked,
        ).pack(side="left", padx=4)

        tk.Button(
            actBox,
            text="STOP / EINSTIEG",
            bg="#dc2626",
            fg="#ffffff",
            activebackground="#b91c1c",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            padx=10,
            pady=4,
            bd=0,
            command=self._onRemoteStopClicked,
        ).pack(side="left", padx=(4, 0))

    def _buildQuickStartStrip(self) -> None:
        """Builds the permanent Schnellstart checklist strip with 1-Click Messe-Start and feedback."""
        strip = tk.Frame(self._root, bg="#0c4a6e", padx=14, pady=7)
        strip.pack(fill="x")

        tk.Label(
            strip,
            text=(
                "⚡ SCHNELLSTART:  1. F1 24 'Fenster ohne Rahmen' + UDP 4123   |   "
                "2. MESSE-MODUS AN = Queue + Auto-Overlay · AUS = Freies Fahren (SimTools-Betrieb)"
            ),
            bg="#0c4a6e",
            fg="#e0f2fe",
            font=("Segoe UI", 9, "bold"),
            anchor="w",
        ).pack(side="left", fill="x", expand=True)

        self._hubFeedbackBadge = tk.Label(
            strip,
            textvariable=self._hubFeedbackVar,
            bg="#075985",
            fg="#f8fafc",
            font=("Consolas", 8, "bold"),
            padx=10,
            pady=4,
        )
        self._hubFeedbackBadge.pack(side="right", padx=(8, 0))

        self._oneClickStartBtn = tk.Button(
            strip,
            text="🚀 MESSE-MODUS: EIN/AUS",
            bg="#16a34a",
            fg="#ffffff",
            activebackground="#15803d",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            padx=12,
            pady=4,
            bd=0,
            command=self._toggleMesseMode,
        )
        self._oneClickStartBtn.pack(side="right", padx=(10, 0))

    def _flashHubFeedback(self, message: str, bg: str = "#16a34a") -> None:
        """Displays brief highlighted confirmation in the permanent Hub feedback pill."""
        if not hasattr(self, "_hubFeedbackVar") or not hasattr(self, "_hubFeedbackBadge"):
            return
        self._hubFeedbackVar.set(message)
        self._hubFeedbackBadge.configure(bg=bg, fg="#ffffff")
        if self._root is None:
            return
        if self._feedbackClearId is not None:
            try:
                self._root.after_cancel(self._feedbackClearId)
            except tk.TclError:
                pass
        self._feedbackClearId = self._root.after(
            3500,
            lambda: self._hubFeedbackBadge.configure(bg="#075985", fg="#f8fafc"),
        )

    def _buildTilesGrid(self) -> None:
        """Builds the 5 launcher cards arranged across two responsive grid rows."""
        mainWrap = tk.Frame(self._root, bg="#f8fafc", padx=14, pady=12)
        mainWrap.pack(fill="both", expand=True)

        topRow = tk.Frame(mainWrap, bg="#f8fafc")
        topRow.pack(fill="both", expand=True, pady=(0, 8))
        for col in range(3):
            topRow.columnconfigure(col, weight=1, uniform="topTiles")
        topRow.rowconfigure(0, weight=1)

        botRow = tk.Frame(mainWrap, bg="#f8fafc")
        botRow.pack(fill="both", expand=True, pady=(6, 0))
        botRow.columnconfigure(0, weight=1, uniform="botLeft")
        botRow.columnconfigure(1, weight=2, uniform="botRight")
        botRow.rowconfigure(0, weight=1)

        self._buildTileMotion(topRow, col=0)
        self._buildTileAdminQueue(topRow, col=1)
        self._buildTileStandTv(topRow, col=2)
        self._buildTileOverlay(botRow, col=0)
        self._buildTileSystemAndQr(botRow, col=1)

    def _createCardFrame(self, parent: tk.Frame, row: int, col: int, title: str) -> tk.Frame:
        """Creates a consistent bordered white tile with header and body padding."""
        outer = tk.Frame(parent, bg="#cbd5e1", padx=1, pady=1)
        outer.grid(row=row, column=col, sticky="nsew", padx=6, pady=2)

        card = tk.Frame(outer, bg="#ffffff", padx=14, pady=12)
        card.pack(fill="both", expand=True)

        tk.Label(
            card,
            text=title,
            bg="#ffffff",
            fg="#0f172a",
            font=("Segoe UI", 11, "bold"),
            anchor="w",
        ).pack(fill="x", pady=(0, 6))

        tk.Frame(card, bg="#e2e8f0", height=1).pack(fill="x", pady=(0, 8))
        return card

    def _buildTileMotion(self, parent: tk.Frame, col: int) -> None:
        """Tile 1: Decoupled 4-Tab SimTools-style 6DoF Motion & Tuning launcher."""
        card = self._createCardFrame(parent, 0, col, "1. 6DoF Motion & Tuning Studio")

        tk.Label(
            card,
            text="Vollständiges 4-Tab Tuning- & Hardware-Tool (Achsen-Intensität, Manuell-Test, Einzelmotor, Debug).",
            bg="#ffffff",
            fg="#475569",
            font=("Segoe UI", 9),
            wraplength=310,
            justify="left",
            anchor="w",
        ).pack(fill="x", pady=(0, 8))

        ttk.Label(card, textvariable=self._motionInfoVar, style="Mono.TLabel").pack(fill="x", pady=2)
        ttk.Label(card, textvariable=self._udpStatusVar, style="Mono.TLabel").pack(fill="x", pady=2)
        ttk.Label(card, textvariable=self._motionPoseVar, style="Mono.TLabel").pack(fill="x", pady=2)

        btnFrame = tk.Frame(card, bg="#ffffff")
        btnFrame.pack(side="bottom", fill="x", pady=(10, 0))

        self._open3dBtn = tk.Button(
            btnFrame,
            text="3D Plattform-Visualisierung öffnen",
            bg="#334155",
            fg="#ffffff",
            activebackground="#1e293b",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            pady=6,
            bd=0,
            command=self._open3dVisualizer,
        )
        self._open3dBtn.pack(fill="x", pady=(0, 6))

        self._openMotionBtn = tk.Button(
            btnFrame,
            text="6DoF Motion & Tuning öffnen",
            bg="#0284c7",
            fg="#ffffff",
            activebackground="#0369a1",
            activeforeground="#ffffff",
            font=("Segoe UI", 10, "bold"),
            pady=8,
            bd=0,
            command=self._openMotionStudio,
        )
        self._openMotionBtn.pack(fill="x")

    def _buildTileAdminQueue(self, parent: tk.Frame, col: int) -> None:
        """Tile 2: Browser Admin Control Center launcher + quick inline queue controls."""
        card = self._createCardFrame(parent, 0, col, "2. Messe-Leitstand & Queue-Manager")

        ttk.Label(card, textvariable=self._queueActiveVar, style="Mono.TLabel").pack(fill="x", pady=2)
        ttk.Label(card, textvariable=self._queueCountsVar, style="Mono.TLabel").pack(fill="x", pady=2)
        ttk.Label(card, textvariable=self._queueMsgVar, style="Muted.TLabel").pack(fill="x", pady=(4, 0))

        bottom = tk.Frame(card, bg="#ffffff")
        bottom.pack(side="bottom", fill="x", pady=(10, 0))

        quickRow = tk.Frame(bottom, bg="#ffffff")
        quickRow.pack(fill="x", pady=(0, 6))

        webState = "normal" if self._webServer is not None else "disabled"
        for label, bgCol, actCol, handler in (
            ("Aufrufen", "#d97706", "#b45309", lambda: self._runQueueTrigger("call")),
            ("Start",    "#16a34a", "#15803d", lambda: self._runQueueTrigger("start")),
            ("Ende",     "#dc2626", "#b91c1c", lambda: self._runQueueTrigger("complete")),
        ):
            tk.Button(
                quickRow,
                text=label,
                bg=bgCol,
                fg="#ffffff",
                activebackground=actCol,
                activeforeground="#ffffff",
                font=("Segoe UI", 9, "bold"),
                pady=5,
                bd=0,
                state=webState,
                command=handler,
            ).pack(side="left", fill="x", expand=True, padx=2)

        tk.Button(
            bottom,
            text="Admin-Leitstand im Browser öffnen",
            bg="#0f172a",
            fg="#ffffff",
            activebackground="#1e293b",
            activeforeground="#ffffff",
            font=("Segoe UI", 10, "bold"),
            pady=8,
            bd=0,
            state=webState,
            command=self._openAdminWeb,
        ).pack(fill="x")

    def _buildTileStandTv(self, parent: tk.Frame, col: int) -> None:
        """Tile 3: Dedicated 2nd-monitor Stand-TV & Leaderboard view launcher."""
        card = self._createCardFrame(parent, 0, col, "3. Stand-TV Display (2. Monitor)")

        tk.Label(
            card,
            text="Vollbild-Ansicht (/tv) für den zweiten Monitor: Aktiver Fahrer, Warteschlange, Leaderboard & großer QR-Code.",
            bg="#ffffff",
            fg="#475569",
            font=("Segoe UI", 9),
            wraplength=310,
            justify="left",
            anchor="w",
        ).pack(fill="x", pady=(0, 8))

        ttk.Label(card, textvariable=self._tvModeVar, style="Mono.TLabel").pack(fill="x", pady=2)
        ttk.Label(card, textvariable=self._tvLeaderVar, style="Mono.TLabel").pack(fill="x", pady=2)

        bottom = tk.Frame(card, bg="#ffffff")
        bottom.pack(side="bottom", fill="x", pady=(10, 0))
        webState = "normal" if self._webServer is not None else "disabled"

        tk.Button(
            bottom,
            text="TV-URL in Zwischenablage kopieren",
            bg="#e2e8f0",
            fg="#0f172a",
            activebackground="#cbd5e1",
            font=("Segoe UI", 9, "bold"),
            pady=5,
            bd=0,
            state=webState,
            command=self._copyTvUrl,
        ).pack(fill="x", pady=(0, 6))

        tk.Button(
            bottom,
            text="Stand-TV Vollbild öffnen (/tv)",
            bg="#1e293b",
            fg="#ffffff",
            activebackground="#0f172a",
            activeforeground="#ffffff",
            font=("Segoe UI", 10, "bold"),
            pady=8,
            bd=0,
            state=webState,
            command=self._openTvWeb,
        ).pack(fill="x")

    def _buildTileOverlay(self, parent: tk.Frame, col: int) -> None:
        """Tile 4: Always-on-Top In-Game Mini-Overlay toggle card."""
        card = self._createCardFrame(parent, 0, col, "4. F1 In-Game Mini-Overlay")

        tk.Label(
            card,
            text="Kompaktes Always-on-Top HUD oben rechts über F1 24. Zeigt aktiven Fahrer, Timer und 1-Klick Aufrufen / Start / Ende ohne Alt-Tab.",
            bg="#ffffff",
            fg="#475569",
            font=("Segoe UI", 9),
            wraplength=310,
            justify="left",
            anchor="w",
        ).pack(fill="x", pady=(0, 10))

        self._overlayStatusBadge = tk.Label(
            card,
            textvariable=self._overlayInfoVar,
            bg="#e2e8f0",
            fg="#0f172a",
            font=("Consolas", 9, "bold"),
            padx=8,
            pady=4,
            anchor="w",
        )
        self._overlayStatusBadge.pack(fill="x", pady=4)

        bottom = tk.Frame(card, bg="#ffffff")
        bottom.pack(side="bottom", fill="x", pady=(10, 0))
        webState = "normal" if self._webServer is not None else "disabled"

        self._mockRaceBtn = tk.Button(
            bottom,
            text="Home-Test: Mock F1-24 Rennen Ein/Aus",
            bg="#475569",
            fg="#ffffff",
            activebackground="#334155",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            pady=6,
            bd=0,
            command=self._toggleMockRace,
        )
        self._mockRaceBtn.pack(fill="x", pady=(0, 6))

        self._overlayToggleBtn = tk.Button(
            bottom,
            text="In-Game Mini-Overlay Ein/Aus",
            bg="#16a34a",
            fg="#ffffff",
            activebackground="#15803d",
            activeforeground="#ffffff",
            font=("Segoe UI", 10, "bold"),
            pady=8,
            bd=0,
            state=webState,
            command=self._toggleMiniOverlay,
        )
        self._overlayToggleBtn.pack(fill="x")

    def _buildTileSystemAndQr(self, parent: tk.Frame, col: int) -> None:
        """Tile 5: Webserver, Ngrok auto-detect, Check-in URL tools, and live QR preview."""
        card = self._createCardFrame(parent, 0, col, "5. System-, Ngrok-Tunnel-Status & Live QR-Check-in")

        split = tk.Frame(card, bg="#ffffff")
        split.pack(fill="both", expand=True)

        leftCol = tk.Frame(split, bg="#ffffff")
        leftCol.pack(side="left", fill="both", expand=True, padx=(0, 14))

        ttk.Label(leftCol, textvariable=self._webLocalVar, style="Mono.TLabel").pack(fill="x", pady=2)
        ttk.Label(leftCol, textvariable=self._publicUrlVar, style="Mono.TLabel").pack(fill="x", pady=2)
        ttk.Label(leftCol, textvariable=self._tunnelNoteVar, style="Muted.TLabel").pack(fill="x", pady=(2, 8))

        btnStack = tk.Frame(leftCol, bg="#ffffff")
        btnStack.pack(side="bottom", fill="x")
        webState = "normal" if self._webServer is not None else "disabled"

        tk.Button(
            btnStack,
            text="Ngrok automatisch erkennen (Port 4040)",
            bg="#0284c7",
            fg="#ffffff",
            activebackground="#0369a1",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            pady=6,
            bd=0,
            state=webState,
            command=self._onDetectNgrokClicked,
        ).pack(fill="x", pady=(0, 6))

        subBtns = tk.Frame(btnStack, bg="#ffffff")
        subBtns.pack(fill="x")

        tk.Button(
            subBtns,
            text="Check-in URL kopieren",
            bg="#e2e8f0",
            fg="#0f172a",
            activebackground="#cbd5e1",
            font=("Segoe UI", 9, "bold"),
            pady=6,
            bd=0,
            state=webState,
            command=self._copyCheckinUrl,
        ).pack(side="left", fill="x", expand=True, padx=(0, 3))

        tk.Button(
            subBtns,
            text="Check-in im Browser testen",
            bg="#1e293b",
            fg="#ffffff",
            activebackground="#0f172a",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            pady=6,
            bd=0,
            state=webState,
            command=self._openCheckinWeb,
        ).pack(side="left", fill="x", expand=True, padx=(3, 0))

        rightCol = tk.Frame(split, bg="#f8fafc", padx=8, pady=8, highlightbackground="#cbd5e1", highlightthickness=1)
        rightCol.pack(side="right", anchor="n")

        self._qrImageLabel = tk.Label(rightCol, bg="#ffffff")
        self._qrImageLabel.pack()
        tk.Label(
            rightCol,
            text="Live QR → /checkin",
            bg="#f8fafc",
            fg="#334155",
            font=("Consolas", 8, "bold"),
        ).pack(pady=(6, 0))

    # =========================================================================
    # HARDWARE & LAUNCHER ACTIONS
    # =========================================================================

    def _refreshComPorts(self) -> None:
        """Scans system COM ports and updates the top header dropdown."""
        ports     = self._serial.listAvailablePorts()
        portNames = [p[0] for p in ports]
        if self._profileMgr.hardware.serialPort not in portNames:
            portNames.insert(0, self._profileMgr.hardware.serialPort)
        self._portCombo["values"] = portNames

    def _attemptInitialConnection(self) -> None:
        """Attempts initial serial connection and pushes saved ESP32 timings if connected."""
        if self._serial.connect(
            port=self._profileMgr.hardware.serialPort,
            baudRate=self._profileMgr.hardware.baudRate,
        ):
            self._serial.applyHardwareConfig(self._profileMgr.hardware)

    def _toggleSerialConnection(self) -> None:
        """Connects or disconnects the ESP32 USB serial port."""
        if self._serial.isConnected:
            self._serial.disconnect()
            self._flashHubFeedback("ESP32 USB getrennt", "#475569")
            return

        selectedPort = self._portVar.get().strip()
        self._profileMgr.hardware.serialPort = selectedPort
        self._profileMgr.saveConfig()

        if self._serial.connect(port=selectedPort, baudRate=self._profileMgr.hardware.baudRate):
            self._serial.applyHardwareConfig(self._profileMgr.hardware)
            self._flashHubFeedback(f"✓ ESP32 verbunden ({selectedPort})")
        else:
            self._flashHubFeedback(f"COM-Port {selectedPort} nicht erreichbar", "#dc2626")

    def _onRemoteStartClicked(self) -> None:
        """Sends CSTARTX homing/run command to ESP32 and shows live feedback."""
        self._serial.sendRemoteStart()
        self._flashHubFeedback("✓ ESP32 START gesendet (Nullen)")

    def _onRemoteStopClicked(self) -> None:
        """Stops active F1 UDP telemetry and commands ESP32 down to Entry Base position."""
        if self._f1Module.isRunning:
            self._f1Module.stopBackground()
        self._serial.sendRemoteStop()
        self._flashHubFeedback("✓ STOP / Einstiegsfahrt gesendet", "#d97706")

    def _toggleF1Telemetry(self) -> None:
        """Starts or stops the background F1 24 UDP telemetry listener."""
        if self._f1Module.isRunning:
            self._f1Module.stopBackground()
            self._flashHubFeedback("F1 24 UDP Listener gestoppt", "#475569")
            return
        self._f1Module.startBackground(udpPort=self._profileMgr.hardware.f1UdpPort)
        self._flashHubFeedback(f"✓ F1 UDP aktiv (Port {self._profileMgr.hardware.f1UdpPort})")

    def _openMotionStudio(self) -> None:
        """Opens or brings forward the decoupled 4-Tab 6DoF Motion & Tuning window."""
        if self._root is not None:
            self._motionApp.openAsChildWindow(self._root)
            self._flashHubFeedback("6DoF Motion Studio geöffnet", "#0284c7")

    def _isMesseModeActive(self) -> bool:
        """Returns True when Messe Mode (auto-cycle queue & overlay) is active."""
        if self._webServer is not None:
            mode = self._webServer.db.getAllSettings().get("operatingMode", "MESSE")
            return mode == "MESSE"
        return False

    def _toggleMesseMode(self) -> None:
        """Toggles between Messe Mode (Queue + Overlay + Auto-Cycle) and Freizeit Mode (Free 6DoF)."""
        if self._isMesseModeActive():
            self._enterFreePlayMode()
        else:
            self._runOneClickMesseStart()

    def _enterFreePlayMode(self) -> None:
        """Switches off Messe queue/overlay automation so direct SimTools-style 6DoF driving works immediately."""
        if not self._serial.isConnected:
            self._attemptInitialConnection()
        if not self._f1Module.isRunning:
            self._f1Module.startBackground(udpPort=self._profileMgr.hardware.f1UdpPort)

        if self._sessionEngine is not None:
            self._sessionEngine.enterFreePlayMode()
        else:
            if self._webServer is not None:
                self._webServer.db.updateSettings({"operatingMode": "FREE_PLAY", "autoCycleEnabled": False})
            self._f1Module.setMotionStreaming(True)
            if self._serial.isConnected:
                self._serial.applyHardwareConfig(self._profileMgr.hardware)
                self._serial.sendRemoteStart()

        if self._miniOverlay is not None and self._miniOverlay.isVisible:
            self._miniOverlay.toggle()

        self._syncOverlayControls()
        self._refreshQueueAndTunnelTiles(force=True)
        self._flashHubFeedback("✓ FREIZEIT-MODUS AKTIV · Direktes 6DoF-Fahren ohne Queue", "#0284c7")

    def _runOneClickMesseStart(self) -> None:
        """Enables Messe mode: connects hardware/UDP/Ngrok, opens overlay, and loads 1st driver."""
        if not self._serial.isConnected:
            self._attemptInitialConnection()
        if not self._f1Module.isRunning:
            self._f1Module.startBackground(udpPort=self._profileMgr.hardware.f1UdpPort)
        self._autoStartNgrokTunnel()

        startedEntry = None
        if self._sessionEngine is not None:
            startedEntry = self._sessionEngine.enableAutoStartFromIdle()
        elif self._webServer is not None:
            self._webServer.db.updateSettings({"operatingMode": "MESSE", "autoCycleEnabled": True})

        if self._webServer is not None and (self._miniOverlay is None or not self._miniOverlay.isVisible):
            self._toggleMiniOverlay()
        elif self._miniOverlay is not None and self._miniOverlay.isVisible and self._webServer is not None:
            self._miniOverlay.refreshFromState(
                self._webServer.db.getPublicState(self._webServer.getHardwareSnapshot())
            )

        self._syncOverlayControls()
        self._refreshQueueAndTunnelTiles(force=True)
        if startedEntry is not None:
            self._flashHubFeedback(
                f"✓ MESSE-MODUS AKTIV · Fahrer #{startedEntry['ticketNumber']} {startedEntry['nickname']} bereit!"
            )
        else:
            self._flashHubFeedback("✓ MESSE-MODUS AKTIV · Erster Check-in startet automatisch!")

    @staticmethod
    def _findNgrokExecutable() -> Optional[str]:
        """Resolves ngrok executable via PATH or standard portable Windows install locations."""
        found = shutil.which("ngrok")
        if found:
            return found
        if sys.platform.startswith("win"):
            wingetGlob = os.path.expandvars(r"%LOCALAPPDATA%\Microsoft\WinGet\Packages\Ngrok.Ngrok*\ngrok.exe")
            for candidate in glob.glob(wingetGlob):
                if os.path.isfile(candidate):
                    return candidate
            for fallback in (
                os.path.expandvars(r"%USERPROFILE%\bin\ngrok.exe"),
                r"C:\ngrok\ngrok.exe",
            ):
                if os.path.isfile(fallback):
                    return fallback
        return None

    def _applyDetectedNgrokUrl(self, detectedUrl: str) -> None:
        """Stores a detected Ngrok URL into booth settings and updates QR/labels."""
        if self._webServer is None or not detectedUrl:
            return
        self._webServer.db.updateSettings({"publicBaseUrl": detectedUrl})
        self._webServer.wsHub.scheduleBroadcast(self._webServer.db, self._webServer.getHardwareSnapshot())
        self._tunnelNoteVar.set(f"Ngrok aktiv: {detectedUrl}")
        self._refreshQueueAndTunnelTiles(force=True)
        self._flashHubFeedback("✓ Ngrok Tunnel aktiv & QR aktualisiert")

    def _autoStartNgrokTunnel(self) -> None:
        """Launches hidden ngrok tunnel automatically if no active tunnel exists on port 4040."""
        if self._webServer is None:
            return
        port = int(self._webServer.port)

        def _worker() -> None:
            existing = detectNgrokPublicUrl(localPort=port)
            if existing:
                if self._root is not None:
                    self._root.after(0, lambda url=existing: self._applyDetectedNgrokUrl(url))
                return

            exe = self._findNgrokExecutable()
            if not exe:
                return

            if self._ngrokProc is None or self._ngrokProc.poll() is not None:
                flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
                ngrokDomain = str(
                    getattr(self._profileMgr.hardware, "ngrokDomain", "") or self.NGROK_DOMAIN or ""
                ).strip()
                ngrokCmd = [exe, "http"]
                if ngrokDomain:
                    ngrokCmd.append(f"--domain={ngrokDomain}")
                ngrokCmd.append(str(port))
                try:
                    self._ngrokProc = subprocess.Popen(
                        ngrokCmd,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        creationflags=flags,
                    )
                except Exception:
                    return

            for _ in range(5):
                time.sleep(1.0)
                detected = detectNgrokPublicUrl(localPort=port)
                if detected:
                    if self._root is not None:
                        self._root.after(0, lambda url=detected: self._applyDetectedNgrokUrl(url))
                    return

        threading.Thread(target=_worker, daemon=True).start()

    def _runQueueTrigger(self, action: str) -> None:
        """Executes a 1-click queue transition directly from Tile 2."""
        if self._webServer is None:
            return
        try:
            if action == "call":
                entry = self._webServer.triggerCallNext()
                self._queueMsgVar.set(f"Aufgerufen: #{entry['ticketNumber']} {entry['nickname']}")
            elif action == "start":
                entry = self._webServer.triggerStartNext()
                self._queueMsgVar.set(f"Gestartet: {entry['nickname']} ({entry['experiencePreset']})")
            elif action == "complete":
                entry = self._webServer.triggerCompleteActive()
                self._queueMsgVar.set(f"Beendet: #{entry['ticketNumber']} {entry['nickname']}")
            self._refreshQueueAndTunnelTiles(force=True)
            self._flashHubFeedback(f"✓ Queue-Aktion ({action})")
        except QueueError as exc:
            self._queueMsgVar.set(str(exc))
            self._flashHubFeedback(str(exc), "#d97706")

    def _openAdminWeb(self) -> None:
        """Opens the pre-authenticated HEXADRIVE Admin Control Center in the browser."""
        if self._webServer is not None:
            webbrowser.open(self._webServer.getLocalControlCenterUrl())
            self._flashHubFeedback("Admin-Leitstand im Browser geöffnet", "#0284c7")

    def _openTvWeb(self) -> None:
        """Opens the 2nd-monitor Stand-TV route in the browser."""
        if self._webServer is not None:
            webbrowser.open(self._webServer.getLocalTvUrl())
            self._flashHubFeedback("Stand-TV im Browser geöffnet", "#0284c7")

    def _openCheckinWeb(self) -> None:
        """Opens the configured public/local /checkin page in the browser for quick testing."""
        if self._webServer is None:
            return
        settings = self._webServer.db.getAllSettings()
        baseUrl  = settings["publicBaseUrl"].rstrip("/")
        webbrowser.open(f"{baseUrl}/checkin")
        self._flashHubFeedback("Check-in Seite geöffnet", "#0284c7")

    def _copyCheckinUrl(self) -> None:
        """Copies the active /checkin URL (Ngrok or local) to the system clipboard."""
        if self._root is None or self._webServer is None:
            return
        settings   = self._webServer.db.getAllSettings()
        checkinUrl = f"{settings['publicBaseUrl'].rstrip('/')}/checkin"
        self._root.clipboard_clear()
        self._root.clipboard_append(checkinUrl)
        self._tunnelNoteVar.set("Check-in URL in Zwischenablage kopiert.")
        self._flashHubFeedback("✓ Check-in URL kopiert")

    def _copyTvUrl(self) -> None:
        """Copies the /tv Stand-TV URL to the system clipboard."""
        if self._root is None or self._webServer is None:
            return
        tvUrl = self._webServer.getLocalTvUrl()
        self._root.clipboard_clear()
        self._root.clipboard_append(tvUrl)
        self._queueMsgVar.set("Stand-TV URL in Zwischenablage kopiert.")
        self._flashHubFeedback("✓ Stand-TV URL kopiert")

    def _onDetectNgrokClicked(self) -> None:
        """Queries local Ngrok API on port 4040 and updates publicBaseUrl + live QR preview."""
        if self._webServer is None:
            return
        detected = detectNgrokPublicUrl(localPort=self._webServer.port)
        if detected:
            self._applyDetectedNgrokUrl(detected)
        else:
            self._tunnelNoteVar.set("Kein Tunnel auf Port 4040 — starte Ngrok automatisch...")
            self._autoStartNgrokTunnel()
            self._flashHubFeedback("Ngrok-Start angestoßen...", "#0284c7")

    def _toggleMiniOverlay(self) -> None:
        """Shows or hides the borderless Always-on-Top In-Game Mini-Overlay."""
        if self._root is None or self._webServer is None:
            return
        if self._miniOverlay is None:
            self._miniOverlay = InGameMiniOverlay(
                self._root,
                self._webServer,
                sessionEngine=self._sessionEngine,
            )
        visible = self._miniOverlay.toggle()
        self._syncOverlayControls()
        self._flashHubFeedback("✓ In-Game Overlay AKTIV" if visible else "In-Game Overlay ausgeblendet", "#16a34a" if visible else "#475569")

    def _getLive3dState(self):
        """Returns live pose, angles, G-loads, and mock status for the 3D visualizer."""
        return (
            self._f1Module.lastPose,
            self._f1Module.lastAnglesRad,
            self._f1Module.lastGLong,
            self._f1Module.lastGLat,
            self._f1Module.lastGVert,
            self._mockSender.isRunning,
        )

    def _open3dVisualizer(self) -> None:
        """Opens the real-time 3D Stewart platform wireframe/joint visualizer."""
        if self._root is None:
            return
        self._platform3dWin.openWindow(self._root, self._getLive3dState)

    def _toggleMockRace(self) -> bool:
        """Starts or stops the built-in F1 24 mock telemetry stream for home testing."""
        running = self._mockSender.toggle(targetPort=self._f1Module.udpPort)
        if running and not self._f1Module.isRunning:
            self._f1Module.startBackground()
        self._syncOverlayControls()
        self._flashHubFeedback("✓ Mock-F1 Rennen LÄUFT" if running else "Mock-F1 gestoppt", "#d97706" if running else "#475569")
        return running

    # =========================================================================
    # PERIODIC 20 HZ SYNC LOOP & SHUTDOWN
    # =========================================================================

    def _scheduleUiUpdate(self) -> None:
        """Polls serial state once centrally and updates all 5 Hub tiles + Mini-Overlay."""
        if self._root is None:
            return

        self._serial.pollIncoming()
        self._handleAutoReconnect()
        self._updateHeaderIndicators()
        self._updateMotionTile()
        self._syncOverlayControls()
        self._refreshQueueAndTunnelTiles(force=False)

        self._updateLoopId = self._root.after(self.UI_REFRESH_MS, self._scheduleUiUpdate)

    def _handleAutoReconnect(self) -> None:
        """Reconnects automatically when USB serial drops and autoReconnect is enabled."""
        if self._serial.isConnected or not self._profileMgr.hardware.autoReconnect:
            return
        now = time.time()
        if (now - self._lastReconnectAttempt) * 1000.0 >= self.AUTO_RECONNECT_MS:
            self._lastReconnectAttempt = now
            if self._serial.connect(
                port=self._profileMgr.hardware.serialPort,
                baudRate=self._profileMgr.hardware.baudRate,
            ):
                self._serial.applyHardwareConfig(self._profileMgr.hardware)

    def _updateHeaderIndicators(self) -> None:
        """Updates top-bar connection, ESP32 E-Stop, and F1 UDP button states."""
        if self._serial.isConnected:
            self._connBadge.configure(text=f"VERBUNDEN ({self._serial.port})", bg="#16a34a", fg="#ffffff")
            self._connectBtn.configure(text="Trennen")
        else:
            self._connBadge.configure(text="GETRENNT", bg="#475569", fg="#ffffff")
            self._connectBtn.configure(text="Verbinden")

        hw = self._serial.hardwareStatus
        if hw.eStopActive or hw.stateId == 9:
            self._espBadge.configure(text="NOT-AUS AKTIV!", bg="#dc2626", fg="#ffffff")
        elif hw.stateId == 5:
            self._espBadge.configure(text="ESP32: RUNNING", bg="#16a34a", fg="#ffffff")
        elif hw.stateId in (1, 2, 3, 4):
            self._espBadge.configure(text=f"ESP32: {hw.stateName}", bg="#0284c7", fg="#ffffff")
        elif hw.stateId in (6, 7, 8):
            self._espBadge.configure(text=f"ESP32: {hw.stateName}", bg="#d97706", fg="#ffffff")
        else:
            self._espBadge.configure(text=f"ESP32: {hw.stateName}", bg="#334155", fg="#ffffff")

        if self._f1Module.isRunning:
            self._f1ToggleBtn.configure(text="F1 24 TELEMETRIE STOPPEN", bg="#dc2626", activebackground="#b91c1c")
        else:
            self._f1ToggleBtn.configure(text="F1 24 TELEMETRIE STARTEN", bg="#0284c7", activebackground="#0369a1")

    def _updateMotionTile(self) -> None:
        """Refreshes live preset, F1 telemetry rate, pose, and Motion Studio status."""
        self._motionInfoVar.set(f"Spiel: {self._profileMgr.selectedGame} | Preset: {self._profileMgr.activePreset}")

        if self._f1Module.isRunning and self._f1Module.isReceivingPackets:
            self._udpStatusVar.set(
                f"F1 UDP: AKTIV ({self._f1Module.packetRateHz:4.1f} Hz · Port {self._f1Module.udpPort})"
            )
            poseTxt = (
                f"Pose: P {self._f1Module.lastPose.pitchDeg:+.1f}° | R {self._f1Module.lastPose.rollDeg:+.1f}° | "
                f"G: {self._f1Module.lastGLong:+.2f}/{self._f1Module.lastGLat:+.2f}G"
            )
        elif self._f1Module.isRunning:
            self._udpStatusVar.set(f"F1 UDP: Wartet auf F1 24 Pakete (Port {self._f1Module.udpPort})...")
            poseTxt = f"Fenster: {'Offen' if self._motionApp.isWindowOpen else 'Geschlossen'}"
        else:
            self._udpStatusVar.set("F1 UDP: Gestoppt")
            poseTxt = f"Motion-Fenster: {'Geöffnet' if self._motionApp.isWindowOpen else 'Geschlossen'}"

        self._motionPoseVar.set(poseTxt)
        self._openMotionBtn.configure(
            text="6DoF Motion & Tuning fokussieren" if self._motionApp.isWindowOpen else "6DoF Motion & Tuning öffnen"
        )

    def _syncOverlayControls(self) -> None:
        """Updates Tile 4 status badge/button and top Messe-Modus toggle button."""
        messeOn = self._isMesseModeActive()
        if hasattr(self, "_oneClickStartBtn"):
            if messeOn:
                self._oneClickStartBtn.configure(
                    text="🟢 MESSE-MODUS: AN (Klick → Freizeit)",
                    bg="#16a34a",
                    activebackground="#15803d",
                )
            else:
                self._oneClickStartBtn.configure(
                    text="⚪ MESSE-MODUS: AUS (Freizeit · Klick → AN)",
                    bg="#475569",
                    activebackground="#334155",
                )

        mockRunning = self._mockSender.isRunning
        self._mockRaceBtn.configure(
            text="Home-Test: Mock F1-24 LÄUFT (Stoppen)" if mockRunning else "Home-Test: Mock F1-24 Rennen Ein/Aus",
            bg="#d97706" if mockRunning else "#475569",
            activebackground="#b45309" if mockRunning else "#334155",
        )
        if self._webServer is None:
            return
        visible = self._miniOverlay is not None and self._miniOverlay.isVisible
        self._overlayInfoVar.set("In-Game HUD: AKTIV (Always-on-Top)" if visible else "In-Game HUD: Ausgeblendet")
        self._overlayStatusBadge.configure(
            bg="#dcfce7" if visible else "#e2e8f0",
            fg="#14532d" if visible else "#0f172a",
        )
        self._overlayToggleBtn.configure(
            text="In-Game Mini-Overlay: AN (Ausblenden)" if visible else "In-Game Mini-Overlay Ein/Aus",
            bg="#d97706" if visible else "#16a34a",
            activebackground="#b45309" if visible else "#15803d",
        )

    def _refreshQueueAndTunnelTiles(self, force: bool = False) -> None:
        """Broadcasts hardware changes and refreshes Queue, Stand-TV, Overlay, and QR preview."""
        if self._webServer is None:
            self._updateQrPreview("http://127.0.0.1:8000/checkin")
            return

        self._webServer.notifyHardwareStateIfChanged()

        now = time.time()
        if not force and (now - self._lastQueueRefresh) < self.QUEUE_REFRESH_SEC:
            return
        self._lastQueueRefresh = now

        publicState = (
            self._webServer.getPublicStateSnapshot()
            if hasattr(self._webServer, "getPublicStateSnapshot")
            else self._webServer.db.getPublicState(self._webServer.getHardwareSnapshot())
        )
        self._applyQueueStateToTiles(publicState)

        if self._miniOverlay is not None and self._miniOverlay.isVisible:
            self._miniOverlay.refreshFromState(publicState)

    def _applyQueueStateToTiles(self, state: Dict[str, Any]) -> None:
        """Populates Tile 2, Tile 3, and Tile 5 labels plus live QR image from public state."""
        settings = state.get("settings", {})
        active   = state.get("activeDriver")
        called   = state.get("calledDrivers") or []
        waiting  = state.get("waitingQueue") or []
        board    = state.get("leaderboard") or []

        if active:
            remSec = max(0, int(active.get("remainingSec", 0)))
            self._queueActiveVar.set(
                f"Aktiv: #{active['ticketNumber']} {active['nickname']} ({remSec // 60:02d}:{remSec % 60:02d})"
            )
        else:
            self._queueActiveVar.set("Aktiv: Kein Fahrer aktiv")

        track = settings.get("activeTrack", "Red Bull Ring")
        self._queueCountsVar.set(f"Wartend: {len(waiting)} | Aufgerufen: {len(called)} | {track}")

        mode      = settings.get("operatingMode", "MESSE")
        checkinOn = "OFFEN" if settings.get("checkinEnabled", True) else "PAUSIERT"
        self._tvModeVar.set(f"Modus: {mode} | Check-in: {checkinOn}")

        if board:
            top = board[0]
            self._tvLeaderVar.set(f"Top-Zeit: {top['nickname']} ({top['lapTimeFormatted']})")
        else:
            self._tvLeaderVar.set("Top-Zeit: Noch keine Rundenzeit")

        baseUrl    = str(settings.get("publicBaseUrl", f"http://127.0.0.1:{self._webServer.port}")).rstrip("/")
        checkinUrl = f"{baseUrl}/checkin"
        self._publicUrlVar.set(f"Check-in URL: {checkinUrl}")
        if "ngrok" in baseUrl.lower():
            self._tunnelNoteVar.set("Ngrok: HTTPS-Tunnel aktiv")
        self._updateQrPreview(checkinUrl)

    def _updateQrPreview(self, targetUrl: str) -> None:
        """Re-renders the inline 136x136 QR preview image only when the target URL changes."""
        if targetUrl == self._cachedQrUrl:
            return
        self._cachedQrUrl = targetUrl
        img = generateQrImage(dataText=targetUrl, boxSize=5, border=2)
        img = img.resize((self.QR_PREVIEW_PX, self.QR_PREVIEW_PX), Image.Resampling.NEAREST)
        self._qrPhotoImage = ImageTk.PhotoImage(img)
        self._qrImageLabel.configure(image=self._qrPhotoImage)

    def _onCloseWindow(self) -> None:
        """Cleanly tears down Hub, child Motion window, Mini-Overlay, Ngrok, F1 stream, web server, and serial."""
        if self._updateLoopId is not None and self._root is not None:
            try:
                self._root.after_cancel(self._updateLoopId)
            except tk.TclError:
                pass
            self._updateLoopId = None

        if self._feedbackClearId is not None and self._root is not None:
            try:
                self._root.after_cancel(self._feedbackClearId)
            except tk.TclError:
                pass
            self._feedbackClearId = None

        if self._ngrokProc is not None and self._ngrokProc.poll() is None:
            try:
                self._ngrokProc.terminate()
                self._ngrokProc.wait(timeout=2.0)
            except Exception:
                pass
            self._ngrokProc = None

        if self._motionApp.isWindowOpen:
            self._motionApp._onCloseWindow()
        if self._platform3dWin.isOpen:
            self._platform3dWin.closeWindow()
        if self._miniOverlay is not None:
            self._miniOverlay.destroy()
            self._miniOverlay = None
        self._mockSender.stop()
        if self._sessionEngine is not None:
            self._sessionEngine.stop()
        if self._f1Module.isRunning:
            self._f1Module.stopBackground()
        if self._webServer is not None:
            self._webServer.stop()

        self._profileMgr.saveConfig()
        self._serial.close()
        if self._root is not None:
            try:
                self._root.destroy()
            except tk.TclError:
                pass
            self._root = None
