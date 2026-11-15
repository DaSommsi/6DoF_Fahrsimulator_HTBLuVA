"""Complete 4-Tab SimTools-Style GUI Control Center for the 6DoF Driving Simulator."""

import math
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk
from typing import Dict, List, Optional
import webbrowser

from controller.config import (
    MAX_HEAVE_CM,
    MAX_PITCH_DEG,
    MAX_ROLL_DEG,
    MAX_SERVO_ANGLE_RAD,
    MAX_SURGE_CM,
    MAX_SWAY_CM,
    MAX_YAW_DEG,
    MIN_SERVO_ANGLE_RAD,
    NEUTRAL_ANGLE_RAD,
)
from controller.games.f1_telemetry import F1TelemetryModule
from controller.gui.ingame_overlay import InGameMiniOverlay
from controller.gui.tooltip import HoverToolTip, createInfoBadge
from controller.kinematics import PlatformPose, StewartKinematics
from controller.profile_manager import ProfileManager
from controller.serial_client import EspSerialClient
from controller.web.server import HexaDriveWebServer


class SimulatorControlCenterApp:
    """
    Main GUI application uniting ESP32 connection management, F1 24 telemetry control,
    live game motion tuning with presets, manual 6DoF/angle/sine testing, and hardware
    debugging (single-motor test, inductive sensor monitor, live speed/position config,
    serial terminal, and CSV telemetry logger).
    """

    UI_REFRESH_MS     = 50
    AUTO_RECONNECT_MS = 3000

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

        self._webServer = webServer
        if self._webServer is not None:
            self._webServer.serialClient = self._serial
            self._webServer.profileMgr   = self._profileMgr

        self._root: Optional[tk.Tk] = None
        self._miniOverlay: Optional[InGameMiniOverlay] = None
        self._lastReconnectAttempt: float = 0.0
        self._lastQueueRefresh: float = 0.0
        self._lastKnownLogCount: int = 0

        self._sineActive: bool = False
        self._sineStartTime: float = 0.0

        self._currentPose = PlatformPose()
        self._singleMotorAnglesRad: List[float] = [NEUTRAL_ANGLE_RAD] * 6

        self._tuningVars: Dict[str, tk.DoubleVar] = {}
        self._invertVars: Dict[str, tk.BooleanVar] = {}
        self._poseVars: Dict[str, tk.DoubleVar] = {}
        self._singleMotorVars: List[tk.DoubleVar] = []
        self._singleMotorDegLabels: List[ttk.Label] = []

        self._cmdAngleBars: List[ttk.Progressbar] = []
        self._cmdAngleLabels: List[ttk.Label] = []
        self._actAngleLabels: List[ttk.Label] = []
        self._sensorBadges: List[tk.Label] = []
        self._dashMotorLabels: List[ttk.Label] = []

        self._queueSummaryVar: Optional[tk.StringVar] = None
        self._overlayToggleBtn: Optional[tk.Button] = None

    def run(self) -> None:
        """Builds the Tkinter window, attempts initial serial connection, and starts the event loop."""
        self._root = tk.Tk()
        self._root.title("HEXADRIVE 6DoF Control Center - HTBLuVA")
        self._root.geometry("1220x840")
        self._root.minsize(1060, 760)

        self._configureStyles()
        self._buildTopHeaderBar()
        self._buildMainNotebook()

        self._attemptInitialConnection()
        self._root.protocol("WM_DELETE_WINDOW", self._onCloseWindow)
        self._scheduleUiUpdate()
        self._root.mainloop()

    def _configureStyles(self) -> None:
        """Configures clean, high-contrast technical widget styles."""
        style = ttk.Style(self._root)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass

        style.configure("TFrame", background="#f8fafc")
        style.configure("TLabelframe", background="#f8fafc", padding=8)
        style.configure("TLabelframe.Label", background="#f8fafc", foreground="#0f172a", font=("Segoe UI", 9, "bold"))
        style.configure("TLabel", background="#f8fafc", foreground="#1e293b", font=("Segoe UI", 9))
        style.configure("Header.TLabel", font=("Segoe UI", 10, "bold"), foreground="#0f172a")
        style.configure("Mono.TLabel", font=("Consolas", 9), foreground="#0f172a")
        style.configure("MonoBold.TLabel", font=("Consolas", 10, "bold"), foreground="#0f172a")
        style.configure("TNotebook.Tab", font=("Segoe UI", 9, "bold"), padding=(12, 6))
        style.configure("Accent.TButton", font=("Segoe UI", 9, "bold"))

    # =========================================================================
    # TOP PERSISTENT HARDWARE & CONNECTION BAR
    # =========================================================================

    def _buildTopHeaderBar(self) -> None:
        """Builds the persistent top bar with COM port controls, ESP32 state, and Start/Stop buttons."""
        headerFrame = ttk.LabelFrame(
            self._root,
            text="Hardware-Verbindung & Plattform-Hauptsteuerung (E-Stop GPIO 21 hat immer sofortigen Hardware-Vorrang)",
        )
        headerFrame.pack(fill="x", padx=10, pady=(8, 4))

        row = ttk.Frame(headerFrame)
        row.pack(fill="x")

        ttk.Label(row, text="COM-Port:").pack(side="left", padx=(2, 4))
        self._portVar = tk.StringVar(value=self._profileMgr.hardware.serialPort)
        self._portCombo = ttk.Combobox(row, textvariable=self._portVar, width=18)
        self._portCombo.pack(side="left", padx=2)
        self._refreshComPorts()

        refreshBtn = ttk.Button(row, text="Ports suchen", width=12, command=self._refreshComPorts)
        refreshBtn.pack(side="left", padx=3)
        HoverToolTip(refreshBtn, "Sucht automatisch nach allen angeschlossenen USB/COM-Geräten.")

        ttk.Label(row, text="Baud:").pack(side="left", padx=(8, 2))
        self._baudVar = tk.IntVar(value=self._profileMgr.hardware.baudRate)
        baudCombo = ttk.Combobox(
            row,
            textvariable=self._baudVar,
            values=[115200, 230400, 250000, 9600],
            width=8,
            state="readonly",
        )
        baudCombo.pack(side="left", padx=2)

        self._connectBtn = ttk.Button(row, text="Verbinden", width=12, command=self._toggleSerialConnection)
        self._connectBtn.pack(side="left", padx=4)

        self._autoReconnectVar = tk.BooleanVar(value=self._profileMgr.hardware.autoReconnect)
        autoChk = ttk.Checkbutton(
            row,
            text="Auto-Reconnect",
            variable=self._autoReconnectVar,
            command=self._onHardwareSettingChanged,
        )
        autoChk.pack(side="left", padx=4)
        HoverToolTip(autoChk, "Versucht bei Verbindungsabbruch alle 3 Sekunden automatisch neu zu verbinden.")

        self._connBadge = tk.Label(
            row,
            text="GETRENNT (Dry-Run)",
            bg="#cbd5e1",
            fg="#0f172a",
            font=("Consolas", 9, "bold"),
            padx=8,
            pady=3,
        )
        self._connBadge.pack(side="left", padx=8)

        self._espStateBadge = tk.Label(
            row,
            text="ESP32: WARTET",
            bg="#e2e8f0",
            fg="#0f172a",
            font=("Consolas", 9, "bold"),
            padx=10,
            pady=3,
        )
        self._espStateBadge.pack(side="left", padx=4)

        stopBtn = tk.Button(
            row,
            text="STOP / EINSTIEG (Unten)",
            bg="#dc2626",
            fg="#ffffff",
            activebackground="#b91c1c",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            padx=10,
            pady=2,
            command=self._onRemoteStopClicked,
        )
        stopBtn.pack(side="right", padx=4)
        HoverToolTip(
            stopBtn,
            "Entspricht dem physischen STOP-Taster (GPIO 22): Fährt die Plattform sicher ganz nach unten in die Einstiegsposition (Base).",
        )

        startBtn = tk.Button(
            row,
            text="START (Nullen -> Normal -> Aktiv)",
            bg="#16a34a",
            fg="#ffffff",
            activebackground="#15803d",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            padx=10,
            pady=2,
            command=self._onRemoteStartClicked,
        )
        startBtn.pack(side="right", padx=4)
        HoverToolTip(
            startBtn,
            "Entspricht dem physischen START-Taster (GPIO 23): Fährt nach oben zum Nullen (Induktivsensoren), danach in die Normalposition und schaltet in den Running-Modus.",
        )

    def _buildMainNotebook(self) -> None:
        """Creates the 4-tab notebook layout."""
        self._notebook = ttk.Notebook(self._root)
        self._notebook.pack(fill="both", expand=True, padx=10, pady=(4, 10))

        self._tabDashboard = ttk.Frame(self._notebook)
        self._tabTuning    = ttk.Frame(self._notebook)
        self._tabManual    = ttk.Frame(self._notebook)
        self._tabDebug     = ttk.Frame(self._notebook)

        self._notebook.add(self._tabDashboard, text=" 1. Dashboard & Spiel-Start ")
        self._notebook.add(self._tabTuning,    text=" 2. Spiel-Tuning & Profile ")
        self._notebook.add(self._tabManual,    text=" 3. Manueller Test & Manöver ")
        self._notebook.add(self._tabDebug,     text=" 4. Debug, Konsole & ESP32-Hardware ")

        self._buildTabDashboard(self._tabDashboard)
        self._buildTabTuning(self._tabTuning)
        self._buildTabManual(self._tabManual)
        self._buildTabDebug(self._tabDebug)

    # =========================================================================
    # TAB 1: DASHBOARD & SPIEL-START
    # =========================================================================

    def _buildTabDashboard(self, parent: ttk.Frame) -> None:
        """Builds Tab 1: Game selection, preset quick-switch, F1 telemetry start/stop, and live summary."""
        topGrid = ttk.Frame(parent)
        topGrid.pack(fill="x", padx=8, pady=8)
        topGrid.columnconfigure(0, weight=1)
        topGrid.columnconfigure(1, weight=1)

        # Left Card: Game & Telemetry Launcher
        gameCard = ttk.LabelFrame(topGrid, text="Spiel-Steuerung & Telemetrie-Empfänger")
        gameCard.grid(row=0, column=0, sticky="nsew", padx=(0, 6))

        r1 = ttk.Frame(gameCard)
        r1.pack(fill="x", pady=4)
        ttk.Label(r1, text="Aktives Spiel:", width=18).pack(side="left")
        self._gameSelectVar = tk.StringVar(value=self._profileMgr.selectedGame)
        gameCombo = ttk.Combobox(
            r1,
            textvariable=self._gameSelectVar,
            values=self._profileMgr.getAvailableGames(),
            state="readonly",
            width=22,
        )
        gameCombo.pack(side="left", padx=4)
        createInfoBadge(r1, "Wählt das Telemetrie-Modul aus. Aktuell ist F1 24 (UDP) konfiguriert.").pack(side="left", padx=4)

        r2 = ttk.Frame(gameCard)
        r2.pack(fill="x", pady=4)
        ttk.Label(r2, text="F1 24 UDP-Port:", width=18).pack(side="left")
        self._udpPortVar = tk.IntVar(value=self._profileMgr.hardware.f1UdpPort)
        udpEntry = ttk.Entry(r2, textvariable=self._udpPortVar, width=10)
        udpEntry.pack(side="left", padx=4)
        ttk.Label(r2, text="(Standard: 4123 in F1 Telemetrie-Einstellungen)").pack(side="left", padx=4)

        r3 = ttk.Frame(gameCard)
        r3.pack(fill="x", pady=4)
        ttk.Label(r3, text="Intensitäts-Preset:", width=18).pack(side="left")
        self._presetVar = tk.StringVar(value=self._profileMgr.activePreset)
        self._dashPresetCombo = ttk.Combobox(
            r3,
            textvariable=self._presetVar,
            values=self._profileMgr.getPresetNames(),
            state="readonly",
            width=22,
        )
        self._dashPresetCombo.pack(side="left", padx=4)
        self._dashPresetCombo.bind("<<ComboboxSelected>>", self._onPresetSelected)
        createInfoBadge(
            r3,
            "Wechselt sofort zwischen 'Sanft / Besucher', 'Standard', 'Intensiv / Racer' oder eigenen Profilen.",
        ).pack(side="left", padx=4)

        btnRow = ttk.Frame(gameCard)
        btnRow.pack(fill="x", pady=(12, 6))
        self._f1ToggleBtn = tk.Button(
            btnRow,
            text="F1 24 TELEMETRIE STARTEN",
            bg="#0284c7",
            fg="#ffffff",
            activebackground="#0369a1",
            activeforeground="#ffffff",
            font=("Segoe UI", 10, "bold"),
            pady=6,
            command=self._toggleF1Telemetry,
        )
        self._f1ToggleBtn.pack(fill="x")

        self._udpStatusLabel = ttk.Label(
            gameCard,
            text="UDP-Status: Gestoppt",
            style="MonoBold.TLabel",
        )
        self._udpStatusLabel.pack(anchor="w", pady=(6, 2))

        # Right Card: Live Telemetry & Pose Summary
        liveCard = ttk.LabelFrame(topGrid, text="Live-Telemetrie & Plattform-Status")
        liveCard.grid(row=0, column=1, sticky="nsew", padx=(6, 0))

        self._dashGForceLabel = ttk.Label(
            liveCard,
            text="G-Kräfte : Long: +0.00 G | Lat: +0.00 G | Vert: +0.00 G",
            style="Mono.TLabel",
        )
        self._dashGForceLabel.pack(anchor="w", pady=4)

        self._dashPoseLabel = ttk.Label(
            liveCard,
            text="6DoF Pose: Pitch: +0.0° | Roll: +0.0° | Yaw: +0.0° | Surge: +0.0 cm | Sway: +0.0 cm | Heave: +0.0 cm",
            style="Mono.TLabel",
        )
        self._dashPoseLabel.pack(anchor="w", pady=4)

        self._dashPacketLabel = ttk.Label(
            liveCard,
            text="Letztes Paket: A0.1000,0.1000,0.1000,0.1000,0.1000,0.1000X",
            style="Mono.TLabel",
        )
        self._dashPacketLabel.pack(anchor="w", pady=4)

        motorGrid = ttk.Frame(liveCard)
        motorGrid.pack(fill="x", pady=(8, 2))
        self._dashMotorLabels.clear()
        for i in range(6):
            lbl = ttk.Label(
                motorGrid,
                text=f"M{i + 1}: +0.100 rad (+5.7°)",
                style="Mono.TLabel",
                width=22,
            )
            lbl.grid(row=i // 3, column=i % 3, sticky="w", padx=4, pady=2)
            self._dashMotorLabels.append(lbl)

        self._buildQueueIntegrationCard(parent)

        # Bottom Card: Quick Guide & Safety Info
        guideCard = ttk.LabelFrame(parent, text="Schnellstart-Ablauf & Sicherheits-Logik")
        guideCard.pack(fill="x", padx=8, pady=4)

        stepsText = (
            "1. COM-Port oben auswählen und 'Verbinden' klicken (Geschwindigkeiten & Positionen werden automatisch an den ESP32 übertragen).\n"
            "2. 'START (Nullen -> Normal -> Aktiv)' oben rechts klicken oder den grünen Hardware-Taster drücken -> Plattform fährt nach oben zu den Induktivsensoren und danach in die Normalposition.\n"
            "3. 'F1 24 TELEMETRIE STARTEN' klicken und im Spiel auf die Strecke fahren (In F1 24 unter Telemetrie-Einstellungen: UDP-Telemetrie = Ein, Port = 4123, Format = 2023/2024).\n"
            "4. Zum Aussteigen 'STOP / EINSTIEG (Unten)' klicken oder den roten Hardware-Stop-Taster drücken -> Plattform fährt ganz nach unten (-0.78 rad).\n"
            "SICHERHEIT: Der physische Not-Aus (E-Stop auf GPIO 21) wird per Hardware-Interrupt überwacht und schaltet alle Motoren ohne Verzögerung sofort ab."
        )
        ttk.Label(guideCard, text=stepsText, justify="left").pack(anchor="w", padx=4, pady=4)

    def _buildQueueIntegrationCard(self, parent: ttk.Frame) -> None:
        """Builds the HEXADRIVE web control center, 2nd-monitor Stand-TV, and In-Game HUD panel."""
        card = ttk.LabelFrame(
            parent,
            text="HEXADRIVE Messe-Warteschlange, Stand-TV & In-Game Overlay",
        )
        card.pack(fill="x", padx=8, pady=4)

        initText = (
            f"Wartend: 0 | Aktiv: — | Strecke: Red Bull Ring – Spielberg | Web: http://127.0.0.1:{self._webServer.port}"
            if self._webServer is not None
            else "Web-Server deaktiviert (--no-web)"
        )
        self._queueSummaryVar = tk.StringVar(value=initText)
        ttk.Label(
            card,
            textvariable=self._queueSummaryVar,
            style="MonoBold.TLabel",
        ).pack(anchor="w", padx=4, pady=(2, 6))

        btnRow = ttk.Frame(card)
        btnRow.pack(fill="x", padx=4, pady=(0, 4))

        webState = "normal" if self._webServer is not None else "disabled"

        tk.Button(
            btnRow,
            text="Web Control Center öffnen (Admin)",
            bg="#0284c7",
            fg="#ffffff",
            activebackground="#0369a1",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            padx=10,
            pady=4,
            state=webState,
            command=self._openWebControlCenter,
        ).pack(side="left", padx=(0, 6))

        tk.Button(
            btnRow,
            text="Stand-TV (2. Monitor) öffnen",
            bg="#1e293b",
            fg="#ffffff",
            activebackground="#0f172a",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            padx=10,
            pady=4,
            state=webState,
            command=self._openTvDisplay,
        ).pack(side="left", padx=6)

        self._overlayToggleBtn = tk.Button(
            btnRow,
            text="In-Game Mini-Overlay Ein/Aus",
            bg="#16a34a",
            fg="#ffffff",
            activebackground="#15803d",
            activeforeground="#ffffff",
            font=("Segoe UI", 9, "bold"),
            padx=10,
            pady=4,
            state=webState,
            command=self._toggleMiniOverlay,
        )
        self._overlayToggleBtn.pack(side="left", padx=6)

    def _openWebControlCenter(self) -> None:
        """Opens the pre-authenticated HEXADRIVE Web Control Center in the default browser."""
        if self._webServer is not None:
            webbrowser.open(self._webServer.getLocalControlCenterUrl())

    def _openTvDisplay(self) -> None:
        """Opens the 2nd-monitor fullscreen Stand-TV & Leaderboard view in the browser."""
        if self._webServer is not None:
            webbrowser.open(self._webServer.getLocalTvUrl())

    def _toggleMiniOverlay(self) -> None:
        """Shows or hides the borderless Always-on-Top In-Game Mini-Overlay HUD."""
        if self._root is None or self._webServer is None:
            return
        if self._miniOverlay is None:
            self._miniOverlay = InGameMiniOverlay(self._root, self._webServer)
        visible = self._miniOverlay.toggle()
        if self._overlayToggleBtn is not None:
            self._overlayToggleBtn.configure(
                text="In-Game Mini-Overlay: AN" if visible else "In-Game Mini-Overlay Ein/Aus",
                bg="#d97706" if visible else "#16a34a",
                activebackground="#b45309" if visible else "#15803d",
            )

    # =========================================================================
    # TAB 2: SPIEL-TUNING & PROFILE
    # =========================================================================

    def _buildTabTuning(self, parent: ttk.Frame) -> None:
        """Builds Tab 2: Preset management, Master/Axis intensities, Direction inversion, and G-Force gains."""
        # Top Preset & Profile Toolbar
        presetBar = ttk.LabelFrame(parent, text="Profile, Presets & Konfiguration (Speichert automatisch in simulator_config.json)")
        presetBar.pack(fill="x", padx=8, pady=(8, 4))

        ttk.Label(presetBar, text="Preset:").pack(side="left", padx=(2, 4))
        self._tuningPresetCombo = ttk.Combobox(
            presetBar,
            textvariable=self._presetVar,
            values=self._profileMgr.getPresetNames(),
            state="readonly",
            width=20,
        )
        self._tuningPresetCombo.pack(side="left", padx=4)
        self._tuningPresetCombo.bind("<<ComboboxSelected>>", self._onPresetSelected)

        ttk.Button(
            presetBar,
            text="Speichern",
            command=self._onSaveCurrentPreset,
        ).pack(side="left", padx=3)

        ttk.Button(
            presetBar,
            text="Als neues Preset...",
            command=self._onSaveAsNewPreset,
        ).pack(side="left", padx=3)

        ttk.Button(
            presetBar,
            text="Preset löschen",
            command=self._onDeleteCustomPreset,
        ).pack(side="left", padx=3)

        ttk.Button(
            presetBar,
            text="Auf Standard zurücksetzen",
            command=self._onResetPresetToFactory,
        ).pack(side="left", padx=8)

        ttk.Button(
            presetBar,
            text="Importieren (.json)",
            command=self._onImportConfigJson,
        ).pack(side="right", padx=3)

        ttk.Button(
            presetBar,
            text="Exportieren (.json)",
            command=self._onExportConfigJson,
        ).pack(side="right", padx=3)

        # Main Two-Column Tuning Area
        columnsFrame = ttk.Frame(parent)
        columnsFrame.pack(fill="both", expand=True, padx=8, pady=4)
        columnsFrame.columnconfigure(0, weight=1)
        columnsFrame.columnconfigure(1, weight=1)

        # Left Column: Master & 6DoF Axis Intensities + Inversion
        axisCard = ttk.LabelFrame(
            columnsFrame,
            text="Master-Stärke, Achsen-Intensitäten & Richtungs-Invertierung",
        )
        axisCard.grid(row=0, column=0, sticky="nsew", padx=(0, 5))

        self._addTuningSliderRow(
            axisCard,
            key="masterIntensity",
            label="Master-Intensität (Gesamt)",
            minVal=0.0,
            maxVal=2.0,
            step=0.05,
            tooltip="Skaliert alle Bewegungen der Plattform gleichzeitig (1.0 = 100% Standard).",
        )
        self._addTuningSliderRow(
            axisCard,
            key="smoothingAlpha",
            label="Reaktions-Direktheit (Alpha)",
            minVal=0.05,
            maxVal=1.0,
            step=0.05,
            tooltip="Filterung der Bewegungen: Kleiner Wert (0.2) = sehr weich/gedämpft, Großer Wert (0.6 - 1.0) = extrem direkt & knackig.",
        )

        ttk.Separator(axisCard, orient="horizontal").pack(fill="x", pady=6)

        axisSpecs = [
            ("pitchIntensity", "pitchDirection", "Pitch (Nicken: Bremsen / Gas)", "Neigung nach vorne beim Bremsen und nach hinten beim Beschleunigen."),
            ("rollIntensity",  "rollDirection",  "Roll (Wanken: Kurvenneigung)", "Seitliche Neigung in Links- und Rechtskurven."),
            ("surgeIntensity", "surgeDirection", "Surge (Längsschub Vor/Zurück)", "Linearer Schub nach vorne/hinten beim Bremsen und Gasgeben."),
            ("swayIntensity",  "swayDirection",  "Sway (Querschub Links/Rechts)", "Linearer Versatz nach links/rechts in Kurven."),
            ("heaveIntensity", "heaveDirection", "Heave (Vertikal: Bodenwellen)", "Auf- und Abbewegung über Curbs, Bodenwellen und Kuppen."),
            ("yawIntensity",   "yawDirection",   "Yaw (Gieren: Drehung)", "Drehung um die Hochachse bei Richtungswechseln/Drifts."),
        ]

        for intensityKey, dirKey, title, tip in axisSpecs:
            self._addTuningSliderRow(
                axisCard,
                key=intensityKey,
                label=title,
                minVal=0.0,
                maxVal=2.5,
                step=0.05,
                tooltip=tip,
                directionKey=dirKey,
            )

        # Right Column: G-Force Motion-Cueing (Tilt-Coordination) Gains
        cueCard = ttk.LabelFrame(
            columnsFrame,
            text="Physik & G-Kraft Motion-Cueing (Neigung & Schub pro G)",
        )
        cueCard.grid(row=0, column=1, sticky="nsew", padx=(5, 0))

        cueSpecs = [
            ("brakePitchDegPerG",    "Brems-Nickwinkel (° pro G)",      0.0, 25.0, 0.5, "Wie stark die Plattform beim Bremsen nach vorne kippt (Grad pro 1G Verzögerung)."),
            ("accelPitchDegPerG",    "Gas-Nickwinkel (° pro G)",        0.0, 25.0, 0.5, "Wie stark die Plattform beim Beschleunigen nach hinten kippt (Grad pro 1G Beschleunigung)."),
            ("longitudinalSurgeCmG", "Längsschub Surge (cm pro G)",     0.0, 12.0, 0.5, "Zusätzlicher Vor-/Rückwärtsschub in cm pro 1G Längsbeschleunigung."),
            ("brakeDiveHeaveCmPerG", "Brems-Eintauchen Heave (cm/G)",   0.0, 8.0,  0.2, "Absenken der Plattform beim starken Anbremsen (Brake Dive)."),
            ("cornerRollDegPerG",    "Kurven-Rollwinkel (° pro G)",     0.0, 25.0, 0.5, "Seitliche Neigung (Tilt-Coordination) pro 1G Querbeschleunigung in Kurven."),
            ("lateralSwayCmPerG",    "Kurven-Querschub Sway (cm/G)",    0.0, 12.0, 0.5, "Seitlicher Versatz in cm pro 1G Querbeschleunigung."),
            ("verticalHeaveCmPerG",  "Bodenwellen-Hub Heave (cm/G)",    0.0, 15.0, 0.5, "Vertikaler Hub bei Curbs, Bodenwellen und Kompressionen."),
            ("yawDegPerRadSec",      "Gier-Drehung Yaw (° pro rad/s)",  0.0, 20.0, 0.5, "Drehung um die Hochachse im Verhältnis zur Gierrate des Fahrzeugs."),
        ]

        for key, label, minV, maxV, stepV, tip in cueSpecs:
            self._addTuningSliderRow(
                cueCard,
                key=key,
                label=label,
                minVal=minV,
                maxVal=maxV,
                step=stepV,
                tooltip=tip,
            )

    def _addTuningSliderRow(
        self,
        parent: ttk.Widget,
        key: str,
        label: str,
        minVal: float,
        maxVal: float,
        step: float,
        tooltip: str,
        directionKey: Optional[str] = None,
    ) -> None:
        """Creates a labeled slider + spinbox + optional inversion checkbox bound to MotionTuningConfig."""
        row = ttk.Frame(parent)
        row.pack(fill="x", pady=3)

        lbl = ttk.Label(row, text=label, width=28)
        lbl.pack(side="left")
        createInfoBadge(row, tooltip).pack(side="left", padx=(0, 6))

        currentVal = float(getattr(self._profileMgr.tuning, key))
        var = tk.DoubleVar(value=round(currentVal, 2))
        self._tuningVars[key] = var

        def onSliderMove(rawVal: str, targetKey: str = key, targetVar: tk.DoubleVar = var) -> None:
            rounded = round(float(rawVal), 2)
            targetVar.set(rounded)
            setattr(self._profileMgr.tuning, targetKey, rounded)
            self._profileMgr.saveCurrentToActivePreset()

        def onSpinChange(targetKey: str = key, targetVar: tk.DoubleVar = var) -> None:
            try:
                val = max(minVal, min(maxVal, float(targetVar.get())))
                targetVar.set(round(val, 2))
                setattr(self._profileMgr.tuning, targetKey, val)
                self._profileMgr.saveCurrentToActivePreset()
            except tk.TclError:
                pass

        scale = ttk.Scale(
            row,
            from_=minVal,
            to=maxVal,
            orient="horizontal",
            variable=var,
            command=onSliderMove,
        )
        scale.pack(side="left", fill="x", expand=True, padx=4)

        spin = ttk.Spinbox(
            row,
            from_=minVal,
            to=maxVal,
            increment=step,
            textvariable=var,
            width=6,
            command=onSpinChange,
        )
        spin.pack(side="left", padx=3)
        spin.bind("<Return>", lambda _e: onSpinChange())
        spin.bind("<FocusOut>", lambda _e: onSpinChange())

        if directionKey is not None:
            dirVal = float(getattr(self._profileMgr.tuning, directionKey))
            invVar = tk.BooleanVar(value=(dirVal < 0.0))
            self._invertVars[directionKey] = invVar

            def onInvertToggle(dKey: str = directionKey, iVar: tk.BooleanVar = invVar) -> None:
                setattr(self._profileMgr.tuning, dKey, -1.0 if iVar.get() else 1.0)
                self._profileMgr.saveCurrentToActivePreset()

            invChk = ttk.Checkbutton(
                row,
                text="Invert.",
                variable=invVar,
                command=onInvertToggle,
            )
            invChk.pack(side="left", padx=3)
            HoverToolTip(invChk, "Kehrt die Bewegungsrichtung dieser Achse um (+1 / -1).")

    # =========================================================================
    # TAB 3: MANUELLER TEST & MANÖVER
    # =========================================================================

    def _buildTabManual(self, parent: ttk.Frame) -> None:
        """Builds Tab 3: 6DoF pose sliders, driving maneuver buttons, direct angle entry, and sine generator."""
        topNote = ttk.Label(
            parent,
            text="Hinweis: Manuelle Tests senden live an den ESP32, sobald F1-Telemetrie gestoppt ist und der ESP32 im Status AKTIV (RUNNING) ist.",
            style="Header.TLabel",
        )
        topNote.pack(anchor="w", padx=10, pady=(6, 2))

        mainGrid = ttk.Frame(parent)
        mainGrid.pack(fill="both", expand=True, padx=8, pady=4)
        mainGrid.columnconfigure(0, weight=3)
        mainGrid.columnconfigure(1, weight=2)

        # Left Column: 6DoF Pose Sliders + Direct Angle Control
        leftCol = ttk.Frame(mainGrid)
        leftCol.grid(row=0, column=0, sticky="nsew", padx=(0, 5))

        poseCard = ttk.LabelFrame(leftCol, text="A) 6DoF Pose-Steuerung (Kinematik-Test in cm & Grad)")
        poseCard.pack(fill="x", pady=(0, 6))

        poseAxes = [
            ("surgeCm",  "Surge (Vor / Zurück)", -MAX_SURGE_CM,  MAX_SURGE_CM,  "cm",  "Längsbewegung der Plattform (+ = Vorne, - = Hinten)."),
            ("swayCm",   "Sway (Links / Rechts)", -MAX_SWAY_CM,  MAX_SWAY_CM,   "cm",  "Querbewegung der Plattform (+ = Rechts, - = Links)."),
            ("heaveCm",  "Heave (Hoch / Runter)", -MAX_HEAVE_CM, MAX_HEAVE_CM,  "cm",  "Vertikalhub der Plattform (+ = Hoch, - = Runter)."),
            ("rollDeg",  "Roll (Seitenneigung)",  -MAX_ROLL_DEG, MAX_ROLL_DEG,  "deg", "Seitenneigung (+ = Linksneigung/Linkskurve, - = Rechtsneigung/Rechtskurve)."),
            ("pitchDeg", "Pitch (Nickwinkel)",   -MAX_PITCH_DEG, MAX_PITCH_DEG, "deg", "Nickwinkel (+ = Nase runter / Bremsen, - = Nase hoch / Gasgeben)."),
            ("yawDeg",   "Yaw (Gierwinkel)",     -MAX_YAW_DEG,   MAX_YAW_DEG,   "deg", "Drehung um die Hochachse."),
        ]

        for attr, labelText, minV, maxV, unit, tip in poseAxes:
            row = ttk.Frame(poseCard)
            row.pack(fill="x", pady=3)
            ttk.Label(row, text=f"{labelText} [{unit}]:", width=25).pack(side="left")
            createInfoBadge(row, tip).pack(side="left", padx=(0, 6))

            var = tk.DoubleVar(value=0.0)
            self._poseVars[attr] = var

            scale = ttk.Scale(
                row,
                from_=minV,
                to=maxV,
                orient="horizontal",
                variable=var,
                command=lambda _v: self._applyManualPoseFromSliders(),
            )
            scale.pack(side="left", fill="x", expand=True, padx=4)

            entry = ttk.Spinbox(
                row,
                from_=minV,
                to=maxV,
                increment=0.5,
                textvariable=var,
                width=7,
                command=self._applyManualPoseFromSliders,
            )
            entry.pack(side="left", padx=3)
            entry.bind("<Return>", lambda _e: self._applyManualPoseFromSliders())

        centerBtn = ttk.Button(
            poseCard,
            text="Alle 6DoF-Achsen auf 0 zentrieren",
            command=self._resetManualPoseToZero,
        )
        centerBtn.pack(fill="x", pady=(6, 2))

        # Direct Motor Angle Input Card (rad & deg)
        directCard = ttk.LabelFrame(
            leftCol,
            text="B) Direkte Motorwinkel-Vorgabe (Alle 6 Motoren gleichzeitig in rad oder Grad)",
        )
        directCard.pack(fill="x", pady=6)

        dRow = ttk.Frame(directCard)
        dRow.pack(fill="x", pady=4)

        ttk.Label(dRow, text="Winkel (rad):").pack(side="left", padx=(2, 4))
        self._directRadVar = tk.DoubleVar(value=NEUTRAL_ANGLE_RAD)
        radSpin = ttk.Spinbox(
            dRow,
            from_=MIN_SERVO_ANGLE_RAD,
            to=MAX_SERVO_ANGLE_RAD,
            increment=0.05,
            textvariable=self._directRadVar,
            width=8,
        )
        radSpin.pack(side="left", padx=2)
        ttk.Button(
            dRow,
            text="Sende rad an M1..M6",
            command=self._sendDirectUniformRad,
        ).pack(side="left", padx=6)

        ttk.Label(dRow, text="oder Winkel (Grad):").pack(side="left", padx=(12, 4))
        self._directDegVar = tk.DoubleVar(value=round(math.degrees(NEUTRAL_ANGLE_RAD), 1))
        degSpin = ttk.Spinbox(
            dRow,
            from_=round(math.degrees(MIN_SERVO_ANGLE_RAD), 1),
            to=round(math.degrees(MAX_SERVO_ANGLE_RAD), 1),
            increment=2.0,
            textvariable=self._directDegVar,
            width=8,
        )
        degSpin.pack(side="left", padx=2)
        ttk.Button(
            dRow,
            text="Sende Grad an M1..M6",
            command=self._sendDirectUniformDeg,
        ).pack(side="left", padx=6)

        # Right Column: Driving Maneuver Presets + Sine / Vibration Generator
        rightCol = ttk.Frame(mainGrid)
        rightCol.grid(row=0, column=1, sticky="nsew", padx=(5, 0))

        maneuverCard = ttk.LabelFrame(
            rightCol,
            text="C) Fahr-Manöver Schnelltest (Prüft Richtungen & Auslenkung)",
        )
        maneuverCard.pack(fill="x", pady=(0, 6))

        mGrid = ttk.Frame(maneuverCard)
        mGrid.pack(fill="x", pady=4)
        mGrid.columnconfigure(0, weight=1)
        mGrid.columnconfigure(1, weight=1)

        maneuvers = [
            ("Vollbremsung (Nase runter)",   lambda: self._setManualPose(surgeCm=6.0, pitchDeg=15.0, heaveCm=-2.0)),
            ("Vollgas / Launch (Nase hoch)", lambda: self._setManualPose(surgeCm=-6.0, pitchDeg=-13.0, heaveCm=1.5)),
            ("Linkskurve (Neigung links)",   lambda: self._setManualPose(swayCm=-5.5, rollDeg=14.0)),
            ("Rechtskurve (Neigung rechts)", lambda: self._setManualPose(swayCm=5.5, rollDeg=-14.0)),
            ("Bodenwelle / Kuppe (+6 cm)",   lambda: self._setManualPose(heaveCm=6.0)),
            ("Senke / Kompression (-6 cm)",  lambda: self._setManualPose(heaveCm=-6.0)),
            ("Neutralposition (0.10 rad)",   lambda: self._sendUniformAngleRad(self._profileMgr.hardware.normalPositionRad)),
            ("Unterer Einstieg (-0.78 rad)", lambda: self._sendUniformAngleRad(self._profileMgr.hardware.basePositionRad)),
        ]

        for idx, (mLabel, mCmd) in enumerate(maneuvers):
            btn = ttk.Button(mGrid, text=mLabel, command=mCmd)
            btn.grid(row=idx // 2, column=idx % 2, sticky="ew", padx=3, pady=3)

        # Sine / Vibration Test Card
        sineCard = ttk.LabelFrame(
            rightCol,
            text="D) Sinus- / Vibrations-Test (Kontinuierlicher Bewegungstest)",
        )
        sineCard.pack(fill="x", pady=6)

        sRow1 = ttk.Frame(sineCard)
        sRow1.pack(fill="x", pady=3)
        ttk.Label(sRow1, text="Test-Achse:", width=16).pack(side="left")
        self._sineAxisVar = tk.StringVar(value="heaveCm")
        sineAxisCombo = ttk.Combobox(
            sRow1,
            textvariable=self._sineAxisVar,
            values=["heaveCm", "pitchDeg", "rollDeg", "surgeCm", "swayCm", "yawDeg"],
            state="readonly",
            width=16,
        )
        sineAxisCombo.pack(side="left", padx=4)
        createInfoBadge(sRow1, "Wählt die Achse für die kontinuierliche Sinus-Schwingung.").pack(side="left", padx=4)

        sRow2 = ttk.Frame(sineCard)
        sRow2.pack(fill="x", pady=3)
        ttk.Label(sRow2, text="Frequenz (Hz):", width=16).pack(side="left")
        self._sineFreqVar = tk.DoubleVar(value=0.8)
        ttk.Spinbox(
            sRow2,
            from_=0.1,
            to=4.0,
            increment=0.1,
            textvariable=self._sineFreqVar,
            width=8,
        ).pack(side="left", padx=4)
        ttk.Label(sRow2, text="(0.2 Hz = sanft, 2.0+ Hz = Vibration)").pack(side="left", padx=4)

        sRow3 = ttk.Frame(sineCard)
        sRow3.pack(fill="x", pady=3)
        ttk.Label(sRow3, text="Amplitude:", width=16).pack(side="left")
        self._sineAmpVar = tk.DoubleVar(value=4.0)
        ttk.Spinbox(
            sRow3,
            from_=0.5,
            to=15.0,
            increment=0.5,
            textvariable=self._sineAmpVar,
            width=8,
        ).pack(side="left", padx=4)
        ttk.Label(sRow3, text="(in cm bzw. Grad)").pack(side="left", padx=4)

        self._sineToggleBtn = tk.Button(
            sineCard,
            text="Sinus-Test STARTEN",
            bg="#0284c7",
            fg="#ffffff",
            font=("Segoe UI", 9, "bold"),
            pady=4,
            command=self._toggleSineGenerator,
        )
        self._sineToggleBtn.pack(fill="x", pady=(8, 2))

    # =========================================================================
    # TAB 4: DEBUG, KONSOLE & ESP32-HARDWARE
    # =========================================================================

    def _buildTabDebug(self, parent: ttk.Frame) -> None:
        """Builds Tab 4: Live angle & sensor monitor, live ESP32 speed/pos config, single-motor test, and console/CSV."""
        topSplit = ttk.Frame(parent)
        topSplit.pack(fill="x", padx=8, pady=(6, 4))
        topSplit.columnconfigure(0, weight=3)
        topSplit.columnconfigure(1, weight=2)

        # Section A: Live Motor Angles (Soll vs Ist) & Inductive Sensors
        monitorCard = ttk.LabelFrame(
            topSplit,
            text="A) Live-Motorwinkel (Soll vs. ESP32-Ist) & Induktive Home-Sensoren",
        )
        monitorCard.grid(row=0, column=0, sticky="nsew", padx=(0, 5))

        self._cmdAngleBars.clear()
        self._cmdAngleLabels.clear()
        self._actAngleLabels.clear()
        self._sensorBadges.clear()

        for i in range(6):
            mRow = ttk.Frame(monitorCard)
            mRow.pack(fill="x", pady=2)

            ttk.Label(mRow, text=f"Motor {i + 1}:", width=9, style="Header.TLabel").pack(side="left")

            bar = ttk.Progressbar(
                mRow,
                orient="horizontal",
                mode="determinate",
                maximum=MAX_SERVO_ANGLE_RAD - MIN_SERVO_ANGLE_RAD,
                length=140,
            )
            bar.pack(side="left", padx=4)
            self._cmdAngleBars.append(bar)

            cmdLbl = ttk.Label(mRow, text="Soll: +0.100 rad (+5.7°)", style="Mono.TLabel", width=25)
            cmdLbl.pack(side="left", padx=3)
            self._cmdAngleLabels.append(cmdLbl)

            actLbl = ttk.Label(mRow, text="Ist: +0.100 rad", style="Mono.TLabel", width=16)
            actLbl.pack(side="left", padx=3)
            self._actAngleLabels.append(actLbl)

            sensBadge = tk.Label(
                mRow,
                text=f"Sens {i + 1}: OFFEN",
                bg="#e2e8f0",
                fg="#334155",
                font=("Consolas", 8, "bold"),
                padx=6,
                pady=1,
            )
            sensBadge.pack(side="right", padx=3)
            self._sensorBadges.append(sensBadge)

        # Section B: Live ESP32 Speed & Position Configuration (without reflashing!)
        hwCard = ttk.LabelFrame(
            topSplit,
            text="B) ESP32 Geschwindigkeiten & Positionen (Live ohne Flashen!)",
        )
        hwCard.grid(row=0, column=1, sticky="nsew", padx=(5, 0))

        hwFields = [
            ("_runUsVar",   "Running-Pulsintervall (µs):", self._profileMgr.hardware.runningIntervalUs, 1000, 20000, 100,
             "Schritt-Intervall im aktiven Spielbetrieb (Kleiner = Schneller! Standard: 3200 µs)."),
            ("_transUsVar", "Transit-Pulsintervall (µs):", self._profileMgr.hardware.transitIntervalUs, 1200, 20000, 100,
             "Geschwindigkeit beim Anfahren der Normal- und Einstiegsposition (Kleiner = Schneller! Standard: 3800 µs)."),
            ("_homeUsVar",  "Homing-Pulsintervall (µs):",  self._profileMgr.hardware.homeIntervalUs,    2000, 20000, 100,
             "Geschwindigkeit beim oberen Nullen an den Induktivsensoren (Standard: 4500 µs)."),
        ]

        for attrName, labelTxt, initVal, minV, maxV, stepV, tip in hwFields:
            fRow = ttk.Frame(hwCard)
            fRow.pack(fill="x", pady=2)
            ttk.Label(fRow, text=labelTxt, width=26).pack(side="left")
            createInfoBadge(fRow, tip).pack(side="left", padx=(0, 4))
            var = tk.IntVar(value=int(initVal))
            setattr(self, attrName, var)
            ttk.Spinbox(fRow, from_=minV, to=maxV, increment=stepV, textvariable=var, width=9).pack(side="right", padx=2)

        posFields = [
            ("_normRadVar", "Normal-Position (rad):",      self._profileMgr.hardware.normalPositionRad, -0.50, 0.80, 0.05,
             "Horizontale Fahr-Mittelstellung nach dem Nullen (Standard: 0.10 rad)."),
            ("_baseRadVar", "Einstieg Unten / Base (rad):", self._profileMgr.hardware.basePositionRad,  -0.88, 0.20, 0.05,
             "Untere Park- und Einstiegsposition nach Druck auf STOP (Standard: -0.78 rad)."),
        ]

        for attrName, labelTxt, initVal, minV, maxV, stepV, tip in posFields:
            fRow = ttk.Frame(hwCard)
            fRow.pack(fill="x", pady=2)
            ttk.Label(fRow, text=labelTxt, width=26).pack(side="left")
            createInfoBadge(fRow, tip).pack(side="left", padx=(0, 4))
            var = tk.DoubleVar(value=round(float(initVal), 3))
            setattr(self, attrName, var)
            ttk.Spinbox(fRow, from_=minV, to=maxV, increment=stepV, textvariable=var, width=9).pack(side="right", padx=2)

        hwBtnRow = ttk.Frame(hwCard)
        hwBtnRow.pack(fill="x", pady=(6, 2))
        ttk.Button(
            hwBtnRow,
            text="Live an ESP32 senden & speichern",
            command=self._onSendHardwareConfigLive,
        ).pack(side="left", fill="x", expand=True, padx=(0, 3))
        ttk.Button(
            hwBtnRow,
            text="Standardwerte",
            command=self._onResetHardwareConfigDefaults,
        ).pack(side="right", padx=(3, 0))

        # Bottom Split: Section C (Single-Motor Test) & Section D (Serial Terminal + CSV Logger)
        botSplit = ttk.Frame(parent)
        botSplit.pack(fill="both", expand=True, padx=8, pady=4)
        botSplit.columnconfigure(0, weight=2)
        botSplit.columnconfigure(1, weight=3)
        botSplit.rowconfigure(0, weight=1)

        # Section C: Single-Motor Test (Motors 1..6 individually)
        singleCard = ttk.LabelFrame(
            botSplit,
            text="C) Einzel-Motor-Test (Motor 1 bis Motor 6 einzeln bewegen)",
        )
        singleCard.grid(row=0, column=0, sticky="nsew", padx=(0, 5))

        self._singleMotorVars.clear()
        self._singleMotorDegLabels.clear()

        for i in range(6):
            sRow = ttk.Frame(singleCard)
            sRow.pack(fill="x", pady=3)

            ttk.Label(sRow, text=f"M{i + 1}:", width=4, style="Header.TLabel").pack(side="left")
            mVar = tk.DoubleVar(value=NEUTRAL_ANGLE_RAD)
            self._singleMotorVars.append(mVar)

            mScale = ttk.Scale(
                sRow,
                from_=MIN_SERVO_ANGLE_RAD,
                to=MAX_SERVO_ANGLE_RAD,
                orient="horizontal",
                variable=mVar,
                command=lambda _v, idx=i: self._onSingleMotorChanged(idx),
            )
            mScale.pack(side="left", fill="x", expand=True, padx=3)

            degLbl = ttk.Label(sRow, text="+0.10 rad (+5.7°)", style="Mono.TLabel", width=18)
            degLbl.pack(side="left", padx=2)
            self._singleMotorDegLabels.append(degLbl)

            ttk.Button(
                sRow,
                text="0.1",
                width=4,
                command=lambda idx=i: self._setSingleMotorNeutral(idx),
            ).pack(side="right", padx=2)

        ttk.Button(
            singleCard,
            text="Alle 6 Motoren auf Neutral (0.10 rad) setzen",
            command=self._resetAllSingleMotorsNeutral,
        ).pack(fill="x", pady=(8, 2))

        # Section D: Serial Terminal & CSV Telemetry Logger
        termCard = ttk.LabelFrame(
            botSplit,
            text="D) Serielles Live-Terminal & CSV-Telemetrie-Aufnahme",
        )
        termCard.grid(row=0, column=1, sticky="nsew", padx=(5, 0))

        csvToolbar = ttk.Frame(termCard)
        csvToolbar.pack(fill="x", pady=(0, 4))

        self._csvBtn = ttk.Button(
            csvToolbar,
            text="CSV-Aufnahme starten...",
            command=self._toggleCsvRecording,
        )
        self._csvBtn.pack(side="left", padx=(0, 6))

        self._csvStatusLbl = ttk.Label(csvToolbar, text="CSV: Inaktiv", style="Mono.TLabel")
        self._csvStatusLbl.pack(side="left", padx=4)

        self._logAnglesVar = tk.BooleanVar(value=False)
        ttk.Checkbutton(
            csvToolbar,
            text="A...X Pakete loggen",
            variable=self._logAnglesVar,
            command=lambda: setattr(self._serial, "logPacketTx", self._logAnglesVar.get()),
        ).pack(side="right", padx=4)

        ttk.Button(
            csvToolbar,
            text="Log leeren",
            width=10,
            command=self._clearSerialTerminal,
        ).pack(side="right", padx=4)

        termFrame = ttk.Frame(termCard)
        termFrame.pack(fill="both", expand=True)

        self._terminalText = tk.Text(
            termFrame,
            height=10,
            bg="#0f172a",
            fg="#e2e8f0",
            insertbackground="#f8fafc",
            font=("Consolas", 9),
            state="disabled",
            wrap="none",
        )
        scrollY = ttk.Scrollbar(termFrame, orient="vertical", command=self._terminalText.yview)
        self._terminalText.configure(yscrollcommand=scrollY.set)
        self._terminalText.pack(side="left", fill="both", expand=True)
        scrollY.pack(side="right", fill="y")

        cmdRow = ttk.Frame(termCard)
        cmdRow.pack(fill="x", pady=(4, 0))
        ttk.Label(cmdRow, text="Befehl an ESP32:").pack(side="left", padx=(0, 4))
        self._rawCmdVar = tk.StringVar()
        rawEntry = ttk.Entry(cmdRow, textvariable=self._rawCmdVar)
        rawEntry.pack(side="left", fill="x", expand=True, padx=4)
        rawEntry.bind("<Return>", lambda _e: self._sendManualRawCommand())
        ttk.Button(cmdRow, text="Senden", width=10, command=self._sendManualRawCommand).pack(side="right")

    # =========================================================================
    # EVENT HANDLERS & CONTROL ACTIONS
    # =========================================================================

    def _refreshComPorts(self) -> None:
        """Scans system COM ports and populates the port combobox."""
        ports = self._serial.listAvailablePorts()
        portNames = [p[0] for p in ports]
        if self._profileMgr.hardware.serialPort not in portNames:
            portNames.insert(0, self._profileMgr.hardware.serialPort)
        self._portCombo["values"] = portNames

    def _attemptInitialConnection(self) -> None:
        """Tries to connect to the saved COM port on startup and syncs hardware config."""
        if self._serial.connect(
            port=self._profileMgr.hardware.serialPort,
            baudRate=self._profileMgr.hardware.baudRate,
        ):
            self._serial.applyHardwareConfig(self._profileMgr.hardware)

    def _toggleSerialConnection(self) -> None:
        """Connects or disconnects the ESP32 serial port."""
        if self._serial.isConnected:
            self._serial.disconnect()
            return

        selectedPort = self._portVar.get().strip()
        selectedBaud = int(self._baudVar.get())

        self._profileMgr.hardware.serialPort = selectedPort
        self._profileMgr.hardware.baudRate   = selectedBaud
        self._profileMgr.saveConfig()

        if self._serial.connect(port=selectedPort, baudRate=selectedBaud):
            self._serial.applyHardwareConfig(self._profileMgr.hardware)

    def _onHardwareSettingChanged(self) -> None:
        """Saves updated auto-reconnect setting."""
        self._profileMgr.hardware.autoReconnect = bool(self._autoReconnectVar.get())
        self._profileMgr.saveConfig()

    def _onRemoteStartClicked(self) -> None:
        """Sends CSTARTX to the ESP32 to trigger Homing -> Normal -> Running."""
        self._serial.sendRemoteStart()

    def _onRemoteStopClicked(self) -> None:
        """Stops active F1/Sine streams and sends CSTOPX to drive to the Base entry position."""
        if self._f1Module.isRunning:
            self._toggleF1Telemetry()
        if self._sineActive:
            self._toggleSineGenerator()
        self._serial.sendRemoteStop()

    def _toggleF1Telemetry(self) -> None:
        """Starts or stops the background F1 24 UDP telemetry listener."""
        if self._f1Module.isRunning:
            self._f1Module.stopBackground()
            self._f1ToggleBtn.configure(text="F1 24 TELEMETRIE STARTEN", bg="#0284c7", activebackground="#0369a1")
            return

        if self._sineActive:
            self._toggleSineGenerator()

        try:
            udpPort = int(self._udpPortVar.get())
        except ValueError:
            udpPort = 4123
            self._udpPortVar.set(udpPort)

        self._profileMgr.hardware.f1UdpPort = udpPort
        self._profileMgr.saveConfig()

        self._f1Module.startBackground(udpPort=udpPort)
        self._f1ToggleBtn.configure(text="F1 24 TELEMETRIE STOPPEN", bg="#dc2626", activebackground="#b91c1c")

    def _onPresetSelected(self, _event=None) -> None:
        """Applies the newly selected preset and refreshes all Tab 2 sliders."""
        chosen = self._presetVar.get()
        if self._profileMgr.selectPreset(chosen):
            self._syncTuningWidgetsFromConfig()
            self._serial.appendLog(f"PROFIL: Preset '{chosen}' aktiviert.")

    def _syncTuningWidgetsFromConfig(self) -> None:
        """Updates all Tab 2 slider and checkbox variables from the active MotionTuningConfig."""
        for key, var in self._tuningVars.items():
            val = float(getattr(self._profileMgr.tuning, key))
            var.set(round(val, 2))

        for dirKey, invVar in self._invertVars.items():
            val = float(getattr(self._profileMgr.tuning, dirKey))
            invVar.set(val < 0.0)

        presetList = self._profileMgr.getPresetNames()
        self._dashPresetCombo["values"]   = presetList
        self._tuningPresetCombo["values"] = presetList
        self._presetVar.set(self._profileMgr.activePreset)

    def _onSaveCurrentPreset(self) -> None:
        """Explicitly saves the current tuning parameters to simulator_config.json."""
        self._profileMgr.saveCurrentToActivePreset()
        self._serial.appendLog(f"PROFIL: Preset '{self._profileMgr.activePreset}' gespeichert.")

    def _onSaveAsNewPreset(self) -> None:
        """Prompts for a custom preset name and stores the current tuning settings."""
        newName = simpledialog.askstring(
            "Neues Preset speichern",
            "Name für das neue Tuning-Preset:",
            parent=self._root,
        )
        if newName and self._profileMgr.saveCustomPreset(newName):
            self._syncTuningWidgetsFromConfig()
            self._serial.appendLog(f"PROFIL: Neues Preset '{newName.strip()}' angelegt.")

    def _onDeleteCustomPreset(self) -> None:
        """Deletes the currently active custom preset (built-in presets cannot be deleted)."""
        active = self._profileMgr.activePreset
        if not self._profileMgr.deleteCustomPreset(active):
            messagebox.showinfo(
                "Standard-Preset geschützt",
                f"Das eingebaute Preset '{active}' kann nicht gelöscht werden.\nNutze 'Auf Standard zurücksetzen', um die Werkswerte wiederherzustellen.",
                parent=self._root,
            )
            return
        self._syncTuningWidgetsFromConfig()

    def _onResetPresetToFactory(self) -> None:
        """Restores the active preset to its factory default values."""
        self._profileMgr.resetPresetToFactory()
        self._syncTuningWidgetsFromConfig()
        self._serial.appendLog(f"PROFIL: Preset '{self._profileMgr.activePreset}' auf Werkswerte zurückgesetzt.")

    def _onExportConfigJson(self) -> None:
        """Exports the complete configuration to a user-chosen JSON file."""
        path = filedialog.asksaveasfilename(
            parent=self._root,
            title="Simulator-Konfiguration exportieren",
            defaultextension=".json",
            filetypes=[("JSON-Dateien", "*.json")],
            initialfile="simulator_config_backup.json",
        )
        if path and self._profileMgr.saveConfig(customPath=path):
            self._serial.appendLog(f"PROFIL: Konfiguration exportiert nach {path}")

    def _onImportConfigJson(self) -> None:
        """Imports a JSON configuration file and refreshes all GUI controls."""
        path = filedialog.askopenfilename(
            parent=self._root,
            title="Simulator-Konfiguration importieren",
            filetypes=[("JSON-Dateien", "*.json")],
        )
        if path and self._profileMgr.loadConfig(customPath=path):
            self._profileMgr.saveConfig()
            self._syncTuningWidgetsFromConfig()
            self._syncHardwareWidgetsFromConfig()
            self._serial.applyHardwareConfig(self._profileMgr.hardware)
            self._serial.appendLog(f"PROFIL: Konfiguration importiert aus {path}")

    def _syncHardwareWidgetsFromConfig(self) -> None:
        """Refreshes Tab 4 hardware speed/position spinboxes from HardwareConfig."""
        hw = self._profileMgr.hardware
        self._runUsVar.set(hw.runningIntervalUs)
        self._transUsVar.set(hw.transitIntervalUs)
        self._homeUsVar.set(hw.homeIntervalUs)
        self._normRadVar.set(round(hw.normalPositionRad, 3))
        self._baseRadVar.set(round(hw.basePositionRad, 3))

    def _onSendHardwareConfigLive(self) -> None:
        """Reads Tab 4 speed/position inputs, saves them, and transmits them live to the ESP32."""
        hw = self._profileMgr.hardware
        hw.runningIntervalUs = max(1000, min(30000, int(self._runUsVar.get())))
        hw.transitIntervalUs = max(1200, min(30000, int(self._transUsVar.get())))
        hw.homeIntervalUs    = max(2000, min(30000, int(self._homeUsVar.get())))
        hw.normalPositionRad = max(MIN_SERVO_ANGLE_RAD, min(MAX_SERVO_ANGLE_RAD, float(self._normRadVar.get())))
        hw.basePositionRad   = max(MIN_SERVO_ANGLE_RAD, min(MAX_SERVO_ANGLE_RAD, float(self._baseRadVar.get())))

        self._syncHardwareWidgetsFromConfig()
        self._profileMgr.saveConfig()
        self._serial.applyHardwareConfig(hw)

    def _onResetHardwareConfigDefaults(self) -> None:
        """Restores default ESP32 speeds and positions and sends them live."""
        self._profileMgr.hardware.resetToDefaults()
        self._syncHardwareWidgetsFromConfig()
        self._profileMgr.saveConfig()
        self._serial.applyHardwareConfig(self._profileMgr.hardware)

    def _applyManualPoseFromSliders(self) -> None:
        """Computes inverse kinematics for the Tab 3 6DoF sliders and sends the 6 motor angles."""
        if self._f1Module.isRunning:
            return

        pose = PlatformPose(
            surgeCm=float(self._poseVars["surgeCm"].get()),
            swayCm=float(self._poseVars["swayCm"].get()),
            heaveCm=float(self._poseVars["heaveCm"].get()),
            rollDeg=float(self._poseVars["rollDeg"].get()),
            pitchDeg=float(self._poseVars["pitchDeg"].get()),
            yawDeg=float(self._poseVars["yawDeg"].get()),
        )
        self._currentPose = pose
        angles = self._kinematics.calculateServoAnglesRad(pose)
        self._serial.sendAnglesRad(angles)

    def _setManualPose(
        self,
        surgeCm: float = 0.0,
        swayCm: float = 0.0,
        heaveCm: float = 0.0,
        rollDeg: float = 0.0,
        pitchDeg: float = 0.0,
        yawDeg: float = 0.0,
    ) -> None:
        """Sets the 6DoF sliders to a specific maneuver pose and transmits immediately."""
        if self._sineActive:
            self._toggleSineGenerator()

        self._poseVars["surgeCm"].set(surgeCm)
        self._poseVars["swayCm"].set(swayCm)
        self._poseVars["heaveCm"].set(heaveCm)
        self._poseVars["rollDeg"].set(rollDeg)
        self._poseVars["pitchDeg"].set(pitchDeg)
        self._poseVars["yawDeg"].set(yawDeg)
        self._applyManualPoseFromSliders()

    def _resetManualPoseToZero(self) -> None:
        """Centers all 6DoF sliders to 0 and sends the resulting pose."""
        self._setManualPose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    def _sendUniformAngleRad(self, angleRad: float) -> None:
        """Sends an identical radian angle to all 6 motors directly."""
        if self._f1Module.isRunning:
            return
        if self._sineActive:
            self._toggleSineGenerator()

        clamped = max(MIN_SERVO_ANGLE_RAD, min(MAX_SERVO_ANGLE_RAD, float(angleRad)))
        self._directRadVar.set(round(clamped, 3))
        self._directDegVar.set(round(math.degrees(clamped), 1))
        self._serial.sendAnglesRad([clamped] * 6)

    def _sendDirectUniformRad(self) -> None:
        """Sends the radian value from the Tab 3 direct input to all 6 motors."""
        self._sendUniformAngleRad(float(self._directRadVar.get()))

    def _sendDirectUniformDeg(self) -> None:
        """Converts the degree value from Tab 3 into radians and sends to all 6 motors."""
        degVal = float(self._directDegVar.get())
        self._sendUniformAngleRad(math.radians(degVal))

    def _toggleSineGenerator(self) -> None:
        """Starts or stops the continuous sine wave test generator."""
        if self._sineActive:
            self._sineActive = False
            self._sineToggleBtn.configure(text="Sinus-Test STARTEN", bg="#0284c7")
            self._resetManualPoseToZero()
            return

        if self._f1Module.isRunning:
            messagebox.showwarning(
                "F1 Telemetrie aktiv",
                "Bitte stoppe zuerst die F1 24 Telemetrie, bevor du den manuellen Sinus-Test startest.",
                parent=self._root,
            )
            return

        self._sineActive    = True
        self._sineStartTime = time.time()
        self._sineToggleBtn.configure(text="Sinus-Test STOPPEN", bg="#dc2626")

    def _onSingleMotorChanged(self, motorIdx: int) -> None:
        """Updates a single motor angle from Tab 4 Section C and transmits all 6 single-motor targets."""
        if self._f1Module.isRunning or self._sineActive:
            return

        angles = []
        for i in range(6):
            val = float(self._singleMotorVars[i].get())
            angles.append(val)
            self._singleMotorDegLabels[i].configure(
                text=f"{val:+.2f} rad ({math.degrees(val):+5.1f}°)"
            )

        self._singleMotorAnglesRad = angles
        self._serial.sendAnglesRad(angles)

    def _setSingleMotorNeutral(self, motorIdx: int) -> None:
        """Resets one specific motor slider in Tab 4 Section C to neutral (0.10 rad)."""
        norm = self._profileMgr.hardware.normalPositionRad
        self._singleMotorVars[motorIdx].set(norm)
        self._onSingleMotorChanged(motorIdx)

    def _resetAllSingleMotorsNeutral(self) -> None:
        """Resets all 6 single-motor sliders in Tab 4 Section C to neutral."""
        norm = self._profileMgr.hardware.normalPositionRad
        for i in range(6):
            self._singleMotorVars[i].set(norm)
        self._onSingleMotorChanged(0)

    def _toggleCsvRecording(self) -> None:
        """Starts or stops CSV telemetry and motor angle recording."""
        if self._serial.isCsvRecording:
            self._serial.stopCsvLogging()
            self._csvBtn.configure(text="CSV-Aufnahme starten...")
            return

        defaultName = time.strftime("telemetry_log_%Y%m%d_%H%M%S.csv")
        filePath = filedialog.asksaveasfilename(
            parent=self._root,
            title="CSV-Telemetrie-Logdatei speichern",
            defaultextension=".csv",
            filetypes=[("CSV-Dateien", "*.csv")],
            initialfile=defaultName,
        )
        if filePath and self._serial.startCsvLogging(filePath):
            self._csvBtn.configure(text="CSV-Aufnahme STOPPEN")

    def _clearSerialTerminal(self) -> None:
        """Clears the serial log buffer and text widget."""
        self._serial.clearLogs()
        self._lastKnownLogCount = 0
        self._terminalText.configure(state="normal")
        self._terminalText.delete("1.0", "end")
        self._terminalText.configure(state="disabled")

    def _sendManualRawCommand(self) -> None:
        """Sends a raw ASCII command entered in the Debug terminal input box."""
        raw = self._rawCmdVar.get().strip()
        if not raw:
            return
        if not raw.endswith("X") and not raw.endswith("\n"):
            raw += "X"
        self._serial._writeRawPacket(raw)
        self._rawCmdVar.set("")

    # =========================================================================
    # PERIODIC UI & TELEMETRY UPDATE LOOP (20 Hz)
    # =========================================================================

    def _scheduleUiUpdate(self) -> None:
        """Runs the periodic 50 ms GUI update cycle."""
        if self._root is None:
            return

        self._serial.pollIncoming()
        self._handleAutoReconnect()
        self._updateSineGeneratorStep()
        self._updateHeaderBadges()
        self._updateDashboardAndDebugMonitors()
        self._updateTerminalView()
        self._refreshWebAndQueueUi()

        self._root.after(self.UI_REFRESH_MS, self._scheduleUiUpdate)

    def _refreshWebAndQueueUi(self) -> None:
        """Syncs ESP32 state broadcasts, external preset changes, and the In-Game Mini-Overlay."""
        if self._webServer is None:
            return

        self._webServer.notifyHardwareStateIfChanged()

        if self._profileMgr.activePreset != self._presetVar.get():
            self._syncTuningWidgetsFromConfig()

        now = time.time()
        if (now - self._lastQueueRefresh) < 0.25:
            return
        self._lastQueueRefresh = now

        publicState = self._webServer.db.getPublicState(self._webServer.getHardwareSnapshot())
        waitingCnt  = int(publicState.get("queueCount", 0))
        active      = publicState.get("activeDriver")
        trackName   = publicState.get("settings", {}).get("activeTrack", "Red Bull Ring")

        if active:
            remSec = max(0, int(active.get("remainingSec", 0)))
            activeTxt = f"#{active['ticketNumber']} {active['nickname']} ({remSec // 60:02d}:{remSec % 60:02d})"
        else:
            activeTxt = "—"

        if self._queueSummaryVar is not None:
            self._queueSummaryVar.set(
                f"Wartend: {waitingCnt} | Aktiv: {activeTxt} | Strecke: {trackName} | Web: http://127.0.0.1:{self._webServer.port}"
            )

        if self._miniOverlay is not None and self._miniOverlay.isVisible:
            self._miniOverlay.refreshFromState(publicState)
        elif self._overlayToggleBtn is not None and self._miniOverlay is not None:
            self._overlayToggleBtn.configure(
                text="In-Game Mini-Overlay Ein/Aus",
                bg="#16a34a",
                activebackground="#15803d",
            )

    def _handleAutoReconnect(self) -> None:
        """Attempts non-blocking serial reconnect if Auto-Reconnect is enabled."""
        if self._serial.isConnected or not self._autoReconnectVar.get():
            return

        now = time.time()
        if (now - self._lastReconnectAttempt) * 1000.0 >= self.AUTO_RECONNECT_MS:
            self._lastReconnectAttempt = now
            if self._serial.connect(
                port=self._portVar.get().strip(),
                baudRate=int(self._baudVar.get()),
            ):
                self._serial.applyHardwareConfig(self._profileMgr.hardware)

    def _updateSineGeneratorStep(self) -> None:
        """Calculates and sends the next sine wave sample when Sine Test is active."""
        if not self._sineActive or self._f1Module.isRunning:
            return

        elapsed = time.time() - self._sineStartTime
        freq    = max(0.05, min(5.0, float(self._sineFreqVar.get())))
        amp     = max(0.0, min(18.0, float(self._sineAmpVar.get())))
        axis    = self._sineAxisVar.get()

        value = amp * math.sin(2.0 * math.pi * freq * elapsed)

        for key, var in self._poseVars.items():
            var.set(round(value, 2) if key == axis else 0.0)

        self._applyManualPoseFromSliders()

    def _updateHeaderBadges(self) -> None:
        """Updates the top connection and ESP32 state badges."""
        if self._serial.isConnected:
            self._connBadge.configure(
                text=f"VERBUNDEN ({self._serial.port})",
                bg="#16a34a",
                fg="#ffffff",
            )
            self._connectBtn.configure(text="Trennen")
        else:
            self._connBadge.configure(
                text="GETRENNT (Dry-Run)",
                bg="#cbd5e1",
                fg="#0f172a",
            )
            self._connectBtn.configure(text="Verbinden")

        hwStatus = self._serial.hardwareStatus
        if hwStatus.eStopActive or hwStatus.stateId == 9:
            self._espStateBadge.configure(
                text="ESP32: !!! NOT-AUS (E-STOP) AKTIV !!!",
                bg="#dc2626",
                fg="#ffffff",
            )
        elif hwStatus.stateId == 5:
            self._espStateBadge.configure(
                text="ESP32: AKTIV (RUNNING)",
                bg="#16a34a",
                fg="#ffffff",
            )
        elif hwStatus.stateId in (1, 2, 3, 4):
            self._espStateBadge.configure(
                text=f"ESP32: {hwStatus.stateName}",
                bg="#0284c7",
                fg="#ffffff",
            )
        elif hwStatus.stateId in (6, 7, 8):
            self._espStateBadge.configure(
                text=f"ESP32: {hwStatus.stateName}",
                bg="#d97706",
                fg="#ffffff",
            )
        else:
            self._espStateBadge.configure(
                text=f"ESP32: {hwStatus.stateName}",
                bg="#e2e8f0",
                fg="#0f172a",
            )

    def _updateDashboardAndDebugMonitors(self) -> None:
        """Refreshes live G-forces, 6DoF pose, motor angle bars, and inductive sensor indicators."""
        if self._f1Module.isRunning:
            pose = self._f1Module.lastPose
            gLong = self._f1Module.lastGLong
            gLat  = self._f1Module.lastGLat
            gVert = self._f1Module.lastGVert
            if self._f1Module.isReceivingPackets:
                self._udpStatusLabel.configure(
                    text=f"UDP-Status: EMPFANG AKTIV ({self._f1Module.packetRateHz:4.1f} Hz auf Port {self._f1Module.udpPort})"
                )
            else:
                self._udpStatusLabel.configure(
                    text=f"UDP-Status: Wartet auf F1 24 Pakete (Port {self._f1Module.udpPort})..."
                )
        else:
            pose  = self._currentPose
            gLong = 0.0
            gLat  = 0.0
            gVert = 0.0
            self._udpStatusLabel.configure(text="UDP-Status: Gestoppt")

        self._dashGForceLabel.configure(
            text=f"G-Kräfte : Long: {gLong:+5.2f} G | Lat: {gLat:+5.2f} G | Vert: {gVert:+5.2f} G"
        )
        self._dashPoseLabel.configure(
            text=(
                f"6DoF Pose: Pitch: {pose.pitchDeg:+5.1f}° | Roll: {pose.rollDeg:+5.1f}° | "
                f"Yaw: {pose.yawDeg:+5.1f}° | Surge: {pose.surgeCm:+4.1f} cm | "
                f"Sway: {pose.swayCm:+4.1f} cm | Heave: {pose.heaveCm:+4.1f} cm"
            )
        )

        lastPkt = self._serial.lastPacketStr or "A0.1000,0.1000,0.1000,0.1000,0.1000,0.1000X"
        self._dashPacketLabel.configure(text=f"Letztes Paket: {lastPkt}")

        cmdAngles = self._serial.lastAnglesRad
        actAngles = self._serial.hardwareStatus.actualAnglesRad
        sensors   = self._serial.hardwareStatus.sensorStates

        for i in range(6):
            cRad = cmdAngles[i]
            cDeg = math.degrees(cRad)
            aRad = actAngles[i]

            self._dashMotorLabels[i].configure(text=f"M{i + 1}: {cRad:+6.3f} rad ({cDeg:+5.1f}°)")
            self._cmdAngleBars[i]["value"] = max(0.0, cRad - MIN_SERVO_ANGLE_RAD)
            self._cmdAngleLabels[i].configure(text=f"Soll: {cRad:+6.3f} rad ({cDeg:+5.1f}°)")
            self._actAngleLabels[i].configure(text=f"Ist: {aRad:+6.3f} rad")

            if sensors[i]:
                self._sensorBadges[i].configure(
                    text=f"Sens {i + 1}: HOME (EIN)",
                    bg="#16a34a",
                    fg="#ffffff",
                )
            else:
                self._sensorBadges[i].configure(
                    text=f"Sens {i + 1}: OFFEN",
                    bg="#e2e8f0",
                    fg="#334155",
                )

        if self._serial.isCsvRecording:
            self._csvStatusLbl.configure(text=f"CSV: AKTIV ({self._serial.csvRowCount} Zeilen)")
        else:
            self._csvStatusLbl.configure(text="CSV: Inaktiv")

    def _updateTerminalView(self) -> None:
        """Updates the serial console widget when new log lines arrive."""
        lines = self._serial.getLogLines()
        if len(lines) == self._lastKnownLogCount and (not lines or self._lastKnownLogCount < 400):
            return

        self._lastKnownLogCount = len(lines)
        self._terminalText.configure(state="normal")
        self._terminalText.delete("1.0", "end")
        self._terminalText.insert("end", "\n".join(lines) + "\n")
        self._terminalText.see("end")
        self._terminalText.configure(state="disabled")

    def _onCloseWindow(self) -> None:
        """Cleanly stops background threads, web server, overlay, and serial connection."""
        self._sineActive = False
        if self._f1Module.isRunning:
            self._f1Module.stopBackground()
        if self._miniOverlay is not None:
            self._miniOverlay.destroy()
            self._miniOverlay = None
        if self._webServer is not None:
            self._webServer.stop()
        self._profileMgr.saveConfig()
        self._serial.close()
        if self._root is not None:
            self._root.destroy()
            self._root = None
