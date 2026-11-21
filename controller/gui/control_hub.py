"""Headless HEXADRIVE Control Hub backend orchestrating hardware, web UI shell, overlay, and Ngrok."""

import glob
import os
import shutil
import subprocess
import sys
import threading
import time
from typing import Any, Callable, Dict, Optional
import webbrowser

from controller.games.f1_mock_sender import F1MockUdpSender
from controller.games.f1_telemetry import F1TelemetryModule
from controller.gui.app_window import SimulatorControlCenterApp
from controller.gui.ingame_overlay import OverlayThreadRunner
from controller.input_macros import GameMacroExecutor, WindowsJoystickReader
from controller.kinematics import StewartKinematics
from controller.profile_manager import ProfileManager
from controller.serial_client import EspSerialClient
from controller.session_engine import AutomatedSessionEngine
from controller.web.brand_assets import getThemePalette, renderHexaLogoIcoBytes
from controller.web.database import QueueError
from controller.web.qr_generator import detectNgrokPublicUrl
from controller.web.server import HexaDriveWebServer
from controller.wheelbase import WheelbaseManager


class HexaDriveControlHubApp:
    """
    Central headless HEXADRIVE orchestrator connecting shared ESP32 serial, Stewart kinematics,
    F1 23/24 UDP telemetry, SimTools Motion Studio, AutomatedSessionEngine, Win32 Cockpit Overlay,
    auto-Ngrok, and the FastAPI/WebSocket desktop app shell (/app).
    """

    SUPERVISOR_HZ     = 30.0
    AUTO_RECONNECT_MS = 3000
    NGROK_DOMAIN      = os.environ.get("HEXADRIVE_NGROK_DOMAIN", "").strip()

    def __init__(
        self,
        profileManager: Optional[ProfileManager] = None,
        webServer: Optional[HexaDriveWebServer] = None,
        onAppStreamTick: Optional[Callable[[], None]] = None,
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
        self._wheelbaseMgr    = WheelbaseManager()
        self._macroExec       = GameMacroExecutor(dryRun=False)
        self._joystick        = WindowsJoystickReader()
        self._mockSender      = F1MockUdpSender(targetPort=self._profileMgr.hardware.f1UdpPort)
        self._onAppStreamTick = onAppStreamTick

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

        self._motionApp = SimulatorControlCenterApp(
            profileManager=self._profileMgr,
            kinematics=self._kinematics,
            serialClient=self._serial,
            f1Module=self._f1Module,
        )

        self._miniOverlay: Optional[OverlayThreadRunner] = None
        self._ngrokProc: Optional[subprocess.Popen] = None
        self._uiShellProc: Optional[subprocess.Popen] = None
        self._uiShellStartedAt: float = 0.0
        self._lastReconnectAttempt: float = 0.0
        self._ngrokPublicUrl: str = ""

        self._stopEvent = threading.Event()
        self._supervisorThread: Optional[threading.Thread] = None

        if self._webServer is not None:
            self._webServer.attachAutomation(
                self._sessionEngine,
                f1Module=self._f1Module,
                mockSender=self._mockSender,
                motionStudio=self._motionApp,
                controlHub=self,
            )

    @property
    def motionStudio(self) -> SimulatorControlCenterApp:
        """Returns the integrated headless 6DoF Motion Studio engine."""
        return self._motionApp

    @property
    def sessionEngine(self) -> Optional[AutomatedSessionEngine]:
        """Returns the AutomatedSessionEngine when web/DB is attached."""
        return self._sessionEngine

    @property
    def overlayVisible(self) -> bool:
        """Returns True when the Win32 F1 In-Game Overlay thread is visible."""
        return bool(self._miniOverlay is not None and self._miniOverlay.isVisible)

    @property
    def mockF1Running(self) -> bool:
        """Returns True when the built-in 60 Hz mock F1 UDP sender is running."""
        return bool(self._mockSender.isRunning)

    @property
    def ngrokUrl(self) -> str:
        """Returns the detected or active public Ngrok URL."""
        return self._ngrokPublicUrl

    def run(self, openWindow: bool = True) -> None:
        """Connects hardware/UDP/Ngrok, starts supervisor & session loops, and opens the Web Desktop App."""
        self._attemptInitialConnection()
        if not self._f1Module.isRunning:
            self._f1Module.startBackground(udpPort=self._profileMgr.hardware.f1UdpPort)

        if self._sessionEngine is not None:
            self._sessionEngine.start()
            modeNow = self._webServer.db.getAllSettings().get("operatingMode", "MESSE") if self._webServer else "FREE_PLAY"
            if modeNow == "FREE_PLAY":
                self._sessionEngine.enterFreePlayMode()

        self._autoStartNgrokTunnel()
        self._startSupervisorThread()

        if openWindow and self._webServer is not None:
            self._launchDesktopAppWindow(f"http://127.0.0.1:{self._webServer.port}/app")

        try:
            while not self._stopEvent.is_set():
                if self._uiShellProc is not None and self._uiShellProc.poll() is not None:
                    elapsed = time.monotonic() - self._uiShellStartedAt
                    self._uiShellProc = None
                    # Edge/Chrome hand off single-instance launches quickly (<5s); only auto-exit when window itself closed.
                    if elapsed >= 5.0:
                        break
                    if self._webServer is not None:
                        print(
                            f"[HEXADRIVE] Browser-Fenster wurde an laufende Instanz übergeben — Webserver läuft weiter auf http://127.0.0.1:{self._webServer.port}/app (STRG+C zum Beenden).",
                            flush=True,
                        )
                time.sleep(0.25)
        except KeyboardInterrupt:
            pass
        finally:
            self.shutdown()

    def requestShutdown(self) -> None:
        """Signals the headless main loop to exit gracefully."""
        self._stopEvent.set()

    def shutdown(self) -> None:
        """Tears down hardware threads, overlay, Ngrok, web server, and saves config."""
        self._stopEvent.set()
        if self._supervisorThread is not None and self._supervisorThread.is_alive():
            self._supervisorThread.join(timeout=1.5)
        self._supervisorThread = None

        if self._ngrokProc is not None and self._ngrokProc.poll() is None:
            try:
                self._ngrokProc.terminate()
                self._ngrokProc.wait(timeout=2.0)
            except Exception:
                pass
            self._ngrokProc = None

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

    # =========================================================================
    # NATIVE DESKTOP APP SHELL LAUNCHER (Edge / Chrome --app)
    # =========================================================================

    @staticmethod
    def _findAppBrowserExecutable() -> Optional[str]:
        """Finds Edge or Chrome for launching the chromeless native-style /app window."""
        if sys.platform.startswith("win"):
            candidates = (
                r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
                r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
                r"C:\Program Files\Google\Chrome\Application\chrome.exe",
                r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
            )
            for path in candidates:
                if os.path.isfile(path):
                    return path
        for name in ("msedge", "google-chrome", "chromium", "chromium-browser"):
            found = shutil.which(name)
            if found:
                return found
        return None

    @staticmethod
    def _hexToWin32ColorRef(hexColor: str) -> int:
        """Converts '#rrggbb' hex string into Win32 COLORREF (0x00BBGGRR)."""
        clean = hexColor.lstrip("#")
        if len(clean) != 6:
            return 0x001C0C09
        r = int(clean[0:2], 16)
        g = int(clean[2:4], 16)
        b = int(clean[4:6], 16)
        return (b << 16) | (g << 8) | r

    def applyWindowThemeOnWindows(self, themeName: str = "") -> None:
        """Syncs native Windows DWM caption bar color and taskbar icon with the active appTheme."""
        if not sys.platform.startswith("win"):
            return
        try:
            import ctypes
            from ctypes import wintypes

            user32 = ctypes.windll.user32
            shell32 = ctypes.windll.shell32
            dwmapi = ctypes.windll.dwmapi

            try:
                shell32.SetCurrentProcessExplicitAppUserModelID("HTBLuVA.HEXADRIVE.ControlHub.6DoF")
            except Exception:
                pass

            profileDir = os.path.join(os.path.expanduser("~"), ".hexadrive_app_shell")
            os.makedirs(profileDir, exist_ok=True)
            icoPath = os.path.join(profileDir, "hexadrive_theme.ico")
            with open(icoPath, "wb") as fp:
                fp.write(renderHexaLogoIcoBytes(themeName))

            # Load small (16x16) and large (256/48px) HICONs for window caption + Windows taskbar
            imageIcon = 1
            lrLoadFromFile = 0x0010
            hIconSmall = user32.LoadImageW(None, icoPath, imageIcon, 16, 16, lrLoadFromFile)
            hIconLarge = user32.LoadImageW(None, icoPath, imageIcon, 48, 48, lrLoadFromFile)

            bgHex, _surf, _brand, _acc, _txt = getThemePalette(themeName)
            isDarkMode = ctypes.c_int(0 if (themeName or "").strip() == "theme-light-auto" else 1)
            captionRef = ctypes.c_uint32(self._hexToWin32ColorRef(bgHex))
            textRef = ctypes.c_uint32(0x002A170F if (themeName or "").strip() == "theme-light-auto" else 0x00FCF8F8)

            enumProcType = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)

            def _onWindow(hwnd, _lparam):
                if not user32.IsWindowVisible(hwnd):
                    return True
                length = user32.GetWindowTextLengthW(hwnd)
                if length <= 0:
                    return True
                buf = ctypes.create_unicode_buffer(length + 1)
                user32.GetWindowTextW(hwnd, buf, length + 1)
                if "HEXADRIVE" in buf.value:
                    dwmapi.DwmSetWindowAttribute(hwnd, 20, ctypes.byref(isDarkMode), ctypes.sizeof(isDarkMode))
                    dwmapi.DwmSetWindowAttribute(hwnd, 35, ctypes.byref(captionRef), ctypes.sizeof(captionRef))
                    dwmapi.DwmSetWindowAttribute(hwnd, 36, ctypes.byref(textRef), ctypes.sizeof(textRef))
                    wmSetIcon = 0x0080
                    if hIconSmall:
                        user32.SendMessageW(hwnd, wmSetIcon, 0, hIconSmall)
                    if hIconLarge:
                        user32.SendMessageW(hwnd, wmSetIcon, 1, hIconLarge)
                return True

            user32.EnumWindows(enumProcType(_onWindow), 0)
        except Exception:
            pass

    def _scheduleInitialWindowThemeSync(self) -> None:
        """Applies DWM titlebar color and taskbar icon shortly after Edge/Chrome spawns."""
        if not sys.platform.startswith("win") or self._webServer is None:
            return
        appTheme = str(self._webServer.db.getAllSettings().get("appTheme", "") or "")
        for delaySec in (1.2, 3.0):
            threading.Timer(delaySec, self.applyWindowThemeOnWindows, args=(appTheme,)).start()

    def _launchDesktopAppWindow(self, appUrl: str) -> None:
        """Opens /app inside an isolated Edge/Chrome app window or falls back to default browser."""
        exe = self._findAppBrowserExecutable()
        if exe:
            profileDir = os.path.join(os.path.expanduser("~"), ".hexadrive_app_shell")
            try:
                self._uiShellStartedAt = time.monotonic()
                self._uiShellProc = subprocess.Popen(
                    [
                        exe,
                        f"--app={appUrl}",
                        f"--user-data-dir={profileDir}",
                        "--window-size=1380,880",
                        "--no-first-run",
                    ],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                self._scheduleInitialWindowThemeSync()
                return
            except Exception:
                self._uiShellProc = None
        webbrowser.open(appUrl)

    # =========================================================================
    # SUPERVISOR LOOP (SERIAL, AUTO-RECONNECT, SINE GENERATOR & WS STREAM)
    # =========================================================================

    def _startSupervisorThread(self) -> None:
        """Starts 30 Hz background loop servicing serial I/O, sine generator, and live WS pushes."""
        if self._supervisorThread is not None and self._supervisorThread.is_alive():
            return
        self._supervisorThread = threading.Thread(target=self._supervisorLoop, daemon=True)
        self._supervisorThread.start()

    def _supervisorLoop(self) -> None:
        """Continuously polls ESP32 serial, updates hardware snapshots, steps Sine wave, and pushes 30 Hz frames."""
        interval = 1.0 / self.SUPERVISOR_HZ
        while not self._stopEvent.is_set():
            try:
                self._serial.pollIncoming()
                self._handleAutoReconnect()
                self._motionApp.stepSineGenerator()
                if self._webServer is not None:
                    self._webServer.notifyHardwareStateIfChanged()
                    self._webServer.scheduleAppTelemetryBroadcast()
                if self._onAppStreamTick is not None:
                    self._onAppStreamTick()
            except Exception:
                pass
            time.sleep(interval)

    def _attemptInitialConnection(self) -> None:
        """Attempts initial ESP32 serial connection and pushes saved timings."""
        if self._serial.connect(
            port=self._profileMgr.hardware.serialPort,
            baudRate=self._profileMgr.hardware.baudRate,
        ):
            self._serial.applyHardwareConfig(self._profileMgr.hardware)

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

    # =========================================================================
    # MESSE / FREIZEIT MODE, OVERLAY, HARDWARE & NGROK ACTIONS
    # =========================================================================

    def isMesseModeActive(self) -> bool:
        """Returns True when operatingMode is set to MESSE."""
        if self._webServer is not None:
            return self._webServer.db.getAllSettings().get("operatingMode", "MESSE") == "MESSE"
        return False

    def setMesseMode(self, enabled: bool) -> Dict[str, Any]:
        """Switches cleanly between Messe Mode (Queue + Overlay) and Free-Play (direct 6DoF)."""
        if enabled:
            return self.runOneClickMesseStart()
        return self.enterFreePlayMode()

    def enterFreePlayMode(self) -> Dict[str, Any]:
        """Disables Messe queue/overlay automation and starts unrestricted SimTools 6DoF driving."""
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
            self._miniOverlay.hide()

        return {"messeMode": False, "operatingMode": "FREE_PLAY"}

    def runOneClickMesseStart(self) -> Dict[str, Any]:
        """Enables Messe mode: connects hardware/UDP/Ngrok, shows overlay, and loads 1st driver."""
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

        if self._webServer is not None and not self.overlayVisible:
            self.toggleMiniOverlay(enabled=True)

        return {"messeMode": True, "operatingMode": "MESSE", "startedEntry": startedEntry}

    def toggleMiniOverlay(self, enabled: Optional[bool] = None) -> bool:
        """Shows or hides the Win32 Per-Pixel-Alpha F1 Cockpit Overlay."""
        if self._webServer is None:
            return False
        if self._miniOverlay is None:
            self._miniOverlay = OverlayThreadRunner(
                webServer=self._webServer,
                sessionEngine=self._sessionEngine,
            )
        target = (not self._miniOverlay.isVisible) if enabled is None else bool(enabled)
        if target:
            return self._miniOverlay.show()
        self._miniOverlay.hide()
        return False

    def toggleMockRace(self, enabled: Optional[bool] = None) -> bool:
        """Starts or stops the built-in 60 Hz F1 24 mock UDP stream for home testing."""
        target = (not self._mockSender.isRunning) if enabled is None else bool(enabled)
        if target:
            running = self._mockSender.start(targetPort=self._f1Module.udpPort)
            if running and not self._f1Module.isRunning:
                self._f1Module.startBackground(udpPort=self._f1Module.udpPort)
            return bool(running)
        self._mockSender.stop()
        return False

    def sendRemoteStart(self) -> None:
        """Commands ESP32 CSTARTX homing -> normal -> running sequence."""
        self._serial.sendRemoteStart()

    def sendRemoteStop(self) -> None:
        """Stops active F1/Sine telemetry and commands ESP32 CSTOPX soft-park."""
        if self._f1Module.isRunning:
            self._f1Module.stopBackground()
        if self._motionApp.sineActive:
            self._motionApp.toggleSineGenerator(enabled=False)
        self._serial.sendRemoteStop()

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
        """Stores a detected Ngrok URL into booth settings and triggers WebSocket broadcast."""
        if not detectedUrl:
            return
        self._ngrokPublicUrl = detectedUrl
        if self._webServer is not None:
            self._webServer.db.updateSettings({"publicBaseUrl": detectedUrl})
            self._webServer.wsHub.scheduleBroadcast(self._webServer.db, self._webServer.getHardwareSnapshot())

    def detectNgrokNow(self) -> Optional[str]:
        """Queries local Ngrok API on port 4040 synchronously and starts Ngrok if needed."""
        if self._webServer is None:
            return None
        detected = detectNgrokPublicUrl(localPort=self._webServer.port)
        if detected:
            self._applyDetectedNgrokUrl(detected)
            return detected
        self._autoStartNgrokTunnel()
        return None

    def _autoStartNgrokTunnel(self) -> None:
        """Launches hidden ngrok tunnel automatically if no active tunnel exists on port 4040."""
        if self._webServer is None:
            return
        port = int(self._webServer.port)

        def _worker() -> None:
            existing = detectNgrokPublicUrl(localPort=port)
            if existing:
                self._applyDetectedNgrokUrl(existing)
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
                    self._applyDetectedNgrokUrl(detected)
                    return

        threading.Thread(target=_worker, daemon=True).start()
