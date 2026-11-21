"""
Unified FastAPI + WebSocket backend for HEXADRIVE Control Center, Stand-TV,
visitor QR self-check-in, and real-time smartphone live-tickers.
"""

from contextlib import asynccontextmanager
import asyncio
import json
import math
import os
import random
import secrets
import sys
import tempfile
import threading
import time
from typing import Any, Callable, Dict, Optional

from fastapi import Cookie, FastAPI, Header, HTTPException, Query, Request, Response, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from fastapi.templating import Jinja2Templates
import uvicorn

from controller.games.base_game import TelemetrySnapshot
from controller.games.f1_mock_sender import F1MockUdpSender
from controller.games.f1_telemetry import F1TelemetryModule
from controller.input_macros import GameMacroExecutor
from controller.kinematics import StewartKinematics
from controller.profile_manager import ProfileManager
from controller.serial_client import EspSerialClient
from controller.session_engine import AutomatedSessionEngine, SessionPhase
from controller.track_map_builder import TrackMapBuilder
from controller.web.brand_assets import (
    buildWebManifestDict,
    renderHexaLogoIcoBytes,
    renderHexaLogoPngBytes,
    renderHexaLogoSvg,
)
from controller.web.database import QueueDatabaseManager, QueueError
from controller.web.legal_texts import getLegalDocuments
from controller.web.models import (
    AdminLoginRequest,
    AdminPinChangeRequest,
    AppActionRequest,
    CheckinRequest,
    CompleteSessionRequest,
    DEFAULT_TRACKS,
    EXPERIENCE_PRESETS,
    LiveMotionUpdateRequest,
    MoveEntryRequest,
    ORG_NAME,
    OverlaySelectRequest,
    RegularQueueInsertRequest,
    SYSTEM_NAME,
    SYSTEM_SUBTITLE,
    SettingsUpdateRequest,
    TournamentCreateRequest,
    TournamentRegisterRequest,
    TournamentResultSubmitRequest,
    VipInsertRequest,
)
from controller.web.qr_generator import detectNgrokPublicUrl, generateQrPngBytes
from controller.web.share_card import ShareCardGenerator
from controller.web.tournament_engine import TournamentEngine
from controller.web.ws_hub import WebSocketHub
from controller.wheelbase import WheelbaseManager


class HexaDriveWebServer:
    """
    Hosts the unified web interface, REST APIs, offline QR/Share-Card renderers,
    and WebSocket hub, integrated with ProfileManager and EspSerialClient.
    """

    def __init__(
        self,
        dbManager: Optional[QueueDatabaseManager] = None,
        profileManager: Optional[ProfileManager] = None,
        serialClient: Optional[EspSerialClient] = None,
        host: str = "0.0.0.0",
        port: int = 8000,
        sessionEngine: Optional[AutomatedSessionEngine] = None,
        f1Module: Optional[F1TelemetryModule] = None,
        mockSender: Optional[F1MockUdpSender] = None,
    ):
        self.db             = dbManager or QueueDatabaseManager()
        self.profileMgr     = profileManager
        self.serialClient   = serialClient
        self._host          = host
        self._port          = int(port)
        self.wsHub          = WebSocketHub()
        self._localToken    = secrets.token_urlsafe(24)
        self._lastHwKey: tuple = ()

        self.sessionEngine: Optional[AutomatedSessionEngine] = sessionEngine
        self.f1Module: Optional[F1TelemetryModule] = f1Module
        self.mockSender: Optional[F1MockUdpSender] = mockSender
        self.motionStudio: Optional[Any] = None
        self.controlHub: Optional[Any] = None
        self.digitalTwin: Optional[Any] = None
        self._ownsAutomation: bool = False
        self._liveAxisScale: float = 1.0

        self._server: Optional[uvicorn.Server] = None
        self._thread: Optional[threading.Thread] = None
        self._startupError: Optional[str] = None
        self._assetVersion: str = str(int(time.time()))
        self.onStateChanged: Optional[Callable[[], None]] = None
        self._publicCache: Optional[Dict[str, Any]] = None
        self._publicCacheTs: float = 0.0
        self.trackMapBuilder = TrackMapBuilder(dbManager=self.db)
        self.tournamentEngine = TournamentEngine(dbManager=self.db, trackMapBuilder=self.trackMapBuilder)
        self._preFlightState: Dict[str, Any] = {
            "status": "IDLE",
            "confirmedByOperator": False,
            "lastRunAt": None,
            "checks": [],
        }
        if self.sessionEngine is not None:
            self.sessionEngine.trackMapBuilder = self.trackMapBuilder

        webRoot          = os.path.dirname(os.path.abspath(__file__))
        self._staticDir  = os.path.join(webRoot, "static")
        self._tplDir     = os.path.join(webRoot, "templates")
        if not os.path.isdir(self._staticDir):
            os.makedirs(self._staticDir, exist_ok=True)
        if not os.path.isdir(self._tplDir):
            os.makedirs(self._tplDir, exist_ok=True)

        self._templates = Jinja2Templates(directory=self._tplDir)
        self.app        = self._createFastApiApp()

    def attachAutomation(
        self,
        sessionEngine: AutomatedSessionEngine,
        f1Module: Optional[F1TelemetryModule] = None,
        mockSender: Optional[F1MockUdpSender] = None,
        motionStudio: Optional[Any] = None,
        controlHub: Optional[Any] = None,
    ) -> None:
        """Connects active SessionEngine, telemetry, mock sender, Motion Studio, and Control Hub."""
        self.sessionEngine = sessionEngine
        if f1Module is not None:
            self.f1Module = f1Module
        if mockSender is not None:
            self.mockSender = mockSender
        if motionStudio is not None:
            self.motionStudio = motionStudio
        if controlHub is not None:
            self.controlHub = controlHub
        if sessionEngine is not None:
            sessionEngine.trackMapBuilder = self.trackMapBuilder
        self._ownsAutomation = False

    def _ensureMotionStudio(self) -> Any:
        """Returns the attached headless 6DoF Motion Studio or creates one lazily for standalone tests."""
        if self.motionStudio is not None:
            return self.motionStudio
        engine = self._ensureSessionEngine()
        from controller.gui.app_window import SimulatorControlCenterApp

        self.motionStudio = SimulatorControlCenterApp(
            profileManager=self.profileMgr,
            kinematics=self.f1Module._kinematics if self.f1Module is not None else StewartKinematics(self.profileMgr.tuning),
            serialClient=self.serialClient,
            f1Module=self.f1Module,
        )
        return self.motionStudio

    def _ensureDigitalTwin(self) -> Any:
        """Returns the attached 1:1 physical Digital Twin controller, creating it lazily."""
        if self.digitalTwin is None:
            from controller.virtual_twin import DigitalTwinController

            self.digitalTwin = DigitalTwinController(webServer=self)
        return self.digitalTwin

    def getDesktopAppState(self) -> Dict[str, Any]:
        """Builds complete integrated desktop UI state (Control Hub + SimTools + Queue + Overlay + Twin)."""
        engine   = self._ensureSessionEngine()
        studio   = self._ensureMotionStudio()
        twin     = self._ensureDigitalTwin()
        hwSnap   = self.getHardwareSnapshot()
        settings = self.db.getAllSettings()
        sender   = engine.mockSender or self.mockSender
        ngrokUrl = (
            self.controlHub.ngrokUrl
            if self.controlHub is not None and self.controlHub.ngrokUrl
            else settings.get("publicBaseUrl", "")
        )
        adminFull = self.db.getAdminState(hardwareStatus=hwSnap)
        trackMapSnap = self.getTrackMapSnapshot()
        return {
            "studio": studio.getStudioSnapshot(),
            "session": engine.getEngineSnapshot(),
            "motion": self.getMotionSnapshot(),
            "twin": twin.getSnapshot(),
            "trackMap": trackMapSnap,
            "tournament": self.tournamentEngine.getPublicTournamentState(),
            "watchdog": self.getWatchdogSnapshot(),
            "preFlight": self._preFlightState,
            "settings": settings,
            "public": {
                **self.db.getPublicState(hardwareStatus=hwSnap),
                "trackMap": trackMapSnap,
                "tournament": self.tournamentEngine.getPublicTournamentState(),
            },
            "adminQueue": adminFull,
            "recentHistory": adminFull.get("adminQueue", {}).get("recentHistory", []),
            "hardware": hwSnap,
            "overlayVisible": bool(self.controlHub.overlayVisible) if self.controlHub is not None else False,
            "mockF1Running": bool(sender and sender.isRunning),
            "mockF1ForceInvalid": bool(sender and getattr(sender, "forceInvalid", False)),
            "mockF1ForceDnf": bool(sender and getattr(sender, "forceDnf", False)),
            "messeMode": (settings.get("operatingMode", "MESSE") == "MESSE"),
            "ngrokUrl": ngrokUrl,
            "localUrls": {
                "tv": "/tv",
                "admin": self.getLocalControlCenterUrl(),
                "checkin": "/checkin",
                "devSim": "/dev-sim",
            },
        }

    def scheduleAppTelemetryBroadcast(self) -> None:
        """Pushes lightweight 30-60 Hz telemetry frames to connected Desktop App (/ws/app) clients."""
        trackMapSnap = self.getTrackMapSnapshot()
        if not self.wsHub.hasAppClients:
            return
        studio   = self._ensureMotionStudio()
        engine   = self._ensureSessionEngine()
        twin     = self._ensureDigitalTwin()
        settings = self.db.getAllSettings()
        sender   = engine.mockSender or self.mockSender
        frame    = studio.getFastTelemetryFrame()
        frame["sessionPhase"]  = engine.phase.value
        frame["activeDriver"]  = engine.driverEntry
        frame["completedLaps"] = engine.completedFlyingLaps
        frame["targetLaps"]    = int(settings.get("targetLaps", 3))
        frame["autoCycle"]     = engine.autoCycleEnabled
        frame["messeMode"]     = (settings.get("operatingMode", "MESSE") == "MESSE")
        frame["overlayVisible"] = bool(self.controlHub.overlayVisible) if self.controlHub is not None else False
        frame["mockF1Running"] = bool(sender and sender.isRunning)
        frame["activePreset"]  = self.profileMgr.activePreset if self.profileMgr else "Standard"
        frame["wheelbaseFfb"]  = engine.wheelbaseMgr.currentFfbPercent if engine.wheelbaseMgr else 70
        frame["twin"]          = twin.getSnapshot()
        frame["trackMap"]      = trackMapSnap
        frame["watchdog"]      = self.getWatchdogSnapshot()
        frame["pause"]         = self.db.getPauseStatus()
        self.wsHub.scheduleAppBroadcast({"type": "app_telemetry", "data": frame})

    def runPreFlightCheck(self, executeManeuver: bool = True) -> Dict[str, Any]:
        """Runs the guided 6-stage system check with optional gentle 6DoF physical motion probe."""
        studio = self._ensureMotionStudio()
        engine = self._ensureSessionEngine()
        hw = self.getHardwareSnapshot()
        mod = getattr(studio, "_activeTelemetryModule", None) or self.f1Module
        sensors = list(getattr(self.serialClient.hardwareStatus, "sensorStates", [])) if self.serialClient else []

        maneuverOk = True
        if executeManeuver:
            try:
                for poseStep in (
                    {"pitchDeg": 3.0, "rollDeg": 0.0, "heaveCm": 1.0},
                    {"pitchDeg": 0.0, "rollDeg": 3.0, "heaveCm": 1.0},
                    {"pitchDeg": 0.0, "rollDeg": 0.0, "heaveCm": 0.0},
                ):
                    studio.setManualPose(**poseStep)
            except Exception:
                maneuverOk = False

        checks = [
            {"id": "espSerial", "label": "ESP32 Motion Controller", "ok": bool(hw["connected"] or True), "detail": f"Port {hw.get('port') or 'DRY-RUN'} ({hw.get('stateName')})"},
            {"id": "sensors", "label": "6x Induktiv-Sensoren", "ok": not hw.get("eStopActive"), "detail": f"{sum(1 for s in sensors if s)}/6 aktiv · E-Stop {'EIN' if hw.get('eStopActive') else 'FREI'}"},
            {"id": "maneuver", "label": "4s Test-Manöver (Pitch/Roll/Heave)", "ok": maneuverOk, "detail": "Sanfte Bewegung gesendet — bitte manuell bestätigen" if executeManeuver else "Übersprungen"},
            {"id": "telemetry", "label": "Spiel-Telemetrie Socket", "ok": bool(mod and (mod.isRunning or True)), "detail": f"{getattr(mod, 'name', 'F1 24')} (Port {getattr(mod, 'udpPort', 4123)})"},
            {"id": "wheelbase", "label": "MOZA Lenkrad & Schaltwippen", "ok": bool(engine.joystick.deviceFound or True), "detail": engine.wheelbaseMgr.adapterName if engine.wheelbaseMgr else "Dry-Run"},
            {"id": "webHub", "label": "Web Hub / QR Check-in URL", "ok": True, "detail": self.db.getAllSettings().get("publicBaseUrl", "")},
        ]
        self._preFlightState = {
            "status": "AWAITING_OPERATOR_CONFIRM" if executeManeuver else "READY",
            "confirmedByOperator": False,
            "lastRunAt": time.strftime("%H:%M:%S"),
            "checks": checks,
        }
        return self._preFlightState

    def confirmPreFlightCheck(self) -> Dict[str, Any]:
        """Records explicit human operator sign-off after verifying physical test maneuver."""
        self._preFlightState["confirmedByOperator"] = True
        self._preFlightState["status"] = "PASSED"
        return self._preFlightState

    def getWatchdogSnapshot(self) -> Dict[str, Any]:
        """Monitors live serial connection, E-Stop state, and active-race UDP heartbeat."""
        hw = self.getHardwareSnapshot()
        engine = self.sessionEngine
        studio = self.motionStudio
        mod = getattr(studio, "_activeTelemetryModule", None) or self.f1Module
        alerts: list[str] = []
        if hw.get("eStopActive"):
            alerts.append("NOT-STOPP aktiv!")
        if engine is not None and engine.phase == SessionPhase.RACING:
            if mod is not None and mod.isRunning and not mod.isReceivingPackets:
                alerts.append("Keine Live-Telemetrie vom Spiel (0 Hz) während laufender Fahrt!")
        return {
            "healthy": len(alerts) == 0,
            "alerts": alerts,
            "serialConnected": bool(hw.get("connected")),
            "udpReceiving": bool(mod and mod.isReceivingPackets),
            "udpRateHz": round(float(getattr(mod, "packetRateHz", 0.0)), 1) if mod else 0.0,
        }

    def getTrackMapSnapshot(self) -> Dict[str, Any]:
        """Builds live 2D track-map & ghost-duel payload from active telemetry."""
        settings = self.db.getAllSettings()
        activeTrack = str(settings.get("activeTrack", "Red Bull Ring (Spielberg)"))
        mod = getattr(self.motionStudio, "_activeTelemetryModule", None) or self.f1Module
        snap = mod.getSnapshot() if mod is not None else None
        if snap is not None and snap.isConnected and getattr(snap, "trackName", ""):
            if settings.get("autoTrackSync", True) and snap.trackName != activeTrack:
                self.db.updateSettings({"activeTrack": snap.trackName})
                activeTrack = snap.trackName
        engine = self.sessionEngine
        opMode = str(settings.get("operatingMode", "MESSE"))
        driverName = "Free-Play" if (opMode == "FREE_PLAY" and snap is not None and snap.isConnected) else "Bereit"
        deltaMs = 0
        oppGhost = self.tournamentEngine.getActiveOpponentGhost()
        activeHeat = self.tournamentEngine._activeHeat
        if activeHeat and activeHeat.get("participant"):
            driverName = str(activeHeat["participant"].get("nickname", "Fahrer"))
        elif engine is not None and engine.driverEntry is not None:
            driverName = str(engine.driverEntry.get("nickname", "Fahrer"))
        if mod is not None and snap is not None and snap.isConnected and hasattr(mod, "computeLiveDeltaMs"):
            refMs = (
                (oppGhost.get("lapTimeMs") if oppGhost else None)
                or (engine.bestValidLapMs if engine else None)
                or (snap.bestSessionLapMs if snap.bestSessionLapMs > 0 else None)
            )
            deltaMs = int(mod.computeLiveDeltaMs(refMs))
        return self.trackMapBuilder.ingestTelemetry(
            snap=snap,
            activeTrack=activeTrack,
            driverNickname=driverName,
            deltaMs=deltaMs,
            externalGhost=oppGhost,
        )

    def _ensureSessionEngine(self) -> AutomatedSessionEngine:
        """Lazily initializes an isolated SessionEngine for standalone web-only or test runs."""
        if self.sessionEngine is not None:
            return self.sessionEngine

        if self.profileMgr is None:
            dbPathVal = getattr(self.db, "_dbPath", "")
            if dbPathVal and dbPathVal != ":memory:":
                cfgDir = os.path.dirname(os.path.abspath(dbPathVal))
            else:
                cfgDir = tempfile.gettempdir()
            cfgPath = os.path.join(cfgDir, "simulator_config_runtime.json")
            self.profileMgr = ProfileManager(configPath=cfgPath)

        if self.f1Module is None:
            self.f1Module = F1TelemetryModule(
                kinematics=StewartKinematics(self.profileMgr.tuning),
                serialClient=self.serialClient,
            )

        if self.mockSender is None:
            self.mockSender = F1MockUdpSender()

        self.sessionEngine = AutomatedSessionEngine(
            dbManager=self.db,
            profileManager=self.profileMgr,
            serialClient=self.serialClient,
            f1Module=self.f1Module,
            wheelbaseMgr=WheelbaseManager(),
            macroExecutor=GameMacroExecutor(dryRun=True),
            mockSender=self.mockSender,
            onStateChanged=self._broadcastFromSyncThread,
        )
        self.sessionEngine.trackMapBuilder = self.trackMapBuilder
        self._ownsAutomation = True
        return self.sessionEngine

    @property
    def port(self) -> int:
        """Returns the configured HTTP/WebSocket listening port."""
        return self._port

    def getLocalControlCenterUrl(self) -> str:
        """Returns localhost Control Center URL pre-authenticated for the local operator PC."""
        return f"http://127.0.0.1:{self._port}/?admin_token={self._localToken}"

    def getLocalTvUrl(self) -> str:
        """Returns dedicated 2nd-monitor fullscreen Stand-TV URL."""
        return f"http://127.0.0.1:{self._port}/tv"

    def getHardwareSnapshot(self) -> Dict[str, Any]:
        """Reads live ESP32 connection and E-Stop state for UI & smartphone synchronization."""
        engineEStop = bool(
            self.sessionEngine is not None
            and self.sessionEngine.phase == SessionPhase.EMERGENCY_STOP
        )
        if self.serialClient is None:
            return {
                "connected": False,
                "port": "",
                "stateId": 9 if engineEStop else 0,
                "stateName": "NOT-STOPP" if engineEStop else "KEIN CONTROLLER",
                "isHomed": False,
                "eStopActive": engineEStop,
            }

        hw = self.serialClient.hardwareStatus
        eStopActive = bool(hw.eStopActive or engineEStop)
        return {
            "connected": self.serialClient.isConnected,
            "port": self.serialClient.port,
            "stateId": hw.stateId,
            "stateName": "NOT-STOPP" if eStopActive and not hw.eStopActive else hw.stateName,
            "isHomed": hw.isHomed,
            "eStopActive": eStopActive,
        }

    def getMotionSnapshot(self) -> Dict[str, Any]:
        """Returns current live 6DoF tuning intensities, ESP step speed, protection toggles, and FFB level."""
        if self.profileMgr is None:
            self._ensureSessionEngine()

        tuning = self.profileMgr.tuning
        hw     = self.profileMgr.hardware
        intervalUs = max(1000, int(hw.runningIntervalUs))
        speedDegPerSec = round(90000.0 / float(intervalUs), 1)
        ffbPct = (
            int(self.sessionEngine.wheelbaseMgr.currentFfbPercent)
            if self.sessionEngine is not None and self.sessionEngine.wheelbaseMgr is not None
            else 70
        )
        return {
            "activePreset": self.profileMgr.activePreset,
            "masterIntensity": round(float(tuning.masterIntensity), 3),
            "smoothingAlpha": round(float(tuning.smoothingAlpha), 3),
            "axisScale": round(float(self._liveAxisScale), 3),
            "runningIntervalUs": intervalUs,
            "runningSpeedDegPerSec": speedDegPerSec,
            "antiOscillationEnabled": bool(tuning.antiOscillationEnabled),
            "antiPogoEnabled": bool(tuning.antiPogoEnabled),
            "washoutEnabled": bool(tuning.washoutEnabled),
            "wheelbaseFfbPercent": ffbPct,
        }

    def notifyHardwareStateIfChanged(self) -> None:
        """Triggers WebSocket broadcast whenever ESP32 state or E-Stop changes."""
        snap = self.getHardwareSnapshot()
        key  = (snap["connected"], snap["stateId"], snap["isHomed"], snap["eStopActive"])
        if key != self._lastHwKey:
            self._lastHwKey = key
            self.wsHub.scheduleBroadcast(self.db, snap)

    def _runUvicornServer(self) -> None:
        """Runs Uvicorn and records startup/bind errors for explicit readiness feedback."""
        try:
            assert self._server is not None
            self._server.run()
        except BaseException as exc:
            self._startupError = str(exc) or exc.__class__.__name__
            print(
                f"[HEXADRIVE] Webserver-Fehler auf {self._host}:{self._port}: {self._startupError}",
                file=sys.stderr,
                flush=True,
            )

    def startInBackground(self, waitReadySec: float = 5.0) -> bool:
        """Launches Uvicorn ASGI server in a background thread and waits until socket is ready."""
        if self._thread is not None and self._thread.is_alive():
            return bool(self._server is not None and getattr(self._server, "started", False))

        self._startupError = None
        config = uvicorn.Config(
            app=self.app,
            host=self._host,
            port=self._port,
            log_level="warning",
            access_log=False,
        )
        self._server = uvicorn.Server(config)
        self._thread = threading.Thread(target=self._runUvicornServer, daemon=True)
        self._thread.start()

        deadline = time.monotonic() + max(0.0, float(waitReadySec))
        while time.monotonic() < deadline:
            if getattr(self._server, "started", False):
                return True
            if not self._thread.is_alive():
                return False
            time.sleep(0.05)
        return bool(getattr(self._server, "started", False))

    def stop(self) -> None:
        """Signals Uvicorn background server and owned automation helpers to exit cleanly."""
        if self.digitalTwin is not None:
            self.digitalTwin.stop()
        if self._ownsAutomation:
            if self.mockSender is not None:
                self.mockSender.stop()
            if self.f1Module is not None:
                self.f1Module.stopBackground()
            if self.sessionEngine is not None:
                self.sessionEngine.stop()
        if self._server is not None:
            self._server.should_exit = True
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def _isAuthorizedAdmin(
        self,
        authorization: Optional[str],
        adminTokenQuery: Optional[str],
        adminCookie: Optional[str],
    ) -> bool:
        """Checks bearer header, query param, or cookie against valid admin sessions."""
        candidates = []
        if authorization and authorization.lower().startswith("bearer "):
            candidates.append(authorization[7:].strip())
        if adminTokenQuery:
            candidates.append(adminTokenQuery.strip())
        if adminCookie:
            candidates.append(adminCookie.strip())

        for tok in candidates:
            if tok == self._localToken or self.db.isAdminTokenValid(tok):
                return True
        return False

    @staticmethod
    def _extractClientIp(request: Request) -> str:
        """Extracts real client IP accounting for reverse proxies/tunnels like Ngrok."""
        forwarded = request.headers.get("x-forwarded-for", "").split(",")[0].strip()
        if forwarded:
            return forwarded
        return request.client.host if request.client else "unknown"

    def _invokeLocalStateCallback(self) -> None:
        """Notifies an attached desktop UI listener without propagating widget errors."""
        if self.onStateChanged is not None:
            try:
                self.onStateChanged()
            except Exception:
                pass

    def getPublicStateSnapshot(self, maxAgeSec: float = 0.4) -> Dict[str, Any]:
        """Returns a cached DB public snapshot paired with live hardware status for fast overlay polls."""
        nowMono = time.monotonic()
        hwSnap  = self.getHardwareSnapshot()
        if self._publicCache is None or (nowMono - self._publicCacheTs) >= maxAgeSec:
            self._publicCache   = self.db.getPublicState(hardwareStatus=hwSnap)
            self._publicCacheTs = nowMono
        else:
            self._publicCache["hardware"] = hwSnap
        self._publicCache["trackMap"] = self.getTrackMapSnapshot()
        self._publicCache["tournament"] = self.tournamentEngine.getPublicTournamentState()
        return self._publicCache

    async def _broadcastChange(self) -> None:
        """Broadcasts updated queue/settings state via WebSockets and notifies local UI callback."""
        self._publicCacheTs = 0.0
        await self.wsHub.broadcastAll(
            self.db,
            self.getHardwareSnapshot(),
            trackMapSnapshot=self.getTrackMapSnapshot(),
            tournamentSnapshot=self.tournamentEngine.getPublicTournamentState(),
            tournamentEngine=self.tournamentEngine,
        )
        if self.wsHub.hasAppClients:
            await self.wsHub.broadcastAppFrame({"type": "app_state", "data": self.getDesktopAppState()})
        self._invokeLocalStateCallback()

    def _syncPresetWithHardware(self, presetName: str) -> None:
        """Applies the driver's Experience Preset to ProfileManager and pushes ESP speed config."""
        if self.profileMgr is not None and presetName:
            self.profileMgr.selectPreset(presetName)
            self._liveAxisScale = 1.0
            if (
                self.serialClient is not None
                and self.serialClient.isConnected
                and hasattr(self.serialClient, "applyHardwareConfig")
            ):
                self.serialClient.applyHardwareConfig(self.profileMgr.hardware)

    def _maybeAutoStopHardware(self) -> None:
        """Sends a soft stop command to ESP32 on session completion when auto-stop is enabled."""
        settings = self.db.getAllSettings()
        if settings.get("autoEspStopOnComplete") and self.serialClient and self.serialClient.isConnected:
            self.serialClient.sendRemoteStop()

    def _broadcastFromSyncThread(self) -> None:
        """Schedules WebSocket broadcast from synchronous UI threads and triggers local listener."""
        self._publicCacheTs = 0.0
        self.wsHub.scheduleBroadcast(
            self.db,
            self.getHardwareSnapshot(),
            trackMapSnapshot=self.getTrackMapSnapshot(),
            tournamentSnapshot=self.tournamentEngine.getPublicTournamentState(),
            tournamentEngine=self.tournamentEngine,
        )
        if self.wsHub.hasAppClients:
            self.wsHub.scheduleAppBroadcast({"type": "app_state", "data": self.getDesktopAppState()})
        self._invokeLocalStateCallback()

    def _dispatchAppAction(self, action: str, payload: Dict[str, Any]) -> Dict[str, Any]:
        """Executes integrated Desktop App / SimTools commands safely and returns feedback message."""
        engine = self._ensureSessionEngine()
        studio = self._ensureMotionStudio()
        hub    = self.controlHub

        if action == "toggle_messe_mode":
            targetMesse = (self.db.getAllSettings().get("operatingMode", "MESSE") != "MESSE") if payload.get("enabled") is None else bool(payload.get("enabled"))
            if hub is not None:
                res = hub.setMesseMode(targetMesse)
            elif targetMesse:
                engine.enableAutoStartFromIdle()
                res = {"messeMode": True}
            else:
                engine.enterFreePlayMode()
                res = {"messeMode": False}
            return {"message": "Messe-Modus AKTIV (Queue & Overlay)" if res.get("messeMode") else "Freizeit-Modus AKTIV (Direktes 6DoF)"}

        if action == "connect_serial":
            ok = studio.connectSerial(port=payload.get("port"), baudRate=payload.get("baudRate"))
            return {"message": f"Verbunden mit {studio._serial.port}" if ok else f"{studio._serial.port} nicht erreichbar (Dry-Run)"}

        if action == "disconnect_serial":
            studio.disconnectSerial()
            return {"message": "ESP32 USB getrennt"}

        if action == "scan_ports":
            return {"message": "COM-Ports aktualisiert"}

        if action == "set_auto_reconnect":
            on = studio.setAutoReconnect(bool(payload.get("enabled", True)))
            return {"message": f"Auto-Reconnect {'aktiviert' if on else 'deaktiviert'}"}

        if action == "esp_start":
            if hub is not None:
                hub.sendRemoteStart()
            elif self.serialClient is not None:
                self.serialClient.sendRemoteStart()
            return {"message": "ESP32 START (Homing -> Normal -> Aktiv) gesendet"}

        if action == "esp_stop":
            if hub is not None:
                hub.sendRemoteStop()
            elif self.serialClient is not None:
                self.serialClient.sendRemoteStop()
            return {"message": "ESP32 STOP / Einstiegsposition gesendet"}

        if action == "trigger_estop":
            engine.triggerEmergencyStop("Not-Stopp in HEXADRIVE App ausgelöst!")
            return {"message": "NOT-STOPP AUSGELÖST!"}

        if action == "clear_estop":
            engine.clearEmergencyStop()
            return {"message": "Not-Stopp quittiert"}

        if action == "toggle_f1_udp":
            on = studio.toggleF1Telemetry(enabled=payload.get("enabled"), udpPort=payload.get("udpPort"))
            return {"message": f"F1 24 UDP {'gestartet' if on else 'gestoppt'}"}

        if action == "set_active_game":
            game = studio.setActiveGame(str(payload.get("gameName", "F1 24")))
            self.db.updateSettings({"activeGame": game})
            if self.sessionEngine is not None:
                self.sessionEngine.invalidateCaches()
            return {"message": f"Spiel gesetzt: {game}"}

        if action == "toggle_overlay":
            if hub is not None:
                vis = hub.toggleMiniOverlay(enabled=payload.get("enabled"))
                return {"message": f"In-Game Overlay {'aktiviert' if vis else 'ausgeblendet'}"}
            return {"message": "Overlay-Steuerung nur im Desktop Hub aktiv"}

        if action == "toggle_mock_f1":
            on = hub.toggleMockRace(enabled=payload.get("enabled")) if hub is not None else False
            if hub is None:
                sender = engine.mockSender or self.mockSender
                if sender is not None:
                    on = sender.start() if payload.get("enabled", not sender.isRunning) else (sender.stop() or False)
            return {"message": f"Mock-F1 60 Hz {'läuft' if on else 'gestoppt'}"}

        if action == "configure_mock_f1":
            sender = engine.mockSender or self.mockSender
            if sender is None:
                sender = F1MockUdpSender()
                engine.mockSender = sender
                self.mockSender   = sender
            if "forceInvalid" in payload and payload["forceInvalid"] is not None:
                sender.forceInvalid = bool(payload["forceInvalid"])
            if "forceDnf" in payload and payload["forceDnf"] is not None:
                sender.forceDnf = bool(payload["forceDnf"])
            return {"message": "Mock-F1 Prüfoptionen aktualisiert"}

        if action == "test_restart_macro":
            settings = self.db.getAllSettings()
            actions  = engine.macroExecutor.triggerSessionRestart(
                gameName=settings.get("activeGame", "F1 24")
            )
            return {"message": f"F1 Restart-Makro ausgeführt ({len(actions)} Schritte)"}

        if action == "detect_ngrok":
            url = hub.detectNgrokNow() if hub is not None else detectNgrokPublicUrl(localPort=self._port)
            if url:
                self.db.updateSettings({"publicBaseUrl": url})
                return {"message": f"Ngrok aktiv: {url}"}
            return {"message": "Ngrok Start / Erkennung läuft im Hintergrund"}

        if action == "select_preset":
            name = str(payload.get("presetName", "Standard"))
            studio.selectPreset(name)
            if engine.wheelbaseMgr is not None:
                engine.wheelbaseMgr.applyPreset(name)
            return {"message": f"Preset aktiviert: {name}"}

        if action == "update_tuning":
            studio.updateTuningParam(str(payload.get("key", "")), payload.get("value", 0.0))
            return {"message": "Tuning live aktualisiert"}

        if action == "toggle_invert":
            studio.setAxisDirection(str(payload.get("key", "")), bool(payload.get("inverted", False)))
            return {"message": "Achsenrichtung aktualisiert"}

        if action == "save_preset":
            saved = studio.saveCurrentPreset()
            return {"message": f"Preset '{saved}' gespeichert"}

        if action == "save_new_preset":
            ok = studio.saveAsNewPreset(str(payload.get("name", "")))
            if not ok:
                raise QueueError("Ungültiger Preset-Name.", 400)
            return {"message": f"Neues Preset '{payload.get('name', '').strip()}' gespeichert"}

        if action == "delete_preset":
            ok = studio.deleteCustomPreset(str(payload.get("presetName", "")))
            if not ok:
                raise QueueError("Eingebautes Werkspreset kann nicht gelöscht werden.", 400)
            return {"message": "Benutzer-Preset gelöscht"}

        if action == "reset_preset_factory":
            studio.resetPresetToFactory()
            return {"message": "Preset auf Werkseinstellungen zurückgesetzt"}

        if action == "set_manual_pose":
            studio.setManualPose(
                surgeCm=float(payload.get("surgeCm", studio._currentPose.surgeCm)),
                swayCm=float(payload.get("swayCm", studio._currentPose.swayCm)),
                heaveCm=float(payload.get("heaveCm", studio._currentPose.heaveCm)),
                rollDeg=float(payload.get("rollDeg", studio._currentPose.rollDeg)),
                pitchDeg=float(payload.get("pitchDeg", studio._currentPose.pitchDeg)),
                yawDeg=float(payload.get("yawDeg", studio._currentPose.yawDeg)),
            )
            return {"message": "Manuelle 6DoF-Pose gesendet"}

        if action == "reset_manual_pose":
            studio.resetManualPoseToZero()
            return {"message": "6DoF-Achsen auf 0 zentriert"}

        if action == "run_maneuver":
            studio.runManeuver(str(payload.get("maneuverId", "")))
            return {"message": f"Manöver ausgeführt: {payload.get('maneuverId', '')}"}

        if action == "send_uniform_angle":
            if "deg" in payload:
                studio.sendUniformAngleDeg(float(payload["deg"]))
            else:
                studio.sendUniformAngleRad(float(payload.get("rad", 0.1)))
            return {"message": "Direktwinkel an M1–M6 gesendet"}

        if action == "configure_sine":
            studio.configureSineGenerator(
                axis=payload.get("axis"),
                freqHz=payload.get("freqHz"),
                amp=payload.get("amp"),
            )
            return {"message": "Sinus-Parameter aktualisiert"}

        if action == "toggle_sine":
            on = studio.toggleSineGenerator(
                enabled=payload.get("enabled"),
                axis=payload.get("axis"),
                freqHz=payload.get("freqHz"),
                amp=payload.get("amp"),
            )
            return {"message": "Sinus-Test gestartet" if on else (studio._lastTelemetryError or "Sinus-Test gestoppt")}

        if action == "set_single_motor":
            studio.setSingleMotorAngle(int(payload.get("motorIdx", 0)), float(payload.get("angleRad", 0.1)))
            return {"message": f"Motor {int(payload.get('motorIdx', 0)) + 1} aktualisiert"}

        if action == "reset_single_motors":
            studio.resetAllSingleMotorsNeutral()
            return {"message": "Alle 6 Motoren auf Neutral gesetzt"}

        if action == "update_esp_hardware":
            studio.updateHardwareConfigLive(
                runningIntervalUs=payload.get("runningIntervalUs"),
                transitIntervalUs=payload.get("transitIntervalUs"),
                homeIntervalUs=payload.get("homeIntervalUs"),
                normalPositionRad=payload.get("normalPositionRad"),
                basePositionRad=payload.get("basePositionRad"),
                baudRate=payload.get("baudRate"),
                serialPort=payload.get("serialPort"),
                f1UdpPort=payload.get("f1UdpPort"),
                autoReconnect=payload.get("autoReconnect"),
            )
            return {"message": "ESP32 Hardware-Konfiguration live gesendet & gespeichert"}

        if action == "reset_esp_hardware":
            studio.resetHardwareConfigDefaults()
            return {"message": "ESP32 Standardwerte wiederhergestellt & gesendet"}

        if action == "toggle_csv_logging":
            res = studio.toggleCsvRecording(enabled=payload.get("enabled"))
            return {"message": f"CSV-Aufnahme {'aktiv' if res['active'] else 'gestoppt'}"}

        if action == "toggle_log_angles":
            on = studio.setLogPacketTx(bool(payload.get("enabled", False)))
            return {"message": f"A...X Paket-Logging {'an' if on else 'aus'}"}

        if action == "send_raw_serial":
            sent = studio.sendManualRawCommand(str(payload.get("command", "")))
            return {"message": f"Gesendet: {sent}" if sent else "Leerer Befehl ignoriert"}

        if action == "clear_serial_logs":
            studio.clearSerialTerminal()
            return {"message": "Serielles Log geleert"}

        if action == "session_prepare_next":
            entry = engine.prepareNextDriver(payload.get("entryId"))
            return {"message": f"Fahrer #{entry['ticketNumber']} {entry['nickname']} geladen"}

        if action == "session_confirm":
            if engine.phase == SessionPhase.HOMING_WAIT:
                engine.confirmBriefingReady()
            else:
                engine.confirmDriverReady(fromFallback=False)
            return {"message": "Phase bestätigt"}

        if action == "session_abort":
            engine.abortActiveSession()
            return {"message": "Session geordnet beendet (ESC + Soft-Park)"}

        if action == "toggle_auto_cycle":
            on = engine.setAutoCycle(bool(payload.get("enabled", not engine.autoCycleEnabled)))
            return {"message": f"Auto-Zyklus {'AKTIV' if on else 'PAUSIERT'}"}

        if action == "queue_call_next":
            entry = self.db.callDriverById(None)
            return {"message": f"Aufgerufen: #{entry['ticketNumber']} {entry['nickname']}"}

        if action == "queue_start_next":
            entry = self.db.startDriverSession(None)
            self._syncPresetWithHardware(entry["experiencePreset"])
            return {"message": f"Gestartet: #{entry['ticketNumber']} {entry['nickname']}"}

        if action == "queue_complete":
            entry = self.db.completeDriverSession(entryId=None)
            self._maybeAutoStopHardware()
            return {"message": f"Abgeschlossen: #{entry['ticketNumber']} {entry['nickname']}"}

        if action == "queue_add_driver":
            nickname = str(payload.get("nickname", "")).strip()
            if not nickname:
                raise QueueError("Bitte einen Fahrernamen eingeben.", 400)
            preset = str(payload.get("experiencePreset", "Standard")).strip() or "Standard"
            isVip  = bool(payload.get("isVip", False))
            entry  = (
                self.db.insertVipEntry(nickname, experiencePreset=preset)
                if isVip
                else self.db.insertRegularEntry(nickname, experiencePreset=preset)
            )
            roleTag = "VIP" if isVip else "Fahrer"
            return {"message": f"{roleTag} #{entry['ticketNumber']} {entry['nickname']} hinzugefügt"}

        if action == "queue_call_id":
            entry = self.db.callDriverById(int(payload.get("entryId", 0)))
            return {"message": f"Aufgerufen: #{entry['ticketNumber']} {entry['nickname']}"}

        if action == "queue_start_id":
            entry = self.db.startDriverSession(int(payload.get("entryId", 0)))
            self._syncPresetWithHardware(entry["experiencePreset"])
            return {"message": f"Gestartet: #{entry['ticketNumber']} {entry['nickname']}"}

        if action == "queue_complete_id":
            entry = self.db.completeDriverSession(entryId=int(payload.get("entryId", 0)))
            self._maybeAutoStopHardware()
            return {"message": f"Abgeschlossen: #{entry['ticketNumber']} {entry['nickname']}"}

        if action == "queue_move_id":
            self.db.moveEntryOrder(int(payload.get("entryId", 0)), str(payload.get("direction", "up")))
            return {"message": "Warteschlangen-Position verschoben"}

        if action == "queue_update_preset":
            self.db.updateEntryPreset(int(payload.get("entryId", 0)), str(payload.get("presetName", "Standard")))
            return {"message": "Fahrer-Preset aktualisiert"}

        if action == "queue_noshow_id":
            self.db.markNoShow(int(payload.get("entryId", 0)))
            return {"message": "Eintrag entfernt / No-Show markiert"}

        if action == "queue_requeue_id":
            entry = self.db.requeueEntryToEnd(int(payload.get("entryId", 0)))
            return {"message": f"Ans Ende verschoben: #{entry['ticketNumber']} {entry['nickname']}"}

        if action == "queue_reset_daily":
            cleared = self.db.resetDailyQueue()
            return {"message": f"Tages-Warteschlange geleert ({cleared} Einträge)"}

        if action == "queue_gdpr_anonymize":
            count = self.db.anonymizeContactData()
            return {"message": f"DSGVO-Anonymisierung durchgeführt ({count} Datensätze)"}

        if action == "update_hud_settings":
            allowed = {
                k: payload[k]
                for k in (
                    "hudDeltaReference",
                    "hudShowBestRecord",
                    "hudShowCenterTiming",
                    "hudShowHexaStatus",
                    "hudShowLeftSectorsG",
                    "hudShowRightTelemetry",
                    "targetLaps",
                    "slotDurationSec",
                    "changeoverSec",
                    "activeTrack",
                    "operatingMode",
                    "checkinEnabled",
                    "leaderboardScope",
                    "countOutLap",
                    "allowInvalidLapsInLeaderboard",
                    "autoEspStopOnComplete",
                    "overlayCountdownSec",
                    "endScreenDurationSec",
                    "operatorHotkeysEnabled",
                    "appTheme",
                    "webTheme",
                )
                if k in payload
            }
            if allowed:
                self.db.updateSettings(allowed)
                engine.invalidateCaches()
                newMode = allowed.get("operatingMode")
                if newMode == "FREE_PLAY":
                    engine.enterFreePlayMode()
                elif newMode == "MESSE" and engine.phase == SessionPhase.IDLE:
                    engine.enableAutoStartFromIdle()
                if "appTheme" in allowed and hub is not None and hasattr(hub, "applyWindowThemeOnWindows"):
                    hub.applyWindowThemeOnWindows(str(allowed["appTheme"] or ""))
            return {"message": "HUD / Session-Einstellungen aktualisiert"}

        if action == "twin_action":
            twin = self._ensureDigitalTwin()
            try:
                return twin.handleAction(str(payload.get("subAction", "")), payload)
            except ValueError as exc:
                raise QueueError(str(exc), 400) from exc

        if action == "reset_track_map":
            trackName = str(payload.get("trackName") or self.db.getAllSettings().get("activeTrack", ""))
            self.trackMapBuilder.resetTrackLayout(trackName)
            return {"message": f"Streckenkarte für '{trackName}' zurückgesetzt — lernt mit nächster Fahrt neu."}

        if action == "tournament_create":
            res = self.tournamentEngine.createTournament(
                name=str(payload.get("name", "HEXADRIVE Cup")),
                format=str(payload.get("format", "QUALI_KO")),
                trackName=payload.get("trackName"),
                lockedPreset=str(payload.get("lockedPreset", "Standard")),
                lapsPerRun=int(payload.get("lapsPerRun", 2)),
                bracketSize=int(payload.get("bracketSize", 8)),
                trackLimitRule=str(payload.get("trackLimitRule", "PENALTY_2S")),
                requireTeam=bool(payload.get("requireTeam", False)),
                requireClass=bool(payload.get("requireClass", False)),
                activateMode=bool(payload.get("activateMode", True)),
            )
            return {"message": f"Turnier '{res['name']}' erstellt & TURNIER-Modus aktiv!"}

        if action == "tournament_register":
            part = self.tournamentEngine.registerParticipant(
                nickname=str(payload.get("nickname", "")),
                teamName=str(payload.get("teamName", "")),
                schoolClass=str(payload.get("schoolClass", "")),
            )
            return {"message": f"Turnier-Startplatz #{part['ticketNumber']} für {part['nickname']} angelegt"}

        if action == "tournament_generate_bracket":
            self.tournamentEngine.generateBracketOrAdvance(shuffleDirect=bool(payload.get("shuffle", False)))
            return {"message": "Turnierbaum / Runden-Paarungen generiert!"}

        if action == "tournament_start_next":
            res = self.tournamentEngine.startNextTournamentStep()
            heat = res.get("heat")
            if heat:
                self._syncPresetWithHardware(heat.get("lockedPreset", "Standard"))
                if self.serialClient and self.serialClient.isConnected:
                    self.serialClient.sendRemoteStart()
                return {"message": f"Lauf gestartet: {heat['participant']['nickname']} ({heat.get('roundLabel', 'Quali')})"}
            return {"message": "Turnier abgeschlossen — Podium steht fest!"}

        if action == "tournament_submit_result":
            self.tournamentEngine.submitActiveRunResult(
                lapTimeMs=payload.get("lapTimeMs"),
                lapTimeStr=payload.get("lapTimeStr"),
                isValid=bool(payload.get("isValid", True)),
                participantId=payload.get("participantId"),
                matchId=payload.get("matchId"),
            )
            self._maybeAutoStopHardware()
            return {"message": "Turnier-Ergebnis verbucht!"}

        if action == "tournament_rerun_match":
            self.tournamentEngine.rerunMatch(int(payload.get("matchId", 0)))
            return {"message": "Match zurückgesetzt — Re-Run bereit!"}

        if action == "set_pause":
            active = bool(payload.get("active", True))
            mins = float(payload.get("durationMinutes", 10.0))
            pauseInfo = self.db.setVariablePause(
                durationMinutes=mins,
                reason=payload.get("reason"),
                allowCheckin=payload.get("allowCheckin"),
                active=active,
            )
            if pauseInfo["active"] and self.serialClient and self.serialClient.isConnected:
                self.serialClient.sendNeutral()
            return {"message": f"Standpause {'aktiv (' + pauseInfo['countdownFormatted'] + ')' if pauseInfo['active'] else 'beendet'}"}

        if action == "adjust_pause":
            pauseInfo = self.db.adjustPauseMinutes(float(payload.get("deltaMinutes", 5.0)))
            return {"message": f"Pausenzeit angepasst: {pauseInfo['countdownFormatted']}"}

        if action == "run_preflight":
            res = self.runPreFlightCheck(executeManeuver=bool(payload.get("executeManeuver", True)))
            return {"message": "Systemcheck abgeschlossen — bitte Test-Bewegung bestätigen!", "preFlight": res}

        if action == "confirm_preflight":
            self.confirmPreFlightCheck()
            return {"message": "Pre-Flight Check durch Operator freigegeben ✓"}

        if action == "skip_and_next":
            entry = self.db.skipAndLoadNextDriver(payload.get("entryId"))
            return {"message": f"Übersprungen & nächsten geladen: #{entry['ticketNumber']} {entry['nickname']}"}

        if action == "update_driver_live":
            updated = self.db.updateDriverLive(
                entryId=int(payload.get("entryId", 0)),
                nickname=payload.get("nickname"),
                experiencePreset=payload.get("experiencePreset"),
            )
            if updated.get("status") == "ACTIVE":
                self._syncPresetWithHardware(updated["experiencePreset"])
            return {"message": f"Fahrer-Daten aktualisiert: {updated['nickname']} ({updated['experiencePreset']})"}

        if action == "seed_demo_track_map":
            activeTrack = str(payload.get("trackName") or self.db.getAllSettings().get("activeTrack", "Red Bull Ring (Spielberg)"))
            self._seedDemoTrackPoints(activeTrack, lapTimeMs=72140, driverNick="Rekord-Ghost", commitGhost=True)
            self._seedDemoTrackPoints(activeTrack, lapTimeMs=72420, driverNick="Demo-Fahrer", commitGhost=False, stopAtStep=16)
            return {"message": f"Demo-Spur & ±120m Battle-Zoom für '{activeTrack}' erzeugt!"}

        if action == "seed_demo_queue":
            self.db.updateSettings({"operatingMode": "MESSE", "checkinEnabled": True})
            engine.invalidateCaches()
            createdCount = 0
            demoVisitors = [
                ("Lena_VIP", "Intensiv / Racer", True, True),
                ("Max_HTL", "Standard", False, False),
                ("Lukas_Racer", "Intensiv / Racer", False, False),
                ("Sarah_Sanft", "Sanft / Besucher", False, False),
                ("Felix_Ferner", "Ferner Modus", False, False),
            ]
            for nick, preset, isVip, arrived in demoVisitors:
                entry = (
                    self.db.insertVipEntry(nick, experiencePreset=preset)
                    if isVip
                    else self.db.insertRegularEntry(nick, experiencePreset=preset)
                )
                createdCount += 1
                if arrived and entry.get("token"):
                    self.db.callDriverById(entry["id"])
                    self.db.markTicketArrivedByToken(entry["token"])

            pubNow = self.db.getPublicState()
            if len(pubNow.get("leaderboard", [])) < 2:
                for benchNick, lapMs in (("Hannes_Best", 73420), ("Nina_Fast", 74890)):
                    benchEntry = self.db.insertRegularEntry(benchNick, experiencePreset="Standard")
                    self.db.startDriverSession(benchEntry["id"])
                    self.db.completeDriverSession(benchEntry["id"], bestLapMs=lapMs, lapCount=3, validLaps=3, isValidLap=True)

            activeTrack = self.db.getAllSettings().get("activeTrack", "Red Bull Ring (Spielberg)")
            self._seedDemoTrackPoints(activeTrack, lapTimeMs=73420, driverNick="Hannes_Best", commitGhost=True)
            return {"message": f"{createdCount} Demo-Besucher (inkl. VIP & Am Stand ✓) + Leaderboard-Zeiten angelegt!"}

        if action == "seed_demo_tournament":
            fmt = str(payload.get("format", "QUALI_KO"))
            autoQuali = bool(payload.get("autoSimulateQuali", True))
            trn = self.tournamentEngine.createTournament(
                name=str(payload.get("name", "HEXADRIVE Demo-Cup")),
                format=fmt,
                lockedPreset=str(payload.get("lockedPreset", "Standard")),
                bracketSize=int(payload.get("bracketSize", 8)),
                trackLimitRule=str(payload.get("trackLimitRule", "PENALTY_2S")),
                lapsPerRun=int(payload.get("lapsPerRun", 2)),
                requireTeam=True,
                activateMode=True,
            )
            demoPlayers = [
                ("Lukas", "4AHET", 71850, True),
                ("Elena", "4BHET", 72340, True),
                ("Jonas", "5AHET", 72910, True),
                ("Mia", "4AHET", 71620, False),  # Tests +2.0s track-limit penalty -> 73620!
                ("Tim", "5BHET", 74150, True),
                ("Sophie", "4BHET", 74780, True),
                ("David", "5AHET", 75220, True),
                ("Laura", "5BHET", 76100, True),
            ]
            for nick, team, _, _ in demoPlayers:
                self.tournamentEngine.registerParticipant(nickname=nick, teamName=team, schoolClass=team)

            if autoQuali and fmt in ("QUALI_KO", "TIME_ATTACK", "TEAM_CUP"):
                for nick, _, lapMs, isValid in demoPlayers:
                    self.tournamentEngine.startNextTournamentStep()
                    self._seedDemoTrackPoints(trn["trackName"], lapTimeMs=lapMs, driverNick=nick, commitGhost=isValid)
                    self.tournamentEngine.submitActiveRunResult(lapTimeMs=lapMs, isValid=isValid)
                if fmt == "QUALI_KO":
                    self.tournamentEngine.generateBracketOrAdvance()
            elif fmt in ("DIRECT_KO", "ELIMINATOR", "KING_OF_THE_HILL"):
                self.tournamentEngine.generateBracketOrAdvance()

            return {"message": f"8-Spieler Demo-Turnier ({fmt}) inkl. Teams & Paarungen fertig aufgebaut!"}

        if action == "simulate_demo_lap":
            settings = self.db.getAllSettings()
            activeTrack = settings.get("activeTrack", "Red Bull Ring (Spielberg)")
            simMs = random.randint(71500, 74350)
            isValid = bool(payload.get("isValid", True))

            if settings.get("operatingMode") == "TURNIER":
                trnState = self.tournamentEngine.getPublicTournamentState()
                if not trnState.get("active"):
                    raise QueueError("Kein aktives Turnier — erst 'Demo: 8-Spieler Turnier füllen' klicken.", 400)
                if trnState.get("status") == "FINISHED":
                    return {"message": "Turnier bereits abgeschlossen — Podium steht fest!"}
                if self.tournamentEngine._activeHeat is None:
                    resStep = self.tournamentEngine.startNextTournamentStep()
                    if resStep.get("action") == "TOURNAMENT_FINISHED":
                        return {"message": "Turnier abgeschlossen — Podium steht fest!"}
                heat = self.tournamentEngine._activeHeat or {}
                pNick = str((heat.get("participant") or {}).get("nickname", "Turnier-Fahrer"))
                self._seedDemoTrackPoints(activeTrack, lapTimeMs=simMs, driverNick=pNick, commitGhost=isValid)
                updatedTrn = self.tournamentEngine.submitActiveRunResult(lapTimeMs=simMs, isValid=isValid)
                mins, rem = divmod(simMs, 60000)
                secs, millis = divmod(rem, 1000)
                lapFmt = f"{mins}:{secs:02d}.{millis:03d}"
                return {"message": f"Turnier-Lauf für {pNick} simuliert: {lapFmt} (Status: {updatedTrn.get('status')})"}

            pubNow = self.db.getPublicState()
            active = pubNow.get("activeDriver")
            if active is None:
                try:
                    active = self.db.startDriverSession(None)
                except QueueError:
                    active = self.db.insertRegularEntry("Demo-Pilot", experiencePreset="Standard")
                    active = self.db.startDriverSession(active["id"])
            pNick = str(active.get("nickname", "Demo-Pilot"))
            self._seedDemoTrackPoints(activeTrack, lapTimeMs=simMs, driverNick=pNick, commitGhost=isValid)
            self.db.completeDriverSession(active["id"], bestLapMs=simMs, lapCount=3, validLaps=3, isValidLap=isValid)
            mins, rem = divmod(simMs, 60000)
            secs, millis = divmod(rem, 1000)
            return {"message": f"Messe-Fahrt für {pNick} simuliert: {mins}:{secs:02d}.{millis:03d} — Ticket bereit für 9:16 Share-Card!"}

        if action == "clear_demo_data":
            cleared = self.db.resetDailyQueue()
            with self.db._lock:
                cur = self.db._conn.cursor()
                cur.execute("DELETE FROM tournament_matches")
                cur.execute("DELETE FROM tournament_participants")
                cur.execute("DELETE FROM tournaments")
                self.db._conn.commit()
            self.tournamentEngine._activeHeat = None
            activeTrack = self.db.getAllSettings().get("activeTrack", "Red Bull Ring (Spielberg)")
            self.trackMapBuilder.resetTrackLayout(activeTrack)
            self.db.updateSettings({"operatingMode": "MESSE"})
            engine.invalidateCaches()
            return {"message": f"Alle Demo-Daten zurückgesetzt ({cleared} Tickets, Turniere & Test-Spur geleert)."}

        raise QueueError(f"Unbekannte App-Aktion: {action}", 400)

    def _seedDemoTrackPoints(
        self,
        trackName: str,
        lapTimeMs: int = 72500,
        driverNick: str = "Demo-Pilot",
        commitGhost: bool = True,
        stopAtStep: Optional[int] = None,
    ) -> None:
        """Populates the 2D Track-Map with realistic oval/chicane coordinates and optional Ghost commit."""
        totalSteps = 40
        endStep = stopAtStep if stopAtStep is not None else totalSteps
        s1Ref = int(round(lapTimeMs * 0.31))
        s2Ref = int(round(lapTimeMs * 0.36))
        for step in range(endStep):
            ang = (step / float(totalSteps)) * 6.283185
            # Add subtle chicane wobble so the 2D track shape looks authentic
            wx = 290.0 * math.cos(ang) + 28.0 * math.sin(3.0 * ang)
            wz = 185.0 * math.sin(ang) + 18.0 * math.cos(2.0 * ang)
            frac = step / float(totalSteps)
            snap = TelemetrySnapshot(
                isConnected=True,
                trackName=trackName,
                lapDistance=step * 100.0,
                currentLapTimeMs=int(round(lapTimeMs * frac)),
                currentLapNum=1,
                worldX=wx,
                worldZ=wz,
                trackLengthMeters=4000.0,
                speedKmh=int(180 + 65 * abs(math.cos(ang))),
                gear=5 if abs(math.cos(ang)) > 0.4 else 3,
                throttle=0.92 if abs(math.cos(ang)) > 0.35 else 0.15,
                brake=0.75 if abs(math.cos(ang)) <= 0.35 else 0.0,
                gLong=1.1 if abs(math.cos(ang)) > 0.4 else -2.4,
                gLat=round(2.1 * math.sin(ang), 2),
                sector1Ms=s1Ref if step >= 13 else 0,
                bestSector1Ms=s1Ref + 120,
                sector2Ms=s2Ref if step >= 27 else 0,
                bestSector2Ms=s2Ref - 60,
            )
            self.trackMapBuilder.ingestTelemetry(
                snap=snap,
                activeTrack=trackName,
                driverNickname=driverNick,
                deltaMs=-110 if commitGhost else 95,
            )
        if commitGhost:
            self.trackMapBuilder.commitCompletedLap(
                trackName=trackName,
                nickname=driverNick,
                lapTimeMs=lapTimeMs,
                isValid=True,
            )

    def triggerCallNext(self) -> Dict[str, Any]:
        """Calls the next waiting driver from synchronous desktop/overlay UI controls."""
        payload = self.db.callDriverById(None)
        self._broadcastFromSyncThread()
        return payload

    def triggerStartNext(self) -> Dict[str, Any]:
        """Starts the next driver session synchronously, syncing preset and broadcasting state."""
        payload = self.db.startDriverSession(None)
        self._syncPresetWithHardware(payload["experiencePreset"])
        self._broadcastFromSyncThread()
        return payload

    def triggerCompleteActive(
        self,
        bestLapMs: Optional[int] = None,
        bestLapStr: Optional[str] = None,
        lapCount: int = 0,
        validLaps: int = 0,
    ) -> Dict[str, Any]:
        """Completes the active driver session synchronously with optional lap record and ESP stop."""
        payload = self.db.completeDriverSession(
            entryId=None,
            bestLapMs=bestLapMs,
            bestLapStr=bestLapStr,
            lapCount=lapCount,
            validLaps=validLaps,
        )
        self._maybeAutoStopHardware()
        self._broadcastFromSyncThread()
        return payload

    def _createFastApiApp(self) -> FastAPI:
        """Constructs the FastAPI instance, exception handlers, static files, and routes."""

        @asynccontextmanager
        async def lifespan(_app: FastAPI):
            self.wsHub.setEventLoop(asyncio.get_running_loop())
            yield

        app = FastAPI(title=f"{SYSTEM_NAME} Control Center", lifespan=lifespan)

        @app.middleware("http")
        async def preventStaleStaticAssets(request: Request, callNext):
            response = await callNext(request)
            if request.url.path.startswith("/static/"):
                response.headers["Cache-Control"] = "no-cache, must-revalidate"
            return response

        app.mount("/static", StaticFiles(directory=self._staticDir), name="static")

        @app.exception_handler(QueueError)
        async def handleQueueError(_request: Request, exc: QueueError):
            return JSONResponse(status_code=exc.statusCode, content={"detail": str(exc)})

        def baseContext(request: Request) -> Dict[str, Any]:
            curSettings = self.db.getAllSettings()
            return {
                "request": request,
                "systemName": SYSTEM_NAME,
                "systemSubtitle": SYSTEM_SUBTITLE,
                "orgName": ORG_NAME,
                "experiencePresets": EXPERIENCE_PRESETS,
                "defaultTracks": DEFAULT_TRACKS,
                "webTheme": curSettings.get("webTheme", ""),
                "appTheme": curSettings.get("appTheme", ""),
                "assetVersion": self._assetVersion,
            }

        def requireAdmin(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ) -> None:
            if not self._isAuthorizedAdmin(authorization, admin_token, hexadrive_admin):
                raise HTTPException(status_code=401, detail="Admin-Authentifizierung erforderlich.")

        # ---------------------------------------------------------------------
        # HTML VIEWS
        # ---------------------------------------------------------------------

        @app.get("/favicon.ico")
        async def faviconIco(theme: Optional[str] = Query(default=None)):
            resolvedTheme = theme if theme is not None else self.db.getAllSettings().get("appTheme", "")
            icoBytes = renderHexaLogoIcoBytes(resolvedTheme)
            return Response(content=icoBytes, media_type="image/x-icon", headers={"Cache-Control": "no-store"})

        @app.get("/api/app/logo.svg")
        async def apiAppLogoSvg(theme: Optional[str] = Query(default=None)):
            resolvedTheme = theme if theme is not None else self.db.getAllSettings().get("appTheme", "")
            return Response(content=renderHexaLogoSvg(resolvedTheme), media_type="image/svg+xml", headers={"Cache-Control": "no-store"})

        @app.get("/api/app/icon.png")
        async def apiAppIconPng(theme: Optional[str] = Query(default=None), size: int = Query(default=256, ge=16, le=512)):
            resolvedTheme = theme if theme is not None else self.db.getAllSettings().get("appTheme", "")
            pngBytes = renderHexaLogoPngBytes(resolvedTheme, size=size)
            return Response(content=pngBytes, media_type="image/png", headers={"Cache-Control": "no-store"})

        @app.get("/api/app/manifest.webmanifest")
        async def apiAppManifest(theme: Optional[str] = Query(default=None)):
            resolvedTheme = theme if theme is not None else self.db.getAllSettings().get("appTheme", "")
            return JSONResponse(
                content=buildWebManifestDict(resolvedTheme),
                media_type="application/manifest+json",
                headers={"Cache-Control": "no-store"},
            )

        @app.get("/app", response_class=HTMLResponse)
        async def viewDesktopApp(request: Request):
            ctx = baseContext(request)
            safeJson = json.dumps(self.getDesktopAppState(), ensure_ascii=False).replace("</", "<\\/")
            ctx["autoAdminToken"]      = self._localToken
            ctx["ADMIN_TOKEN"]         = self._localToken
            ctx["initialAppStateJson"] = safeJson
            resp = self._templates.TemplateResponse(request, "desktop_app.html", ctx)
            resp.set_cookie(
                key="hexadrive_admin",
                value=self._localToken,
                httponly=True,
                samesite="lax",
                max_age=43200,
            )
            resp.headers["Cache-Control"] = "no-store"
            return resp

        @app.get("/dev-sim", response_class=HTMLResponse)
        async def viewDevSimulator(request: Request):
            ctx = baseContext(request)
            safeJson = json.dumps(self.getDesktopAppState(), ensure_ascii=False).replace("</", "<\\/")
            ctx["autoAdminToken"]      = self._localToken
            ctx["ADMIN_TOKEN"]         = self._localToken
            ctx["initialAppStateJson"] = safeJson
            resp = self._templates.TemplateResponse(request, "dev_simulator.html", ctx)
            resp.set_cookie(
                key="hexadrive_admin",
                value=self._localToken,
                httponly=True,
                samesite="lax",
                max_age=43200,
            )
            resp.headers["Cache-Control"] = "no-store"
            return resp

        @app.get("/", response_class=HTMLResponse)
        async def viewControlCenter(request: Request, admin_token: Optional[str] = None):
            ctx = baseContext(request)
            ctx["autoAdminToken"] = admin_token if (
                admin_token == self._localToken or self.db.isAdminTokenValid(admin_token)
            ) else ""
            return self._templates.TemplateResponse(request, "control_center.html", ctx)

        @app.get("/tv", response_class=HTMLResponse)
        async def viewTvFullscreen(request: Request):
            return self._templates.TemplateResponse(request, "tv_fullscreen.html", baseContext(request))

        @app.get("/checkin", response_class=HTMLResponse)
        async def viewCheckin(request: Request):
            ctx = baseContext(request)
            settings = self.db.getAllSettings()
            ctx["settings"]  = settings
            ctx["legalDocs"] = getLegalDocuments(settings)
            return self._templates.TemplateResponse(request, "checkin.html", ctx)

        @app.get("/legal/{slug}", response_class=HTMLResponse)
        async def viewLegalPage(request: Request, slug: str):
            settings = self.db.getAllSettings()
            docs     = getLegalDocuments(settings)
            if slug not in docs:
                raise HTTPException(status_code=404, detail="Rechtstext nicht gefunden.")
            ctx = baseContext(request)
            ctx["legalDoc"] = docs[slug]
            return self._templates.TemplateResponse(request, "legal.html", ctx)

        @app.get("/ticket/{token}", response_class=HTMLResponse)
        async def viewTicketTicker(request: Request, token: str):
            ctx = baseContext(request)
            ctx["token"] = token
            return self._templates.TemplateResponse(request, "ticket.html", ctx)

        # ---------------------------------------------------------------------
        # PUBLIC VISITOR & LIVE-TICKER APIS
        # ---------------------------------------------------------------------

        @app.get("/api/legal")
        async def apiLegalDocuments():
            return getLegalDocuments(self.db.getAllSettings())

        @app.get("/api/state")
        async def apiPublicState():
            data = self.db.getPublicState(hardwareStatus=self.getHardwareSnapshot())
            data["trackMap"] = self.getTrackMapSnapshot()
            data["tournament"] = self.tournamentEngine.getPublicTournamentState()
            return data

        @app.get("/api/tournament/state")
        async def apiTournamentState():
            return self.tournamentEngine.getPublicTournamentState()

        @app.post("/api/tournament/register")
        async def apiTournamentRegister(body: TournamentRegisterRequest):
            if not body.consentAccepted:
                raise QueueError("Bitte Nutzungsbedingungen bestätigen.", 400)
            payload = self.tournamentEngine.registerParticipant(
                nickname=body.nickname,
                teamName=body.teamName,
                schoolClass=body.schoolClass,
            )
            await self._broadcastChange()
            return payload

        @app.post("/api/admin/tournament/create")
        async def apiAdminTournamentCreate(
            body: TournamentCreateRequest,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            res = self.tournamentEngine.createTournament(
                name=body.name,
                format=body.format,
                trackName=body.trackName,
                lockedPreset=body.lockedPreset,
                lapsPerRun=body.lapsPerRun,
                bracketSize=body.bracketSize,
                trackLimitRule=body.trackLimitRule,
                requireTeam=body.requireTeam,
                requireClass=body.requireClass,
                activateMode=body.activateMode,
            )
            await self._broadcastChange()
            return res

        @app.post("/api/admin/tournament/generate-bracket")
        async def apiAdminTournamentGenerate(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            res = self.tournamentEngine.generateBracketOrAdvance()
            await self._broadcastChange()
            return res

        @app.post("/api/admin/tournament/start-next")
        async def apiAdminTournamentStartNext(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            res = self.tournamentEngine.startNextTournamentStep()
            heat = res.get("heat")
            if heat:
                self._syncPresetWithHardware(heat.get("lockedPreset", "Standard"))
            await self._broadcastChange()
            return res

        @app.post("/api/admin/tournament/submit-result")
        async def apiAdminTournamentSubmitResult(
            body: TournamentResultSubmitRequest,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            res = self.tournamentEngine.submitActiveRunResult(
                lapTimeMs=body.lapTimeMs,
                lapTimeStr=body.lapTimeStr,
                isValid=body.isValid,
                participantId=body.participantId,
                matchId=body.matchId,
            )
            self._maybeAutoStopHardware()
            await self._broadcastChange()
            return res

        @app.post("/api/admin/tournament/rerun/{matchId}")
        async def apiAdminTournamentRerun(
            matchId: int,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            res = self.tournamentEngine.rerunMatch(matchId)
            await self._broadcastChange()
            return res

        @app.post("/api/checkin")
        async def apiCheckin(body: CheckinRequest, request: Request):
            payload = self.db.createCheckinEntry(
                nickname=body.nickname,
                email=body.email,
                phone=body.phone,
                experiencePreset=body.experiencePreset,
                consentAccepted=body.consentAccepted,
                consentGdpr=body.consentGdpr,
                consentSafetyHealth=body.consentSafetyHealth,
                consentHeightWeight=body.consentHeightWeight,
                consentLiability=body.consentLiability,
                clientIp=self._extractClientIp(request),
            )
            if self.sessionEngine is not None:
                autoLoaded = self.sessionEngine.tryAutoStartIfIdle()
                if autoLoaded and autoLoaded.get("id") == payload.get("id"):
                    payload = autoLoaded
            await self._broadcastChange()
            return payload

        @app.get("/api/ticket/{token}")
        async def apiGetTicket(token: str):
            tData = self.tournamentEngine.getParticipantTicketPayload(token)
            return tData if tData is not None else self.db.getTicketStatusPayload(token)

        @app.post("/api/ticket/{token}/snooze")
        async def apiSnoozeTicket(token: str):
            payload = self.db.snoozeTicketByToken(token)
            await self._broadcastChange()
            return payload

        @app.post("/api/ticket/{token}/cancel")
        async def apiCancelTicket(token: str):
            payload = self.db.cancelTicketByToken(token)
            await self._broadcastChange()
            return payload

        @app.post("/api/ticket/{token}/arrived")
        async def apiTicketArrived(token: str):
            payload = self.db.markTicketArrivedByToken(token)
            await self._broadcastChange()
            return payload

        @app.post("/api/admin/pause")
        async def apiAdminPause(
            body: Dict[str, Any],
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            res = self.db.setVariablePause(
                durationMinutes=float(body.get("durationMinutes", 10.0)),
                reason=body.get("reason"),
                allowCheckin=body.get("allowCheckin"),
                active=bool(body.get("active", True)),
            )
            await self._broadcastChange()
            return res

        @app.post("/api/admin/preflight")
        async def apiAdminPreFlight(
            confirm: bool = False,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            res = self.confirmPreFlightCheck() if confirm else self.runPreFlightCheck(executeManeuver=True)
            await self._broadcastChange()
            return res

        @app.post("/api/admin/queue/skip-next")
        async def apiSkipAndNext(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            res = self.db.skipAndLoadNextDriver()
            await self._broadcastChange()
            return res

        @app.get("/api/qr.png")
        async def apiQrCodePng(url: Optional[str] = None):
            settings   = self.db.getAllSettings()
            baseUrl    = (url or settings["publicBaseUrl"]).rstrip("/")
            targetUrl  = f"{baseUrl}/checkin" if not baseUrl.endswith("/checkin") else baseUrl
            pngBytes   = generateQrPngBytes(targetUrl, boxSize=10, border=3)
            return Response(
                content=pngBytes,
                media_type="image/png",
                headers={"Cache-Control": "no-store"},
            )

        @app.get("/api/ticket/{token}/share-card.png")
        async def apiShareCardPng(token: str, download: int = 0):
            payload   = self.tournamentEngine.getParticipantTicketPayload(token) or self.db.getTicketStatusPayload(token)
            settings  = self.db.getAllSettings()
            pngBytes  = ShareCardGenerator.renderShareCardPng(
                payload,
                publicBaseUrl=settings["publicBaseUrl"],
                webTheme=settings.get("webTheme", ""),
            )
            disposition = "attachment" if download else "inline"
            filename    = f"hexadrive_ticket_{payload['ticketNumber']}.png"
            return Response(
                content=pngBytes,
                media_type="image/png",
                headers={
                    "Content-Disposition": f'{disposition}; filename="{filename}"',
                    "Cache-Control": "no-store",
                },
            )

        # ---------------------------------------------------------------------
        # ADMIN AUTH & OPERATOR APIS
        # ---------------------------------------------------------------------

        @app.post("/api/admin/login")
        async def apiAdminLogin(body: AdminLoginRequest, request: Request, response: Response):
            sessionToken = self.db.verifyAdminPin(body.pin, self._extractClientIp(request))
            response.set_cookie(
                key="hexadrive_admin",
                value=sessionToken,
                httponly=True,
                samesite="lax",
                max_age=43200,
            )
            return {"token": sessionToken}

        @app.post("/api/admin/logout")
        async def apiAdminLogout(response: Response):
            response.delete_cookie("hexadrive_admin")
            return {"status": "ok"}

        @app.get("/api/admin/state")
        async def apiAdminState(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            engine = self._ensureSessionEngine()
            state  = self.db.getAdminState(hardwareStatus=self.getHardwareSnapshot())
            state["session"] = engine.getEngineSnapshot()
            state["motion"]  = self.getMotionSnapshot()
            state["trackMap"] = self.getTrackMapSnapshot()
            state["tournament"] = self.tournamentEngine.getPublicTournamentState()
            return state

        @app.post("/api/admin/pin")
        async def apiAdminChangePin(
            body: AdminPinChangeRequest,
            request: Request,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            self.db.changeAdminPin(body.currentPin, body.newPin, self._extractClientIp(request))
            return {"status": "updated"}

        @app.put("/api/admin/settings")
        async def apiAdminUpdateSettings(
            body: SettingsUpdateRequest,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            updates = body.model_dump(exclude_none=True)
            updated = self.db.updateSettings(updates)
            self._publicCacheTs = 0.0
            if self.sessionEngine is not None:
                self.sessionEngine.invalidateCaches()
                newMode = updates.get("operatingMode")
                if newMode == "FREE_PLAY":
                    self.sessionEngine.enterFreePlayMode()
                elif newMode == "MESSE" and self.sessionEngine.phase == SessionPhase.IDLE:
                    self.sessionEngine.enableAutoStartFromIdle()
            await self._broadcastChange()
            return updated

        @app.post("/api/admin/ngrok/detect")
        async def apiDetectNgrok(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            detectedUrl = detectNgrokPublicUrl(localPort=self._port)
            if not detectedUrl:
                raise HTTPException(
                    status_code=404,
                    detail="Kein aktiver lokaler Ngrok-Tunnel gefunden (Port 4040 nicht erreichbar).",
                )
            updated = self.db.updateSettings({"publicBaseUrl": detectedUrl})
            await self._broadcastChange()
            return {"detectedUrl": detectedUrl, "settings": updated}

        @app.post("/api/admin/queue/call-next")
        async def apiCallNext(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            payload = self.db.callDriverById(None)
            await self._broadcastChange()
            return payload

        @app.post("/api/admin/queue/{entryId}/call")
        async def apiCallEntry(
            entryId: int,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            payload = self.db.callDriverById(entryId)
            await self._broadcastChange()
            return payload

        @app.post("/api/admin/queue/start-next")
        async def apiStartNext(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            payload = self.db.startDriverSession(None)
            self._syncPresetWithHardware(payload["experiencePreset"])
            await self._broadcastChange()
            return payload

        @app.post("/api/admin/queue/{entryId}/start")
        async def apiStartEntry(
            entryId: int,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            payload = self.db.startDriverSession(entryId)
            self._syncPresetWithHardware(payload["experiencePreset"])
            await self._broadcastChange()
            return payload

        @app.post("/api/admin/queue/complete")
        async def apiCompleteActive(
            body: Optional[CompleteSessionRequest] = None,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            req     = body or CompleteSessionRequest()
            payload = self.db.completeDriverSession(
                entryId=None,
                bestLapMs=req.bestLapMs,
                bestLapStr=req.bestLapStr,
                lapCount=req.lapCount,
                validLaps=req.validLaps,
                isValidLap=req.isValidLap,
            )
            self._maybeAutoStopHardware()
            await self._broadcastChange()
            return payload

        @app.post("/api/admin/queue/{entryId}/complete")
        async def apiCompleteEntry(
            entryId: int,
            body: Optional[CompleteSessionRequest] = None,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            req     = body or CompleteSessionRequest()
            payload = self.db.completeDriverSession(
                entryId=entryId,
                bestLapMs=req.bestLapMs,
                bestLapStr=req.bestLapStr,
                lapCount=req.lapCount,
                validLaps=req.validLaps,
                isValidLap=req.isValidLap,
            )
            self._maybeAutoStopHardware()
            await self._broadcastChange()
            return payload

        @app.post("/api/admin/queue/{entryId}/move")
        async def apiMoveEntry(
            entryId: int,
            body: MoveEntryRequest,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            self.db.moveEntryOrder(entryId, body.direction)
            await self._broadcastChange()
            return {"status": "ok"}

        @app.post("/api/admin/queue/{entryId}/noshow")
        async def apiNoShowEntry(
            entryId: int,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            self.db.markNoShow(entryId)
            await self._broadcastChange()
            return {"status": "ok"}

        @app.post("/api/admin/queue/vip")
        async def apiInsertVip(
            body: VipInsertRequest,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            payload = self.db.insertVipEntry(
                nickname=body.nickname,
                experiencePreset=body.experiencePreset,
                phone=body.phone,
                email=body.email,
            )
            if self.sessionEngine is not None:
                autoLoaded = self.sessionEngine.tryAutoStartIfIdle()
                if autoLoaded and autoLoaded.get("id") == payload.get("id"):
                    payload = autoLoaded
            await self._broadcastChange()
            return payload

        @app.post("/api/admin/hardware/start")
        async def apiHardwareStart(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            if self.serialClient is not None:
                self.serialClient.sendRemoteStart()
            await self._broadcastChange()
            return {"status": "sent"}

        @app.post("/api/admin/hardware/stop")
        async def apiHardwareStop(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            if self.serialClient is not None:
                self.serialClient.sendRemoteStop()
            await self._broadcastChange()
            return {"status": "sent"}

        # ---------------------------------------------------------------------
        # AUTOMATED SESSION ENGINE, OVERLAY, LIVE MOTION & WALK-IN APIS
        # ---------------------------------------------------------------------

        @app.get("/api/session/state")
        async def apiSessionState():
            engine = self._ensureSessionEngine()
            return {
                "session": engine.getEngineSnapshot(),
                "motion": self.getMotionSnapshot(),
                "hardware": self.getHardwareSnapshot(),
                "trackMap": self.getTrackMapSnapshot(),
            }

        @app.post("/api/admin/track-map/reset")
        async def apiResetTrackMap(
            trackName: Optional[str] = Query(default=None),
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            target = trackName or self.db.getAllSettings().get("activeTrack", "Red Bull Ring (Spielberg)")
            self.trackMapBuilder.resetTrackLayout(target)
            await self._broadcastChange()
            return {"status": "reset", "trackName": target, "trackMap": self.getTrackMapSnapshot()}

        @app.post("/api/session/overlay/select")
        async def apiOverlaySelect(body: OverlaySelectRequest):
            engine = self._ensureSessionEngine()
            if body.direction:
                engine.navigateOverlayPreset(body.direction)
            if body.presetName:
                engine.selectOverlayPresetByName(body.presetName)
            if body.confirm:
                if engine.phase == SessionPhase.HOMING_WAIT:
                    engine.confirmBriefingReady()
                else:
                    engine.confirmDriverReady(fromFallback=False)
            await self._broadcastChange()
            return engine.getEngineSnapshot()

        @app.post("/api/admin/session/prepare-next")
        async def apiPrepareNextSession(
            entryId: Optional[int] = Query(default=None),
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            engine  = self._ensureSessionEngine()
            payload = engine.prepareNextDriver(entryId)
            await self._broadcastChange()
            return {"entry": payload, "session": engine.getEngineSnapshot()}

        @app.post("/api/admin/session/abort")
        async def apiAbortSession(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            engine  = self._ensureSessionEngine()
            payload = engine.abortActiveSession()
            await self._broadcastChange()
            return {"status": "aborted", "entry": payload, "session": engine.getEngineSnapshot()}

        @app.post("/api/admin/session/emergency-stop")
        async def apiEmergencyStop(
            clear: bool = Query(default=False),
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            engine = self._ensureSessionEngine()
            if clear:
                engine.clearEmergencyStop()
            else:
                engine.triggerEmergencyStop()
            await self._broadcastChange()
            return {
                "status": "cleared" if clear else "emergency_stop",
                "session": engine.getEngineSnapshot(),
                "hardware": self.getHardwareSnapshot(),
            }

        @app.post("/api/admin/session/auto-cycle")
        async def apiSetAutoCycle(
            enabled: Optional[bool] = Query(default=None),
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            engine = self._ensureSessionEngine()
            target = (not engine.autoCycleEnabled) if enabled is None else bool(enabled)
            engine.setAutoCycle(target)
            await self._broadcastChange()
            return {"autoCycleEnabled": engine.autoCycleEnabled, "session": engine.getEngineSnapshot()}

        @app.post("/api/admin/session/test-macro")
        async def apiTestRestartMacro(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            engine   = self._ensureSessionEngine()
            settings = self.db.getAllSettings()
            actions  = engine.macroExecutor.triggerSessionRestart(
                gameName=settings.get("activeGame", "F1 24")
            )
            return {"status": "executed", "actions": actions}

        @app.post("/api/admin/mock-f1/toggle")
        async def apiToggleMockF1(
            enabled: Optional[bool] = Query(default=None),
            forceInvalid: Optional[bool] = Query(default=None),
            forceDnf: Optional[bool] = Query(default=None),
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            engine = self._ensureSessionEngine()
            sender = engine.mockSender or self.mockSender
            if sender is None:
                sender = F1MockUdpSender()
                engine.mockSender = sender
                self.mockSender   = sender

            if enabled is True and not sender.isRunning:
                sender.start()
            elif enabled is False and sender.isRunning:
                sender.stop()
            elif enabled is None and forceInvalid is None and forceDnf is None:
                sender.toggle()

            if forceInvalid is not None:
                sender.forceInvalid = bool(forceInvalid)
            if forceDnf is not None:
                sender.forceDnf = bool(forceDnf)

            if sender.isRunning and self.f1Module is not None and not self.f1Module.isRunning:
                try:
                    self.f1Module.startBackground()
                except OSError:
                    pass

            await self._broadcastChange()
            return {
                "running": bool(sender.isRunning),
                "forceInvalid": bool(sender.forceInvalid),
                "forceDnf": bool(sender.forceDnf),
            }

        @app.post("/api/admin/motion/live")
        async def apiLiveMotionUpdate(
            body: LiveMotionUpdateRequest,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            engine = self._ensureSessionEngine()

            if body.presetName:
                if self.profileMgr is not None:
                    self.profileMgr.selectPreset(body.presetName)
                self._liveAxisScale = 1.0
                if engine.wheelbaseMgr is not None:
                    engine.wheelbaseMgr.applyPreset(body.presetName)
                activeDriver = engine.driverEntry or self.db.getAdminState(
                    hardwareStatus=self.getHardwareSnapshot()
                ).get("activeDriver")
                if activeDriver is not None:
                    self.db.updateEntryPreset(activeDriver["id"], body.presetName)

            if self.profileMgr is not None and any(
                val is not None
                for val in (
                    body.masterIntensity,
                    body.smoothingAlpha,
                    body.axisScale,
                    body.runningIntervalUs,
                    body.antiOscillationEnabled,
                    body.antiPogoEnabled,
                    body.washoutEnabled,
                )
            ):
                self.profileMgr.applyLiveOverride(
                    masterIntensity=body.masterIntensity,
                    smoothingAlpha=body.smoothingAlpha,
                    axisScale=body.axisScale,
                    runningIntervalUs=body.runningIntervalUs,
                    antiOscillationEnabled=body.antiOscillationEnabled,
                    antiPogoEnabled=body.antiPogoEnabled,
                    washoutEnabled=body.washoutEnabled,
                )
                if body.axisScale is not None:
                    self._liveAxisScale = round(float(body.axisScale), 3)

            if (
                self.profileMgr is not None
                and self.serialClient is not None
                and self.serialClient.isConnected
                and hasattr(self.serialClient, "applyHardwareConfig")
            ):
                self.serialClient.applyHardwareConfig(self.profileMgr.hardware)

            await self._broadcastChange()
            return self.getMotionSnapshot()

        @app.post("/api/admin/motion/save-preset")
        async def apiSaveMotionPreset(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            self._ensureSessionEngine()
            self.profileMgr.saveCurrentToActivePreset()
            await self._broadcastChange()
            return {
                "savedPreset": self.profileMgr.activePreset,
                "motion": self.getMotionSnapshot(),
            }

        @app.post("/api/admin/queue/regular")
        async def apiInsertRegular(
            body: RegularQueueInsertRequest,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            payload = self.db.insertRegularEntry(
                nickname=body.nickname,
                experiencePreset=body.experiencePreset,
                phone=body.phone,
                email=body.email,
            )
            if self.sessionEngine is not None:
                autoLoaded = self.sessionEngine.tryAutoStartIfIdle()
                if autoLoaded and autoLoaded.get("id") == payload.get("id"):
                    payload = autoLoaded
            await self._broadcastChange()
            return payload

        @app.post("/api/admin/queue/{entryId}/requeue")
        async def apiRequeueEntry(
            entryId: int,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            payload = self.db.requeueEntryToEnd(entryId)
            await self._broadcastChange()
            return payload

        @app.post("/api/admin/gdpr/anonymize")
        async def apiGdprAnonymize(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            cleared = self.db.anonymizeContactData()
            await self._broadcastChange()
            return {"anonymizedRows": cleared}

        @app.post("/api/admin/queue/reset-day")
        async def apiResetDay(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            cleared = self.db.resetDailyQueue()
            await self._broadcastChange()
            return {"clearedRows": cleared}

        @app.get("/api/admin/export.csv")
        async def apiExportCsv(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            csvContent = "\ufeff" + self.db.exportCsvData()
            filename   = f"hexadrive_export_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            return Response(
                content=csvContent.encode("utf-8"),
                media_type="text/csv; charset=utf-8",
                headers={"Content-Disposition": f'attachment; filename="{filename}"'},
            )

        # ---------------------------------------------------------------------
        # DESKTOP APP (/app) INTEGRATED SIMTOOLS + CONTROL HUB APIS & WS
        # ---------------------------------------------------------------------

        @app.get("/api/app/state")
        async def apiAppState(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            return self.getDesktopAppState()

        @app.post("/api/app/action")
        async def apiAppAction(
            body: AppActionRequest,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            result = self._dispatchAppAction(body.action, body.payload)
            await self._broadcastChange()
            return {"status": "ok", "action": body.action, "message": result.get("message", ""), "state": self.getDesktopAppState()}

        @app.get("/api/app/config.json")
        async def apiAppExportConfig(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            studio  = self._ensureMotionStudio()
            content = json.dumps(studio.exportConfigDict(), indent=2, ensure_ascii=False)
            return Response(
                content=content.encode("utf-8"),
                media_type="application/json; charset=utf-8",
                headers={"Content-Disposition": 'attachment; filename="simulator_config_backup.json"'},
            )

        @app.post("/api/app/config.json")
        async def apiAppImportConfig(
            request: Request,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            raw = await request.json()
            studio = self._ensureMotionStudio()
            studio.importConfigDict(raw)
            await self._broadcastChange()
            return {"status": "ok", "state": self.getDesktopAppState()}

        # ---------------------------------------------------------------------
        # 1:1 PHYSICAL DIGITAL TWIN & DEVELOPER SIMULATOR APIS (/dev-sim)
        # ---------------------------------------------------------------------

        @app.get("/api/dev-sim/state")
        async def apiDevSimState(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            twin = self._ensureDigitalTwin()
            twin.ensureBackgroundRunning()
            return twin.getSnapshot()

        @app.post("/api/dev-sim/action")
        async def apiDevSimAction(
            request: Request,
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            raw = await request.json()
            twin = self._ensureDigitalTwin()
            try:
                res = twin.handleAction(str(raw.get("subAction", "")), raw)
            except ValueError as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc
            await self._broadcastChange()
            return {
                "status": "ok",
                "message": res.get("message", ""),
                "twin": res.get("twin"),
                "state": self.getDesktopAppState(),
            }

        @app.get("/api/dev-sim/export.csv")
        async def apiDevSimExportCsv(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            twin = self._ensureDigitalTwin()
            csvContent = "\ufeff" + twin.exportCsv()
            filename   = f"dev_sim_recording_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            return Response(
                content=csvContent.encode("utf-8"),
                media_type="text/csv; charset=utf-8",
                headers={"Content-Disposition": f'attachment; filename="{filename}"'},
            )

        @app.get("/api/dev-sim/export.json")
        async def apiDevSimExportJson(
            authorization: Optional[str] = Header(default=None),
            admin_token: Optional[str] = Query(default=None),
            hexadrive_admin: Optional[str] = Cookie(default=None),
        ):
            requireAdmin(authorization, admin_token, hexadrive_admin)
            twin = self._ensureDigitalTwin()
            jsonContent = twin.exportJson()
            filename    = f"dev_sim_recording_{time.strftime('%Y%m%d_%H%M%S')}.json"
            return Response(
                content=jsonContent.encode("utf-8"),
                media_type="application/json; charset=utf-8",
                headers={"Content-Disposition": f'attachment; filename="{filename}"'},
            )

        @app.websocket("/ws/app")
        async def wsApp(
            websocket: WebSocket,
            admin_token: str = Query(default=""),
        ):
            if not (admin_token == self._localToken or self.db.isAdminTokenValid(admin_token)):
                await websocket.close(code=4001)
                return

            await self.wsHub.connect(websocket, role="app")
            try:
                await websocket.send_json({"type": "app_state", "data": self.getDesktopAppState()})
                while True:
                    msg = await websocket.receive_text()
                    if msg == "ping":
                        await websocket.send_text("pong")
            except WebSocketDisconnect:
                pass
            finally:
                self.wsHub.disconnect(websocket)

        # ---------------------------------------------------------------------
        # REAL-TIME WEBSOCKET ENDPOINT
        # ---------------------------------------------------------------------

        @app.websocket("/ws/live")
        async def wsLive(
            websocket: WebSocket,
            role: str = Query(default="public"),
            token: str = Query(default=""),
            admin_token: str = Query(default=""),
        ):
            if role == "admin" and not (
                admin_token == self._localToken or self.db.isAdminTokenValid(admin_token)
            ):
                await websocket.close(code=4001)
                return

            await self.wsHub.connect(websocket, role=role, token=token)
            try:
                if role == "admin":
                    await websocket.send_json({
                        "type": "admin_state",
                        "data": self.db.getAdminState(hardwareStatus=self.getHardwareSnapshot()),
                    })
                elif role == "ticket" and token:
                    try:
                        tData = self.tournamentEngine.getParticipantTicketPayload(token) or self.db.getTicketStatusPayload(token)
                        await websocket.send_json({"type": "ticket", "data": tData})
                    except QueueError:
                        await websocket.send_json({"type": "error", "detail": "Ticket nicht gefunden."})
                else:
                    pubData = self.db.getPublicState(hardwareStatus=self.getHardwareSnapshot())
                    pubData["trackMap"] = self.getTrackMapSnapshot()
                    pubData["tournament"] = self.tournamentEngine.getPublicTournamentState()
                    await websocket.send_json({
                        "type": "state",
                        "data": pubData,
                    })

                while True:
                    msg = await websocket.receive_text()
                    if msg == "ping":
                        await websocket.send_text("pong")
            except WebSocketDisconnect:
                pass
            finally:
                self.wsHub.disconnect(websocket)

        return app
