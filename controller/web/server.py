"""
Unified FastAPI + WebSocket backend for HEXADRIVE Control Center, Stand-TV,
visitor QR self-check-in, and real-time smartphone live-tickers.
"""

from contextlib import asynccontextmanager
import asyncio
import os
import secrets
import tempfile
import threading
import time
from typing import Any, Callable, Dict, Optional

from fastapi import Cookie, FastAPI, Header, HTTPException, Query, Request, Response, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from fastapi.templating import Jinja2Templates
import uvicorn

from controller.games.f1_mock_sender import F1MockUdpSender
from controller.games.f1_telemetry import F1TelemetryModule
from controller.input_macros import GameMacroExecutor
from controller.kinematics import StewartKinematics
from controller.profile_manager import ProfileManager
from controller.serial_client import EspSerialClient
from controller.session_engine import AutomatedSessionEngine, SessionPhase
from controller.web.database import QueueDatabaseManager, QueueError
from controller.web.legal_texts import getLegalDocuments
from controller.web.models import (
    AdminLoginRequest,
    AdminPinChangeRequest,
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
    VipInsertRequest,
)
from controller.web.qr_generator import detectNgrokPublicUrl, generateQrPngBytes
from controller.web.share_card import ShareCardGenerator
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
        self._ownsAutomation: bool = False
        self._liveAxisScale: float = 1.0

        self._server: Optional[uvicorn.Server] = None
        self._thread: Optional[threading.Thread] = None
        self.onStateChanged: Optional[Callable[[], None]] = None
        self._publicCache: Optional[Dict[str, Any]] = None
        self._publicCacheTs: float = 0.0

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
    ) -> None:
        """Connects an active AutomatedSessionEngine and telemetry/mock modules to the web server."""
        self.sessionEngine  = sessionEngine
        if f1Module is not None:
            self.f1Module = f1Module
        if mockSender is not None:
            self.mockSender = mockSender
        self._ownsAutomation = False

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
        """Returns current live 6DoF tuning intensities, ESP step speed, and FFB level."""
        if self.profileMgr is None:
            self._ensureSessionEngine()

        tuning = self.profileMgr.tuning
        hw     = self.profileMgr.hardware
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
            "runningIntervalUs": int(hw.runningIntervalUs),
            "wheelbaseFfbPercent": ffbPct,
        }

    def notifyHardwareStateIfChanged(self) -> None:
        """Triggers WebSocket broadcast whenever ESP32 state or E-Stop changes."""
        snap = self.getHardwareSnapshot()
        key  = (snap["connected"], snap["stateId"], snap["isHomed"], snap["eStopActive"])
        if key != self._lastHwKey:
            self._lastHwKey = key
            self.wsHub.scheduleBroadcast(self.db, snap)

    def startInBackground(self) -> None:
        """Launches Uvicorn ASGI server in a background daemon thread."""
        if self._thread is not None and self._thread.is_alive():
            return

        config = uvicorn.Config(
            app=self.app,
            host=self._host,
            port=self._port,
            log_level="warning",
            access_log=False,
        )
        self._server = uvicorn.Server(config)
        self._thread = threading.Thread(target=self._server.run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Signals Uvicorn background server and owned automation helpers to exit cleanly."""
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
        return self._publicCache

    async def _broadcastChange(self) -> None:
        """Broadcasts updated queue/settings state via WebSockets and notifies local UI callback."""
        self._publicCacheTs = 0.0
        await self.wsHub.broadcastAll(self.db, self.getHardwareSnapshot())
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
        self.wsHub.scheduleBroadcast(self.db, self.getHardwareSnapshot())
        self._invokeLocalStateCallback()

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
        app.mount("/static", StaticFiles(directory=self._staticDir), name="static")

        @app.exception_handler(QueueError)
        async def handleQueueError(_request: Request, exc: QueueError):
            return JSONResponse(status_code=exc.statusCode, content={"detail": str(exc)})

        def baseContext(request: Request) -> Dict[str, Any]:
            return {
                "request": request,
                "systemName": SYSTEM_NAME,
                "systemSubtitle": SYSTEM_SUBTITLE,
                "orgName": ORG_NAME,
                "experiencePresets": EXPERIENCE_PRESETS,
                "defaultTracks": DEFAULT_TRACKS,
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
            return self.db.getPublicState(hardwareStatus=self.getHardwareSnapshot())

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
            return self.db.getTicketStatusPayload(token)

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
            payload   = self.db.getTicketStatusPayload(token)
            settings  = self.db.getAllSettings()
            pngBytes  = ShareCardGenerator.renderShareCardPng(
                payload,
                publicBaseUrl=settings["publicBaseUrl"],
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
            }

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
                )
            ):
                self.profileMgr.applyLiveOverride(
                    masterIntensity=body.masterIntensity,
                    smoothingAlpha=body.smoothingAlpha,
                    axisScale=body.axisScale,
                    runningIntervalUs=body.runningIntervalUs,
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
                        tData = self.db.getTicketStatusPayload(token)
                        await websocket.send_json({"type": "ticket", "data": tData})
                    except QueueError:
                        await websocket.send_json({"type": "error", "detail": "Ticket nicht gefunden."})
                else:
                    await websocket.send_json({
                        "type": "state",
                        "data": self.db.getPublicState(hardwareStatus=self.getHardwareSnapshot()),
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
