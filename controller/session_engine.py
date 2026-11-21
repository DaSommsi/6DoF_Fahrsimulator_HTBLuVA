"""Automated end-to-end HEXADRIVE booth session engine (Queue <-> Hardware <-> F1 24)."""

from enum import Enum
import threading
import time
from typing import Any, Callable, Dict, List, Optional

from controller.games.f1_mock_sender import F1MockUdpSender
from controller.games.f1_telemetry import F1TelemetryModule
from controller.input_macros import GameMacroExecutor, WindowsJoystickReader
from controller.profile_manager import ProfileManager
from controller.serial_client import EspSerialClient
from controller.web.database import QueueDatabaseManager, QueueError
from controller.web.models import formatMsToLapTime
from controller.wheelbase import WheelbaseManager


OVERLAY_PRESET_ORDER: List[str] = [
    "Sanft / Besucher",
    "Standard",
    "Intensiv / Racer",
    "Ferner Modus",
]


class SessionPhase(str, Enum):
    """High-level finite states of a single visitor ride cycle."""

    IDLE           = "IDLE"
    WELCOME_PREP   = "WELCOME_PREP"
    HOMING_WAIT    = "HOMING_WAIT"
    RACING         = "RACING"
    SESSION_END    = "SESSION_END"
    EMERGENCY_STOP = "EMERGENCY_STOP"


class AutomatedSessionEngine:
    """
    Coordinates the complete closed-loop simulator cycle:
      1. Loads the next driver into WELCOME_PREP while parallel-homing the 6DoF rig
      2. Handles wheel/keyboard/mouse preset selection + 15s fallback to Standard
      3. Waits for ESP32 READY/RUNNING state and fires the F1 restart scan-code macro
      4. Monitors F1 24 UDP telemetry for Out-Lap vs Flying Laps, Track Limits, DNF, and timer
      5. Fires ESC auto-pause + neutral + CSTOPX soft-park + saves lap + 10s End-Screen
    """

    def __init__(
        self,
        dbManager: QueueDatabaseManager,
        profileManager: ProfileManager,
        serialClient: Optional[EspSerialClient],
        f1Module: Optional[F1TelemetryModule],
        wheelbaseMgr: Optional[WheelbaseManager] = None,
        macroExecutor: Optional[GameMacroExecutor] = None,
        joystickReader: Optional[WindowsJoystickReader] = None,
        mockSender: Optional[F1MockUdpSender] = None,
        onStateChanged: Optional[Callable[[], None]] = None,
    ):
        self.db            = dbManager
        self.profileMgr    = profileManager
        self.serialClient  = serialClient
        self.f1Module      = f1Module
        self.wheelbaseMgr  = wheelbaseMgr or WheelbaseManager()
        self.macroExecutor = macroExecutor or GameMacroExecutor()
        self.joystick      = joystickReader or WindowsJoystickReader()
        self.mockSender    = mockSender
        self.onStateChanged = onStateChanged
        self.trackMapBuilder: Optional[Any] = None

        self._lock = threading.RLock()
        self._thread: Optional[threading.Thread] = None
        self._running = False

        self.phase: SessionPhase = SessionPhase.IDLE
        self.driverEntry: Optional[Dict[str, Any]] = None
        self.selectedPreset: str = "Standard"
        self.lastSummary: Optional[Dict[str, Any]] = None
        self.emergencyReason: str = ""

        self._userTouchedPreset: bool = False
        self._countdownTotalSec: float = 15.0
        self._lastInputTs: float = 0.0
        self.countdownRemainingSec: float = 0.0

        self._homingStartTs: float = 0.0
        self._briefingTotalSec: float = 8.0
        self.briefingRemainingSec: float = 0.0
        self._briefingConfirmed: bool = False
        self._raceStartTs: float = 0.0
        self._endScreenStartTs: float = 0.0
        self._endScreenTotalSec: float = 15.0
        self.endScreenRemainingSec: float = 0.0
        self.autoCycleEnabled: bool = bool(self.db.getAllSettings().get("autoCycleEnabled", True))
        self._waitingForNextAutoDriver: bool = False

        self._initialLapNum: int = 0
        self._lastObservedLapNum: int = 0
        self._prevLapInvalid: bool = False
        self._lastFinishedLapValid: bool = True
        self._lastRecordedLapTimeMs: int = 0
        self._awaitingDelayedLapTime: bool = False
        self._macroRestarting: bool = False
        self._minLapDistInCurLap: float = 99999.0
        self._maxLapDistInCurLap: float = 0.0
        self._maxLapTimeInCurLapMs: int = 0
        self.completedFlyingLaps: int = 0
        self.bestValidLapMs: Optional[int] = None
        self.bestAnyLapMs: Optional[int] = None

        self._lastUdpButtons: int = 0
        self._lastBroadcastTs: float = 0.0
        self._cachedSettings: Dict[str, Any] = self.db.getAllSettings()
        self._lastSettingsSyncTs: float = 0.0
        self._cachedLeaderBestMs: Optional[int] = None
        self._lastLeaderSyncTs: float = 0.0

        if self.f1Module is not None:
            self.f1Module.registerButtonCallback(self._onUdpButtonBitmask)

    def invalidateCaches(self) -> None:
        """Forces immediate refresh of cached DB settings and leaderboard record on next access."""
        self._lastSettingsSyncTs = 0.0
        self._lastLeaderSyncTs   = 0.0

    def _getCachedSettings(self, forceRefresh: bool = False) -> Dict[str, Any]:
        """Returns booth settings with a 0.5s monotonic cache to keep 60 Hz HUD polling lock-free."""
        nowMono = time.monotonic()
        if forceRefresh or (nowMono - self._lastSettingsSyncTs) >= 0.5:
            self._cachedSettings     = self.db.getAllSettings()
            self._lastSettingsSyncTs = nowMono
        return self._cachedSettings

    def _getCachedLeaderboardRecordMs(self, settings: Dict[str, Any]) -> Optional[int]:
        """Returns the #1 leaderboard lap time in ms using a 1.0s monotonic cache."""
        nowMono = time.monotonic()
        if (nowMono - self._lastLeaderSyncTs) >= 1.0:
            try:
                board = self.db.getLeaderboard(
                    trackName=settings.get("activeTrack"),
                    scope=settings.get("leaderboardScope", "today"),
                    limit=1,
                )
                self._cachedLeaderBestMs = int(board[0]["lapTimeMs"]) if board else None
            except Exception:
                self._cachedLeaderBestMs = None
            self._lastLeaderSyncTs = nowMono
        return self._cachedLeaderBestMs

    def start(self) -> None:
        """Starts the 20 Hz background session supervision thread."""
        if self._running:
            return
        self._running = True
        self._thread  = threading.Thread(target=self._runLoop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Stops the background session supervision thread cleanly."""
        self._running = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None

    def _runLoop(self) -> None:
        """Continuously evaluates hardware, wheel inputs, and F1 telemetry at 20 Hz."""
        while self._running:
            try:
                self.tickOnce()
            except Exception as exc:
                print(f"[SessionEngine] Fehler in Loop: {exc}")
            time.sleep(0.05)

    def _notifyChanged(self) -> None:
        """Invokes optional UI/WebSocket refresh callback safely."""
        if self.onStateChanged is not None:
            try:
                self.onStateChanged()
            except Exception:
                pass

    def _onUdpButtonBitmask(self, bitmask: int) -> None:
        """Handles steering-wheel button edges received over F1 UDP Event packets."""
        rising = bitmask & (~self._lastUdpButtons)
        self._lastUdpButtons = bitmask
        if not rising:
            return

        prevMask    = (1 << 12) | (1 << 0) | (1 << 4)
        nextMask    = (1 << 13) | (1 << 1) | (1 << 5)
        confirmMask = (1 << 2) | (1 << 3) | (1 << 6) | (1 << 7) | (1 << 18) | (1 << 19) | (1 << 20) | (1 << 21) | (1 << 22) | (1 << 23) | (1 << 24)

        with self._lock:
            if self.phase == SessionPhase.WELCOME_PREP:
                if rising & prevMask:
                    self.navigateOverlayPreset("prev")
                elif rising & nextMask:
                    self.navigateOverlayPreset("next")
                elif rising & confirmMask:
                    self.confirmDriverReady()
            elif self.phase == SessionPhase.HOMING_WAIT:
                if rising & confirmMask:
                    self.confirmBriefingReady()

    # =========================================================================
    # SESSION FLOW TRIGGERS (ADMIN / OVERLAY / AUTO)
    # =========================================================================

    def prepareNextDriver(self, entryId: Optional[int] = None) -> Dict[str, Any]:
        """
        Loads the next waiting/called guest onto the Simulator Welcome Overlay,
        starts parallel ESP32 homing (CSTARTX), and arms the 15s profile countdown.
        """
        with self._lock:
            if self.phase == SessionPhase.EMERGENCY_STOP:
                raise QueueError("Not-Stopp ist aktiv. Bitte zuerst Not-Stopp quittieren.", 409)

            settings = self._getCachedSettings(forceRefresh=True)
            if entryId is None:
                called = self.db.getPublicState().get("calledDrivers") or []
                if called:
                    entry = self.db.callDriverById(called[0]["id"])
                else:
                    entry = self.db.callDriverById(None)
            else:
                entry = self.db.callDriverById(entryId)

            preset = entry.get("experiencePreset", "Standard")
            if preset not in OVERLAY_PRESET_ORDER:
                preset = "Standard"

            now = time.time()
            self.driverEntry           = entry
            self.selectedPreset        = preset
            self._userTouchedPreset    = False
            self._countdownTotalSec    = float(settings.get("overlayCountdownSec", 15))
            self.countdownRemainingSec = self._countdownTotalSec
            self._lastInputTs          = now
            self.lastSummary           = None
            self._waitingForNextAutoDriver = False
            self.phase                 = SessionPhase.WELCOME_PREP

            # Keep platform safely lowered & stationary during climb-in and mode choice
            if self.f1Module is not None:
                self.f1Module.setMotionStreaming(False)

        self._notifyChanged()
        return entry

    def navigateOverlayPreset(self, direction: str) -> str:
        """Cycles across Sanft, Standard, Racer, and hidden Ferner Modus on further right."""
        with self._lock:
            if self.phase != SessionPhase.WELCOME_PREP:
                return self.selectedPreset

            idx = (
                OVERLAY_PRESET_ORDER.index(self.selectedPreset)
                if self.selectedPreset in OVERLAY_PRESET_ORDER
                else 1
            )
            step = -1 if direction == "prev" else 1
            newIdx = max(0, min(len(OVERLAY_PRESET_ORDER) - 1, idx + step))
            self.selectedPreset = OVERLAY_PRESET_ORDER[newIdx]
            self._userTouchedPreset = True
            self._lastInputTs = time.time()
            self.countdownRemainingSec = self._countdownTotalSec

        self._notifyChanged()
        return self.selectedPreset

    def selectOverlayPresetByName(self, presetName: str) -> str:
        """Directly selects one of the 4 cockpit presets and resets the 15s countdown."""
        if presetName not in OVERLAY_PRESET_ORDER:
            raise QueueError("Unbekanntes Cockpit-Preset.", 400)

        with self._lock:
            self.selectedPreset = presetName
            self._userTouchedPreset = True
            self._lastInputTs = time.time()
            self.countdownRemainingSec = self._countdownTotalSec

        self._notifyChanged()
        return self.selectedPreset

    def confirmDriverReady(self, fromFallback: bool = False, nowTs: Optional[float] = None) -> Dict[str, Any]:
        """
        Locks the chosen preset, updates 6DoF speed + FFB, triggers ESP32 CSTARTX homing,
        and transitions to Screen 2 (Safety & Pedal Briefing) while the rig levels up.
        """
        with self._lock:
            if self.driverEntry is None:
                raise QueueError("Kein vorbereiteter Fahrer vorhanden.", 404)

            if fromFallback and not self._userTouchedPreset:
                self.selectedPreset = "Standard"

            settings = self._getCachedSettings(forceRefresh=True)
            self.profileMgr.selectPreset(self.selectedPreset)
            self.wheelbaseMgr.applyPreset(self.selectedPreset)

            if self.serialClient is not None:
                if hasattr(self.serialClient, "applyHardwareConfig"):
                    self.serialClient.applyHardwareConfig(self.profileMgr.hardware)
                if hasattr(self.serialClient, "sendRemoteStart"):
                    self.serialClient.sendRemoteStart()

            now = nowTs if nowTs is not None else time.time()
            self.driverEntry           = self.db.updateEntryPreset(self.driverEntry["id"], self.selectedPreset)
            self._homingStartTs        = now
            self._briefingTotalSec     = float(settings.get("briefingDurationSec", 8))
            self.briefingRemainingSec  = self._briefingTotalSec
            self._briefingConfirmed    = False
            self.phase                 = SessionPhase.HOMING_WAIT

        self._notifyChanged()
        return self.driverEntry

    def confirmBriefingReady(self, nowTs: Optional[float] = None) -> bool:
        """Marks Screen 2 Safety Briefing as acknowledged so racing begins once ESP32 is Ready."""
        with self._lock:
            if self.phase != SessionPhase.HOMING_WAIT:
                return False
            self._briefingConfirmed   = True
            self.briefingRemainingSec = 0.0
        self._notifyChanged()
        return True

    def setAutoCycle(self, enabled: bool) -> bool:
        """Pauses or resumes automatic advancing to the next queue driver after Session End."""
        with self._lock:
            self.autoCycleEnabled = bool(enabled)
            self.db.updateSettings({"autoCycleEnabled": self.autoCycleEnabled})
            if not self.autoCycleEnabled:
                self._waitingForNextAutoDriver = False
            else:
                self._waitingForNextAutoDriver = True
                if self.phase == SessionPhase.IDLE:
                    try:
                        self.prepareNextDriver()
                        return self.autoCycleEnabled
                    except QueueError:
                        pass

        self._notifyChanged()
        return self.autoCycleEnabled

    def enableAutoStartFromIdle(self) -> Optional[Dict[str, Any]]:
        """Enables Messe mode + auto-cycle and immediately loads the first waiting driver if IDLE."""
        with self._lock:
            self.autoCycleEnabled = True
            self._waitingForNextAutoDriver = True
            self._cachedSettings = self.db.updateSettings({"autoCycleEnabled": True, "operatingMode": "MESSE"})
            self._lastSettingsSyncTs = time.monotonic()
            if self.phase == SessionPhase.IDLE:
                try:
                    return self.prepareNextDriver()
                except QueueError:
                    pass

        self._notifyChanged()
        return None

    def enterFreePlayMode(self) -> None:
        """Switches to unrestricted SimTools-style Free Play (Messe off) with live 6DoF motion."""
        with self._lock:
            self.autoCycleEnabled = False
            self._waitingForNextAutoDriver = False
            self._cachedSettings = self.db.updateSettings({"autoCycleEnabled": False, "operatingMode": "FREE_PLAY"})
            self._lastSettingsSyncTs = time.monotonic()

            if self.driverEntry is not None:
                if self.driverEntry.get("status") == "ACTIVE":
                    self.db.completeDriverSession(
                        entryId=self.driverEntry["id"],
                        bestLapMs=None,
                        lapCount=self.completedFlyingLaps,
                        validLaps=0,
                        isValidLap=False,
                    )
                elif self.driverEntry.get("status") in ("WAITING", "CALLED"):
                    self.db.requeueEntryToEnd(self.driverEntry["id"])

            self.driverEntry = None
            self.lastSummary = None
            self.phase       = SessionPhase.IDLE

            self.profileMgr.selectPreset(self.profileMgr.activePreset)
            self.wheelbaseMgr.applyPreset(self.profileMgr.activePreset)

            if self.f1Module is not None:
                self.f1Module.setMotionStreaming(True)
                if not self.f1Module.isRunning:
                    self.f1Module.startBackground()

            if self.serialClient is not None and self.serialClient.isConnected:
                if hasattr(self.serialClient, "applyHardwareConfig"):
                    self.serialClient.applyHardwareConfig(self.profileMgr.hardware)
                if hasattr(self.serialClient, "sendRemoteStart"):
                    self.serialClient.sendRemoteStart()

        self._notifyChanged()

    def tryAutoStartIfIdle(self) -> Optional[Dict[str, Any]]:
        """Automatically loads a newly checked-in driver when idle and armed for auto-start."""
        with self._lock:
            if self.phase == SessionPhase.IDLE and self.autoCycleEnabled and self._waitingForNextAutoDriver:
                try:
                    return self.prepareNextDriver()
                except QueueError:
                    return None
        return None

    def abortActiveSession(self) -> Optional[Dict[str, Any]]:
        """Performs an ordered soft-stop without logging a leaderboard lap time."""
        with self._lock:
            if self.f1Module is not None:
                self.f1Module.setMotionStreaming(False)

            getSnap = self.f1Module.getSnapshot if self.f1Module is not None else None
            self.macroExecutor.triggerAutoPause(getTelemetryFn=getSnap)
            if self.mockSender is not None and self.mockSender.isRunning:
                self.mockSender.isPaused = True

            if self.serialClient is not None:
                if hasattr(self.serialClient, "sendNeutral"):
                    self.serialClient.sendNeutral()
                if hasattr(self.serialClient, "sendRemoteStop"):
                    self.serialClient.sendRemoteStop()

            entryPayload = None
            if self.driverEntry is not None:
                if self.driverEntry.get("status") == "ACTIVE":
                    entryPayload = self.db.completeDriverSession(
                        entryId=self.driverEntry["id"],
                        bestLapMs=None,
                        lapCount=self.completedFlyingLaps,
                        validLaps=0,
                        isValidLap=False,
                    )
                elif self.driverEntry.get("status") in ("WAITING", "CALLED"):
                    entryPayload = self.db.requeueEntryToEnd(self.driverEntry["id"])

            self.driverEntry = None
            self.lastSummary = None
            self._waitingForNextAutoDriver = False
            self.phase       = SessionPhase.IDLE

        self._notifyChanged()
        return entryPayload

    def triggerEmergencyStop(self, reason: str = "Not-Stopp im Admin-Leitstand ausgelöst!") -> None:
        """Immediately stops 6DoF streaming, pauses F1 24, commands park, and raises alarm."""
        with self._lock:
            if self.f1Module is not None:
                self.f1Module.setMotionStreaming(False)

            getSnap = self.f1Module.getSnapshot if self.f1Module is not None else None
            self.macroExecutor.triggerAutoPause(getTelemetryFn=getSnap, maxRetries=1)
            if self.mockSender is not None and self.mockSender.isRunning:
                self.mockSender.isPaused = True

            if self.serialClient is not None:
                if hasattr(self.serialClient, "sendNeutral"):
                    self.serialClient.sendNeutral()
                if hasattr(self.serialClient, "sendRemoteStop"):
                    self.serialClient.sendRemoteStop()

            if self.driverEntry is not None and self.driverEntry.get("status") == "ACTIVE":
                self.db.completeDriverSession(
                    entryId=self.driverEntry["id"],
                    bestLapMs=None,
                    lapCount=self.completedFlyingLaps,
                    validLaps=0,
                    isValidLap=False,
                )

            self.emergencyReason = reason
            self.phase           = SessionPhase.EMERGENCY_STOP

        self._notifyChanged()

    def clearEmergencyStop(self) -> None:
        """Clears an active EMERGENCY_STOP lock after physical inspection."""
        with self._lock:
            self.emergencyReason = ""
            self.driverEntry     = None
            self.phase           = SessionPhase.IDLE
        self._notifyChanged()

    # =========================================================================
    # DETERMINISTIC 20 HZ STATE MACHINE TICK
    # =========================================================================

    def tickOnce(self, nowTs: Optional[float] = None) -> None:
        """Advances timers, joystick polling, homing sync, lap tracking, and auto-stop once."""
        now = nowTs if nowTs is not None else time.time()

        # Check hardware emergency switch first across all active phases
        if self.serialClient is not None and self.phase not in (SessionPhase.IDLE, SessionPhase.EMERGENCY_STOP):
            hw = self.serialClient.hardwareStatus
            if hw.eStopActive or hw.stateId == 9:
                self.triggerEmergencyStop("Physischer Hardware-Not-Aus (E-Stop) betätigt!")
                return

        if self.phase == SessionPhase.WELCOME_PREP:
            self._tickWelcomePrep(now)
        elif self.phase == SessionPhase.HOMING_WAIT:
            self._tickHomingWait(now)
        elif self.phase == SessionPhase.RACING:
            self._tickRacing(now)
        elif self.phase == SessionPhase.SESSION_END:
            self._tickSessionEnd(now)
        elif self.phase == SessionPhase.IDLE:
            self._tickFreePlayTelemetry(now)
            if self.autoCycleEnabled and self._waitingForNextAutoDriver:
                try:
                    self.prepareNextDriver()
                except QueueError:
                    pass

        if self.phase in (SessionPhase.WELCOME_PREP, SessionPhase.HOMING_WAIT, SessionPhase.RACING, SessionPhase.SESSION_END):
            minInterval = 0.20 if self.phase == SessionPhase.RACING else 1.0
            if (now - self._lastBroadcastTs) >= minInterval:
                self._lastBroadcastTs = now
                self._notifyChanged()

    def _tickFreePlayTelemetry(self, now: float) -> None:
        """Syncs active track and feeds live 2D Track-Map learning during IDLE / Free-Play driving."""
        snap = self.f1Module.getSnapshot() if self.f1Module is not None else None
        if snap is None or not snap.isConnected:
            return

        settings = self._getCachedSettings()
        if snap.trackName and settings.get("autoTrackSync", True):
            if snap.trackName != settings.get("activeTrack"):
                self._cachedSettings = self.db.updateSettings({"activeTrack": snap.trackName})
                self._lastSettingsSyncTs = time.monotonic()
                settings = self._cachedSettings

        if self.trackMapBuilder is not None:
            activeTrack = str(settings.get("activeTrack", "Red Bull Ring (Spielberg)"))
            opMode = str(settings.get("operatingMode", "MESSE"))
            driverName = "Free-Play" if opMode == "FREE_PLAY" else "Training"
            self.trackMapBuilder.ingestTelemetry(
                snap=snap,
                activeTrack=activeTrack,
                driverNickname=driverName,
                deltaMs=0,
            )

    def _tickWelcomePrep(self, now: float) -> None:
        """Polls steering wheel inputs on Screen 1; remains visible until driver/admin confirms."""
        wheelAction = self.joystick.pollAction()
        if wheelAction in ("prev", "next"):
            self.navigateOverlayPreset(wheelAction)
        elif wheelAction == "confirm":
            self.confirmDriverReady(fromFallback=False, nowTs=now)
            return

    def _tickHomingWait(self, now: float) -> None:
        """Displays Safety Briefing while ESP32 homes (stateId == 5) before launching F1 24."""
        wheelAction = self.joystick.pollAction()
        if wheelAction == "confirm" and (now - self._homingStartTs) >= 0.8:
            self.confirmBriefingReady(nowTs=now)

        settingsCopy: Optional[Dict[str, Any]] = None
        with self._lock:
            settings    = self.db.getAllSettings()
            isConnected = bool(self.serialClient and self.serialClient.isConnected)
            hwStateId   = self.serialClient.hardwareStatus.stateId if self.serialClient else 0
            timeoutSec  = float(settings.get("homingTimeoutSec", 8))

            if not self._briefingConfirmed:
                self.briefingRemainingSec = max(0.0, self._briefingTotalSec - (now - self._homingStartTs))

            if isConnected:
                ready = (hwStateId == 5) or ((now - self._homingStartTs) >= timeoutSec)
            else:
                ready = (self.briefingRemainingSec <= 0.0) or self._briefingConfirmed

            if ready:
                settingsCopy = dict(settings)

        if settingsCopy is not None:
            self._enterRacingPhase(now, settingsCopy)

    def _enterRacingPhase(self, now: float, settings: Dict[str, Any]) -> None:
        """Starts DB active state, switches overlay to click-through, focuses/restarts F1, then resets lap counters."""
        with self._lock:
            if self.driverEntry is None:
                self.phase = SessionPhase.IDLE
                return
            if self.phase == SessionPhase.RACING:
                return

            self.driverEntry             = self.db.startDriverSession(self.driverEntry["id"])
            self._raceStartTs            = now
            self._initialLapNum          = 0
            self._lastObservedLapNum     = 0
            self._prevLapInvalid         = False
            self._lastFinishedLapValid   = True
            self._lastRecordedLapTimeMs  = 0
            self._awaitingDelayedLapTime = False
            self._minLapDistInCurLap     = 99999.0
            self._maxLapDistInCurLap     = 0.0
            self._maxLapTimeInCurLapMs   = 0
            self.completedFlyingLaps     = 0
            self.bestValidLapMs          = None
            self.bestAnyLapMs            = None
            self._macroRestarting        = True
            self.phase                   = SessionPhase.RACING

        getSnap = self.f1Module.getSnapshot if self.f1Module is not None else None

        # Notify overlay before left-click + ENTER so WS_EX_TRANSPARENT lets F1 24 take focus.
        self._notifyChanged()
        try:
            self.macroExecutor.triggerSessionRestart(
                gameName=settings.get("activeGame", "F1 24"),
                mode="TIME_TRIAL",
                getTelemetryFn=getSnap,
            )
            if self.mockSender is not None and self.mockSender.isRunning:
                self.mockSender.resetSession()
        finally:
            with self._lock:
                # Reset UDP counters after restart macro so sticky pre-restart lap times are latched stale.
                if self.f1Module is not None:
                    self.f1Module.resetSessionCounters()
                    self.f1Module.setMotionStreaming(True)

                snapInit   = getSnap() if getSnap is not None else None
                initialLap = int(snapInit.currentLapNum) if snapInit is not None else 0
                self._initialLapNum          = initialLap
                self._lastObservedLapNum     = initialLap
                self._lastRecordedLapTimeMs  = int(snapInit.lastLapTimeMs) if (snapInit and snapInit.isConnected) else 0
                self._prevLapInvalid         = False
                self._lastFinishedLapValid   = True
                self._awaitingDelayedLapTime = False
                self._minLapDistInCurLap     = 99999.0
                self._maxLapDistInCurLap     = 0.0
                self._maxLapTimeInCurLapMs   = 0
                if not self.macroExecutor.dryRun:
                    self._raceStartTs = time.time()
                self._macroRestarting        = False

    def _recordCompletedLapTime(self, lapMs: int, wasValid: bool) -> None:
        """Records a newly completed lap time into best-any and best-valid trackers."""
        self._lastRecordedLapTimeMs = lapMs
        if self.bestAnyLapMs is None or lapMs < self.bestAnyLapMs:
            self.bestAnyLapMs = lapMs
        if wasValid and (self.bestValidLapMs is None or lapMs < self.bestValidLapMs):
            self.bestValidLapMs = lapMs

    def _tickRacing(self, now: float) -> None:
        """Tracks Out-Lap vs Flying Laps, invalidation, DNF, track sync, and time limits."""
        if self.driverEntry is None:
            self.phase = SessionPhase.IDLE
            return

        settings   = self._getCachedSettings()
        snap       = self.f1Module.getSnapshot() if self.f1Module is not None else None
        targetLaps = int(settings.get("targetLaps", 3))
        countOut   = bool(settings.get("countOutLap", False))
        slotSec    = float(settings.get("slotDurationSec", 180))
        graceSec   = float(settings.get("lapGracePeriodSec", 20))

        # 1. Live track synchronization with F1 24 UDP trackId
        if snap and snap.trackName and settings.get("autoTrackSync", True):
            if snap.trackName != settings.get("activeTrack"):
                self._cachedSettings = self.db.updateSettings({"activeTrack": snap.trackName})
                self._lastSettingsSyncTs = time.monotonic()
                self._lastLeaderSyncTs   = 0.0

        # 2. Terminal Crash / DNF check
        if snap and snap.resultStatus in (4, 5, 7):
            self._finishRaceSession(now, reason="Unfall / DNF – Sicherheits-Stopp")
            return

        elapsedSec = now - self._raceStartTs
        lapJustFinished = False

        # 3. Lap boundary detection with Out-Lap exclusion, Time-Trial reset handling & invalid-lap latch
        if snap and snap.isConnected and not self._macroRestarting:
            curLap    = int(snap.currentLapNum)
            curLapMs  = int(snap.currentLapTimeMs)
            curDist   = float(snap.lapDistance)
            rawLastMs = int(snap.lastLapTimeMs)

            if curLap > 0 and (self._initialLapNum == 0 or curLap < self._lastObservedLapNum):
                self._initialLapNum          = curLap
                self._lastObservedLapNum     = curLap
                self._prevLapInvalid         = bool(snap.currentLapInvalid)
                self._awaitingDelayedLapTime = False
                self._minLapDistInCurLap     = 99999.0
                self._maxLapDistInCurLap     = 0.0
                self._maxLapTimeInCurLapMs   = 0

            if curLap > self._lastObservedLapNum and self._lastObservedLapNum > 0:
                finishedLapNum = self._lastObservedLapNum
                wasLapValid    = not self._prevLapInvalid
                self._lastFinishedLapValid = wasLapValid
                self._lastObservedLapNum   = curLap
                self._prevLapInvalid       = bool(snap.currentLapInvalid)

                droveFullLapFromStart = (
                    self._minLapDistInCurLap < 400.0
                    and self._maxLapDistInCurLap > 1500.0
                    and self._maxLapTimeInCurLapMs > 25000
                )
                countsAsTimedLap = countOut or (finishedLapNum > self._initialLapNum) or droveFullLapFromStart

                self._minLapDistInCurLap   = curDist if (curLapMs > 0 and curDist >= 0.0) else 99999.0
                self._maxLapDistInCurLap   = curDist if curLapMs > 0 else 0.0
                self._maxLapTimeInCurLapMs = curLapMs

                if countsAsTimedLap:
                    self.completedFlyingLaps += 1
                    lapJustFinished = True
                    if rawLastMs > 0 and rawLastMs != self._lastRecordedLapTimeMs:
                        self._recordCompletedLapTime(rawLastMs, wasLapValid)
                        self._awaitingDelayedLapTime = False
                    else:
                        self._awaitingDelayedLapTime = True
            else:
                if curLap > self._lastObservedLapNum:
                    self._lastObservedLapNum = curLap
                if snap.currentLapInvalid:
                    self._prevLapInvalid = True
                if curLapMs > 0 and curDist >= 0.0:
                    if curDist < self._minLapDistInCurLap:
                        self._minLapDistInCurLap = curDist
                    if curDist > self._maxLapDistInCurLap:
                        self._maxLapDistInCurLap = curDist
                if curLapMs > self._maxLapTimeInCurLapMs:
                    self._maxLapTimeInCurLapMs = curLapMs

                # Catch delayed m_lastLapTimeInMS only after a counted flying lap transition (never create phantom laps)
                if self._awaitingDelayedLapTime and rawLastMs > 0 and rawLastMs != self._lastRecordedLapTimeMs:
                    self._recordCompletedLapTime(rawLastMs, self._lastFinishedLapValid)
                    self._awaitingDelayedLapTime = False

        # 4. Auto-stop conditions
        if self.completedFlyingLaps >= targetLaps:
            self._finishRaceSession(now, reason="Rundenlimit erreicht")
            return

        if elapsedSec >= (slotSec + graceSec):
            self._finishRaceSession(now, reason="Zeitlimit abgelaufen")
        elif elapsedSec >= slotSec and (lapJustFinished or graceSec <= 0 or (snap and not snap.isConnected)):
            self._finishRaceSession(now, reason="Slot-Zeit abgelaufen")

    def _finishRaceSession(self, now: float, reason: str) -> None:
        """Auto-pauses F1 24, soft-parks ESP32, stores best lap, and opens End-Screen."""
        with self._lock:
            settings = self._getCachedSettings(forceRefresh=True)
            self._lastLeaderSyncTs = 0.0
            if self.f1Module is not None:
                self.f1Module.setMotionStreaming(False)

            getSnap = self.f1Module.getSnapshot if self.f1Module is not None else None
            self.macroExecutor.triggerAutoPause(getTelemetryFn=getSnap)
            if self.mockSender is not None and self.mockSender.isRunning:
                self.mockSender.isPaused = True

            if self.serialClient is not None:
                if hasattr(self.serialClient, "sendNeutral"):
                    self.serialClient.sendNeutral()
                if settings.get("autoEspStopOnComplete", True) and hasattr(self.serialClient, "sendRemoteStop"):
                    self.serialClient.sendRemoteStop()

            if self.bestValidLapMs is None and self.bestAnyLapMs is None and self.f1Module is not None:
                snapEnd = self.f1Module.getSnapshot()
                if snapEnd and snapEnd.bestSessionLapMs > 0:
                    self.bestValidLapMs = int(snapEnd.bestSessionLapMs)
                elif snapEnd and snapEnd.lastLapTimeMs > 0:
                    if not snapEnd.currentLapInvalid:
                        self.bestValidLapMs = int(snapEnd.lastLapTimeMs)
                    else:
                        self.bestAnyLapMs = int(snapEnd.lastLapTimeMs)

            if self.bestValidLapMs is not None:
                finalMs    = self.bestValidLapMs
                isValidLap = True
            elif self.bestAnyLapMs is not None:
                finalMs    = self.bestAnyLapMs
                isValidLap = False
            else:
                finalMs    = None
                isValidLap = False

            recordedLapCount = max(self.completedFlyingLaps, 1 if finalMs else 0)
            completed = self.db.completeDriverSession(
                entryId=self.driverEntry["id"],
                bestLapMs=finalMs,
                lapCount=recordedLapCount,
                validLaps=(1 if isValidLap and finalMs else 0),
                isValidLap=isValidLap,
            )
            if self.trackMapBuilder is not None:
                self.trackMapBuilder.commitCompletedLap(
                    trackName=completed["trackName"],
                    nickname=completed["nickname"],
                    lapTimeMs=finalMs,
                    isValid=isValidLap,
                )

            self.lastSummary = {
                "nickname": completed["nickname"],
                "ticketNumber": completed["ticketNumber"],
                "bestLapMs": finalMs,
                "bestLapFormatted": formatMsToLapTime(finalMs),
                "isValidLap": isValidLap,
                "dailyRank": completed.get("dailyRank"),
                "dailyTotal": completed.get("dailyTotal", 0),
                "completedLaps": recordedLapCount,
                "reason": reason,
            }
            self.driverEntry           = None
            self._endScreenStartTs     = now
            self._endScreenTotalSec    = float(settings.get("endScreenDurationSec", 15) or 15)
            self.endScreenRemainingSec = self._endScreenTotalSec
            self.phase                 = SessionPhase.SESSION_END

        self._notifyChanged()

    def _tickSessionEnd(self, now: float) -> None:
        """Displays End-of-Session overlay for 15s then auto-advances to Welcome or IDLE."""
        with self._lock:
            elapsed = max(0.0, now - self._endScreenStartTs)
            self.endScreenRemainingSec = max(0.0, self._endScreenTotalSec - elapsed)
            if self.endScreenRemainingSec > 0.0:
                return

            if self.autoCycleEnabled:
                try:
                    self.prepareNextDriver()
                    return
                except QueueError:
                    self._waitingForNextAutoDriver = True
            self.phase = SessionPhase.IDLE
        self._notifyChanged()

    def getFastOverlayState(
        self,
        leaderboardRecordMs: Optional[int] = None,
        settingsOverride: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        """Returns 60 Hz SessionEngine + Telemetry state using cached settings for zero-lag overlay updates."""
        with self._lock:
            snap     = self.f1Module.getSnapshot() if self.f1Module is not None else None
            settings = settingsOverride if settingsOverride is not None else self._getCachedSettings()
            targetLaps = int(settings.get("targetLaps", 3))
            countOut   = bool(settings.get("countOutLap", False))
            slotSec    = int(settings.get("slotDurationSec", 180))

            raceElapsedSec   = max(0, int(time.time() - self._raceStartTs)) if self.phase == SessionPhase.RACING else 0
            raceRemainingSec = max(0, slotSec - raceElapsedSec) if self.phase == SessionPhase.RACING else 0

            isOutLap = (
                self.phase == SessionPhase.RACING
                and not countOut
                and snap is not None
                and snap.isConnected
                and snap.currentLapNum <= max(1, self._initialLapNum)
                and self.completedFlyingLaps == 0
                and snap.currentLapTimeMs <= 0
            )

            recordMs = (
                int(leaderboardRecordMs)
                if leaderboardRecordMs is not None and leaderboardRecordMs > 0
                else self._getCachedLeaderboardRecordMs(settings)
            )
            sessionBestRefMs = (
                self.bestValidLapMs
                or (snap.bestSessionLapMs if snap and snap.bestSessionLapMs > 0 else None)
                or recordMs
            )
            recordRefMs = (
                recordMs
                or self.bestValidLapMs
                or (snap.bestSessionLapMs if snap and snap.bestSessionLapMs > 0 else None)
            )

            deltaSessionMs = self.f1Module.computeLiveDeltaMs(sessionBestRefMs) if self.f1Module is not None else 0
            deltaRecordMs  = self.f1Module.computeLiveDeltaMs(recordRefMs) if self.f1Module is not None else 0
            deltaMode      = str(settings.get("hudDeltaReference", "session_best"))
            activeDeltaMs  = deltaRecordMs if deltaMode == "daily_record" else deltaSessionMs

            return {
                "phase": self.phase.value,
                "driver": self.driverEntry,
                "selectedPreset": self.selectedPreset,
                "presetsOrder": list(OVERLAY_PRESET_ORDER),
                "countdownRemainingSec": round(self.countdownRemainingSec, 1),
                "countdownTotalSec": self._countdownTotalSec,
                "briefingRemainingSec": round(self.briefingRemainingSec, 1),
                "briefingTotalSec": self._briefingTotalSec,
                "endScreenRemainingSec": round(self.endScreenRemainingSec, 1),
                "autoCycleEnabled": self.autoCycleEnabled,
                "completedFlyingLaps": self.completedFlyingLaps,
                "targetLaps": targetLaps,
                "isOutLap": isOutLap,
                "bestValidLapMs": self.bestValidLapMs,
                "bestValidLapFormatted": formatMsToLapTime(self.bestValidLapMs),
                "raceElapsedSec": raceElapsedSec,
                "raceRemainingSec": raceRemainingSec,
                "wheelbaseFfbPercent": self.wheelbaseMgr.currentFfbPercent,
                "wheelbaseAdapter": self.wheelbaseMgr.adapterName,
                "mozaWheelConnected": self.joystick.deviceFound,
                "mockF1Running": bool(self.mockSender and self.mockSender.isRunning),
                "lastSummary": self.lastSummary,
                "emergencyReason": self.emergencyReason,
                "hudDeltaReference": deltaMode,
                "telemetry": {
                    "isConnected": snap.isConnected if snap else False,
                    "packetRateHz": round(snap.packetRateHz, 1) if snap else 0.0,
                    "gLong": round(snap.gLong, 2) if snap else 0.0,
                    "gLat": round(snap.gLat, 2) if snap else 0.0,
                    "gVert": round(snap.gVert, 2) if snap else 0.0,
                    "currentLapNum": snap.currentLapNum if snap else 0,
                    "currentLapTimeMs": snap.currentLapTimeMs if snap else 0,
                    "currentLapFormatted": formatMsToLapTime(snap.currentLapTimeMs if snap else None),
                    "lastLapTimeMs": snap.lastLapTimeMs if snap else 0,
                    "lapDistance": round(snap.lapDistance, 1) if snap else 0.0,
                    "currentLapInvalid": snap.currentLapInvalid if snap else False,
                    "resultStatus": snap.resultStatus if snap else 0,
                    "gamePaused": snap.gamePaused if snap else False,
                    "trackName": snap.trackName if snap else "",
                    "speedKmh": snap.speedKmh if snap else 0,
                    "gear": snap.gear if snap else 0,
                    "throttle": round(snap.throttle, 2) if snap else 0.0,
                    "brake": round(snap.brake, 2) if snap else 0.0,
                    "engineRpm": snap.engineRpm if snap else 0,
                    "revLightsPercent": snap.revLightsPercent if snap else 0,
                    "revLightsBitmask": snap.revLightsBitmask if snap else 0,
                    "drsActive": snap.drsActive if snap else False,
                    "drsAllowed": snap.drsAllowed if snap else False,
                    "ersPercent": snap.ersPercent if snap else 92,
                    "sector1Ms": snap.sector1Ms if snap else 0,
                    "sector2Ms": snap.sector2Ms if snap else 0,
                    "sector3Ms": snap.sector3Ms if snap else 0,
                    "bestSector1Ms": snap.bestSector1Ms if snap else 0,
                    "bestSector2Ms": snap.bestSector2Ms if snap else 0,
                    "bestSector3Ms": snap.bestSector3Ms if snap else 0,
                    "deltaToSessionBestMs": deltaSessionMs,
                    "deltaToRecordMs": deltaRecordMs,
                    "deltaToBestMs": activeDeltaMs,
                },
            }

    def getEngineSnapshot(self) -> Dict[str, Any]:
        """Returns complete SessionEngine + Telemetry state for Web UI, Overlay, and API."""
        return self.getFastOverlayState()
