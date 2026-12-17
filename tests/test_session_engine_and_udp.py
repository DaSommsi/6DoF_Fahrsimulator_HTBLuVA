"""End-to-end tests for F1 24 UDP telemetry, AutomatedSessionEngine, Ferner preset, and Web APIs."""

import copy
import time

from fastapi.testclient import TestClient

from controller.games.f1_mock_sender import (
    F1MockUdpSender,
    buildF1ButtonEventPacket,
    buildF1CarTelemetryPacket,
    buildF1LapDataPacket,
    buildF1MotionPacket,
    buildF1SessionPacket,
)
from controller.games.f1_telemetry import F1TelemetryModule
from controller.input_macros import GameMacroExecutor, WindowsJoystickReader
from controller.kinematics import StewartKinematics
from controller.profile_manager import ProfileManager
from controller.session_engine import AutomatedSessionEngine, SessionPhase
from controller.web.server import HexaDriveWebServer
from controller.wheelbase import WheelbaseManager


class SpyHardwareStatus:
    """Mutable hardware status stub simulating ESP32 state transitions and E-Stop."""

    def __init__(self):
        self.stateId     = 3  # BEREIT
        self.stateName   = "BEREIT"
        self.isHomed     = True
        self.eStopActive = False


class SpySerialClient:
    """Records all ESP32 serial commands, motion angles, and speed configurations."""

    def __init__(self):
        self.port           = "COM_SPY"
        self.isConnected    = True
        self.hardwareStatus = SpyHardwareStatus()
        self.startCalls     = 0
        self.stopCalls      = 0
        self.neutralCalls   = 0
        self.appliedConfigs = []
        self.sentAngles     = []

    def sendRemoteStart(self) -> None:
        self.startCalls += 1

    def sendRemoteStop(self) -> None:
        self.stopCalls += 1

    def sendNeutral(self) -> None:
        self.neutralCalls += 1

    def applyHardwareConfig(self, hwConfig) -> None:
        self.appliedConfigs.append(copy.deepcopy(hwConfig.toDict()))

    def sendAnglesRad(self, anglesRad) -> str:
        self.sentAngles.append(list(anglesRad))
        return " ".join(f"{val:.3f}" for val in anglesRad)


def _createTestRig(tmpPath):
    """Builds an isolated AutomatedSessionEngine stack backed by temp SQLite and JSON config."""
    from controller.web.database import QueueDatabaseManager

    db         = QueueDatabaseManager(str(tmpPath / "engine_test.db"))
    profileMgr = ProfileManager(configPath=str(tmpPath / "sim_cfg.json"))
    kinematics = StewartKinematics(profileMgr.tuning)
    serialSpy  = SpySerialClient()
    f1Mod      = F1TelemetryModule(kinematics=kinematics, serialClient=serialSpy)
    macroExec  = GameMacroExecutor(dryRun=True)
    joystick   = WindowsJoystickReader()
    joystick.pollAction = lambda: None  # Prevent polling physical host gamepads in CI
    wheelbase  = WheelbaseManager()
    mockSender = F1MockUdpSender()

    engine = AutomatedSessionEngine(
        dbManager=db,
        profileManager=profileMgr,
        serialClient=serialSpy,
        f1Module=f1Mod,
        wheelbaseMgr=wheelbase,
        macroExecutor=macroExec,
        joystickReader=joystick,
        mockSender=mockSender,
    )
    return db, profileMgr, serialSpy, f1Mod, macroExec, wheelbase, mockSender, engine


def test_udpBinaryParsingF123AndF124(tmp_path):
    """Verifies F1 24 and F1 23 Motion, Session, LapData, and BUTN UDP packet parsing."""
    db, _pm, serialSpy, f1Mod, _me, _wb, _ms, _eng = _createTestRig(tmp_path)
    try:
        receivedButtons = []
        f1Mod.registerButtonCallback(lambda mask: receivedButtons.append(mask))

        # Motion packet (F1 2024) drives angles when streaming is active
        f1Mod.injectPacket(buildF1MotionPacket(gLat=1.8, gLong=-2.1, gVert=1.2, packetFormat=2024))
        assert len(serialSpy.sentAngles) == 1
        snap = f1Mod.getSnapshot()
        assert snap.isConnected is True
        assert abs(snap.gLong - (-2.1)) < 0.05
        assert abs(snap.gLat - 1.8) < 0.05

        # Disable motion streaming -> telemetry still updates, no ESP32 angle frames sent
        f1Mod.setMotionStreaming(False)
        f1Mod.injectPacket(buildF1MotionPacket(gLat=-1.5, gLong=1.1, gVert=0.8, packetFormat=2023))
        assert len(serialSpy.sentAngles) == 1
        assert abs(f1Mod.getSnapshot().gLat - (-1.5)) < 0.05

        # Session packet updates track name and pause state
        f1Mod.injectPacket(buildF1SessionPacket(trackId=17, gamePaused=True, packetFormat=2024))
        snap = f1Mod.getSnapshot()
        assert "Red Bull Ring" in snap.trackName
        assert snap.gamePaused is True

        # LapData packet supports both F1 2023 (50B stride) and F1 2024 (57B stride)
        f1Mod.injectPacket(
            buildF1LapDataPacket(
                currentLapNum=2,
                lastLapTimeMs=76543,
                currentLapTimeMs=12345,
                currentLapInvalid=True,
                resultStatus=2,
                packetFormat=2023,
            )
        )
        snap23 = f1Mod.getSnapshot()
        assert snap23.currentLapNum == 2
        assert snap23.lastLapTimeMs == 76543
        assert snap23.currentLapInvalid is True

        f1Mod.injectPacket(
            buildF1LapDataPacket(
                currentLapNum=3,
                lastLapTimeMs=74111,
                currentLapTimeMs=5000,
                currentLapInvalid=False,
                resultStatus=5,
                packetFormat=2024,
            )
        )
        snap24 = f1Mod.getSnapshot()
        assert snap24.currentLapNum == 3
        assert snap24.lastLapTimeMs == 74111
        assert snap24.currentLapInvalid is False
        assert snap24.resultStatus == 5

        # Button event packet notifies registered callbacks
        f1Mod.injectPacket(buildF1ButtonEventPacket(buttonBitmask=0x0040))
        assert receivedButtons == [0x0040]

        # CarTelemetry Packet 6 populates speed, gear, rev lights, and DRS for Driving HUD
        f1Mod.injectPacket(
            buildF1CarTelemetryPacket(
                speedKmh=284,
                gear=7,
                throttle=0.95,
                brake=0.0,
                engineRpm=11450,
                revLightsPercent=80,
                drs=1,
                packetFormat=2024,
            )
        )
        hudSnap = f1Mod.getSnapshot()
        assert hudSnap.speedKmh == 284
        assert hudSnap.gear == 7
        assert hudSnap.revLightsPercent == 80
        assert hudSnap.drsActive is True
    finally:
        db.close()


def test_fernerPresetAndLiveMotionTuningAndSave(tmp_path):
    """Confirms Ferner Modus hardware coupling, temporary live overrides, and persistent save."""
    db, profileMgr, serialSpy, _f1, _me, wheelbase, _ms, _eng = _createTestRig(tmp_path)
    try:
        profileMgr.selectPreset("Ferner Modus")
        ffb = wheelbase.applyPreset("Ferner Modus")

        assert profileMgr.activePreset == "Ferner Modus"
        assert profileMgr.tuning.masterIntensity == 1.75
        assert profileMgr.hardware.runningIntervalUs == 2200
        assert ffb == 100

        # Apply temporary override for current driver without altering saved Standard defaults
        profileMgr.selectPreset("Standard")
        origMaster = profileMgr.tuning.masterIntensity
        profileMgr.applyLiveOverride(masterIntensity=1.55, runningIntervalUs=2050, axisScale=1.2)
        assert abs(profileMgr.tuning.masterIntensity - 1.55) < 1e-6
        assert profileMgr.hardware.runningIntervalUs == 2050

        # Next driver loading Standard starts clean again
        profileMgr.selectPreset("Standard")
        assert abs(profileMgr.tuning.masterIntensity - origMaster) < 1e-6

        # Saving override to active preset persists to disk
        profileMgr.selectPreset("Ferner Modus")
        profileMgr.applyLiveOverride(masterIntensity=1.82)
        profileMgr.saveCurrentToActivePreset()

        reloaded = ProfileManager(configPath=profileMgr.configPath)
        reloaded.selectPreset("Ferner Modus")
        assert abs(reloaded.tuning.masterIntensity - 1.82) < 1e-6
    finally:
        db.close()


def test_sessionEngineFullCycleOutLapAndLeaderboard(tmp_path):
    """Tests complete state flow, Out-Lap exclusion, invalid vs valid lap latch, and homing wait."""
    db, profileMgr, serialSpy, f1Mod, macroExec, wheelbase, _ms, engine = _createTestRig(tmp_path)
    try:
        db.updateSettings({"targetLaps": 2, "countOutLap": False, "overlayCountdownSec": 15})
        visitor = db.createCheckinEntry(
            nickname="MaxTest",
            consentAccepted=True,
            experiencePreset="Sanft / Besucher",
        )

        # Step 1: Prepare next driver -> WELCOME_PREP while platform stays safely parked
        engine.prepareNextDriver(visitor["id"])
        assert engine.phase == SessionPhase.WELCOME_PREP
        assert serialSpy.startCalls == 0
        assert f1Mod.motionStreamingEnabled is False

        # Step 2: Navigate right (clamps at hidden Ferner Modus), select Standard, then start homing
        now = time.time()
        assert engine.navigateOverlayPreset("next") == "Standard"
        assert engine.navigateOverlayPreset("next") == "Intensiv / Racer"
        assert engine.navigateOverlayPreset("next") == "Ferner Modus"
        assert engine.navigateOverlayPreset("next") == "Ferner Modus"
        engine.selectOverlayPresetByName("Standard")
        assert engine.confirmDriverReady(fromFallback=False, nowTs=now)
        assert serialSpy.startCalls == 1

        # Wait in HOMING_WAIT until ESP32 reports stateId == 5 (RUNNING)
        assert engine.phase == SessionPhase.HOMING_WAIT
        engine.tickOnce(nowTs=now + 0.5)
        assert engine.phase == SessionPhase.HOMING_WAIT
        assert len(macroExec.executedMacros) == 0

        # ESP32 reaches RUNNING -> enters RACING, left-clicks to focus F1 24, then sends ENTER
        serialSpy.hardwareStatus.stateId = 5
        engine.tickOnce(nowTs=now + 1.0)
        assert engine.phase == SessionPhase.RACING
        assert f1Mod.motionStreamingEnabled is True
        assert "MOUSE:LEFT_CLICK" in macroExec.executedMacros
        assert "KEY:ENTER" in macroExec.executedMacros
        assert macroExec.executedMacros.index("MOUSE:LEFT_CLICK") < macroExec.executedMacros.index("KEY:ENTER")

        # Lap 1 (Out-Lap) transitions to Lap 2 -> completedFlyingLaps MUST stay 0!
        f1Mod.injectPacket(buildF1LapDataPacket(currentLapNum=1, lastLapTimeMs=0, currentLapTimeMs=5000))
        engine.tickOnce(nowTs=now + 2.0)
        f1Mod.injectPacket(buildF1LapDataPacket(currentLapNum=2, lastLapTimeMs=95000, currentLapTimeMs=100))
        engine.tickOnce(nowTs=now + 3.0)
        assert engine.completedFlyingLaps == 0
        assert engine.bestValidLapMs is None

        # Flying Lap 2 finishes VALID (77,500 ms) -> enters Lap 3
        f1Mod.injectPacket(buildF1LapDataPacket(currentLapNum=3, lastLapTimeMs=77500, currentLapTimeMs=100))
        engine.tickOnce(nowTs=now + 4.0)
        assert engine.completedFlyingLaps == 1
        assert engine.bestValidLapMs == 77500

        # Flying Lap 3 goes OFF-TRACK midway then finishes faster (74,000 ms) -> enters Lap 4
        f1Mod.injectPacket(
            buildF1LapDataPacket(currentLapNum=3, lastLapTimeMs=77500, currentLapInvalid=True)
        )
        engine.tickOnce(nowTs=now + 4.5)
        f1Mod.injectPacket(
            buildF1LapDataPacket(currentLapNum=4, lastLapTimeMs=74000, currentLapInvalid=False)
        )
        engine.tickOnce(nowTs=now + 5.0)

        # Target 2 flying laps reached -> stops motion, pauses F1 once (1x ESC), parks ESP, saves valid 77500 ms!
        assert engine.phase == SessionPhase.SESSION_END
        assert f1Mod.motionStreamingEnabled is False
        assert macroExec.executedMacros.count("PAUSE:ESC") == 1
        assert macroExec.executedMacros.count("KEY:ESC") == 1
        assert serialSpy.neutralCalls >= 1
        assert serialSpy.stopCalls >= 1
        assert engine.lastSummary["bestLapMs"] == 77500
        assert engine.lastSummary["isValidLap"] is True

        board = db.getLeaderboard()
        assert len(board) == 1
        assert board[0]["lapTimeMs"] == 77500

        # After 15s end-screen duration -> automatically returns to IDLE
        engine.tickOnce(nowTs=now + 21.0)
        assert engine.phase == SessionPhase.IDLE
    finally:
        db.close()


def test_sessionEngineInvalidLapLeaderboardFlagAndDnfCrash(tmp_path):
    """Checks allowInvalidLapsInLeaderboard toggle and immediate DNF crash soft-stop."""
    db, _pm, serialSpy, f1Mod, macroExec, _wb, _ms, engine = _createTestRig(tmp_path)
    try:
        # Subcase A: Only invalid lap completed with allowInvalidLapsInLeaderboard=False -> NOT ranked
        db.updateSettings({"targetLaps": 1, "countOutLap": True, "allowInvalidLapsInLeaderboard": False})
        d1 = db.createCheckinEntry(nickname="CutterOne", consentAccepted=True)
        serialSpy.hardwareStatus.stateId = 5
        now = time.time()

        engine.prepareNextDriver(d1["id"])
        engine.confirmDriverReady(nowTs=now)
        engine.tickOnce(nowTs=now + 0.1)

        f1Mod.injectPacket(buildF1LapDataPacket(currentLapNum=1, currentLapInvalid=True))
        engine.tickOnce(nowTs=now + 0.5)
        f1Mod.injectPacket(buildF1LapDataPacket(currentLapNum=2, lastLapTimeMs=71200, currentLapInvalid=False))
        engine.tickOnce(nowTs=now + 1.0)

        assert engine.phase == SessionPhase.SESSION_END
        assert engine.lastSummary["isValidLap"] is False
        assert db.getLeaderboard() == []

        engine.tickOnce(nowTs=now + 17.0)
        assert engine.phase == SessionPhase.IDLE

        # Subcase B: allowInvalidLapsInLeaderboard=True includes an invalid lap upon completion
        db.updateSettings({"allowInvalidLapsInLeaderboard": True})
        d1b = db.createCheckinEntry(nickname="CutterAllowed", consentAccepted=True)
        engine.prepareNextDriver(d1b["id"])
        engine.confirmDriverReady(nowTs=now + 18.0)
        engine.tickOnce(nowTs=now + 18.1)
        f1Mod.injectPacket(buildF1LapDataPacket(currentLapNum=1, currentLapInvalid=True))
        engine.tickOnce(nowTs=now + 18.5)
        f1Mod.injectPacket(buildF1LapDataPacket(currentLapNum=2, lastLapTimeMs=71200, currentLapInvalid=False))
        engine.tickOnce(nowTs=now + 19.0)
        engine.tickOnce(nowTs=now + 35.0)

        boardNow = db.getLeaderboard()
        assert len(boardNow) == 1
        assert boardNow[0]["lapTimeMs"] == 71200

        # Subcase C: DNF / Terminal crash (resultStatus=5) ends session immediately
        d2 = db.createCheckinEntry(nickname="CrashTest", consentAccepted=True)
        engine.prepareNextDriver(d2["id"])
        engine.confirmDriverReady(nowTs=now + 37.0)
        engine.tickOnce(nowTs=now + 37.1)
        assert engine.phase == SessionPhase.RACING

        f1Mod.injectPacket(buildF1LapDataPacket(currentLapNum=1, resultStatus=5))
        engine.tickOnce(nowTs=now + 37.5)
        assert engine.phase == SessionPhase.SESSION_END
        assert "DNF" in engine.lastSummary["reason"]
    finally:
        db.close()


def test_sessionEngineAbortAndEmergencyStopAndHardwareEStop(tmp_path):
    """Tests operator abort (no leaderboard entry) and physical ESP32 E-Stop cutoff/recovery."""
    db, _pm, serialSpy, f1Mod, macroExec, _wb, _ms, engine = _createTestRig(tmp_path)
    try:
        d1 = db.createCheckinEntry(nickname="AbortDriver", consentAccepted=True)
        serialSpy.hardwareStatus.stateId = 5
        now = time.time()

        engine.prepareNextDriver(d1["id"])
        engine.confirmDriverReady(nowTs=now)
        engine.tickOnce(nowTs=now + 0.1)
        assert engine.phase == SessionPhase.RACING

        engine.abortActiveSession()
        assert engine.phase == SessionPhase.IDLE
        assert f1Mod.motionStreamingEnabled is False
        assert serialSpy.neutralCalls >= 1
        assert db.getLeaderboard() == []

        # Hardware E-Stop during active race immediately freezes into EMERGENCY_STOP
        d2 = db.createCheckinEntry(nickname="EStopDriver", consentAccepted=True)
        engine.prepareNextDriver(d2["id"])
        engine.confirmDriverReady(nowTs=now + 2.0)
        engine.tickOnce(nowTs=now + 2.1)
        assert engine.phase == SessionPhase.RACING

        serialSpy.hardwareStatus.eStopActive = True
        engine.tickOnce(nowTs=now + 2.2)
        assert engine.phase == SessionPhase.EMERGENCY_STOP
        assert f1Mod.motionStreamingEnabled is False

        serialSpy.hardwareStatus.eStopActive = False
        engine.clearEmergencyStop()
        assert engine.phase == SessionPhase.IDLE
    finally:
        db.close()


def test_webApiAutomationLiveMotionRegularQueueAndCsv(tmp_path):
    """Verifies all new FastAPI session, live-motion, regular walk-in, requeue, and CSV routes."""
    db, profileMgr, serialSpy, f1Mod, _me, _wb, mockSender, engine = _createTestRig(tmp_path)
    try:
        server = HexaDriveWebServer(
            dbManager=db,
            profileManager=profileMgr,
            serialClient=serialSpy,
            host="127.0.0.1",
            port=0,
            sessionEngine=engine,
            f1Module=f1Mod,
            mockSender=mockSender,
        )
        with TestClient(server.app) as client:
            loginRes = client.post("/api/admin/login", json={"pin": "2026"})
            assert loginRes.status_code == 200
            headers = {"Authorization": f"Bearer {loginRes.json()['token']}"}

            # Walk-in regular append lands behind existing waiting driver; VIP lands at #1
            dFirst = client.post(
                "/api/checkin",
                json={"nickname": "Erster", "consentAccepted": True},
            ).json()
            walkIn = client.post(
                "/api/admin/queue/regular",
                json={"nickname": "WalkInEnd", "experiencePreset": "Ferner Modus"},
                headers=headers,
            )
            assert walkIn.status_code == 200
            assert walkIn.json()["queuePosition"] == 2
            assert walkIn.json()["isVip"] is False

            # Requeue puts first driver behind WalkInEnd
            rqRes = client.post(f"/api/admin/queue/{dFirst['id']}/requeue", headers=headers)
            assert rqRes.status_code == 200
            assert rqRes.json()["queuePosition"] == 2

            # Prepare next (now WalkInEnd) -> navigate & confirm via Overlay endpoint
            prepRes = client.post("/api/admin/session/prepare-next", headers=headers)
            assert prepRes.status_code == 200
            assert prepRes.json()["session"]["phase"] == "WELCOME_PREP"

            ovRes = client.post(
                "/api/session/overlay/select",
                json={"presetName": "Ferner Modus", "confirm": True},
            )
            assert ovRes.status_code == 200
            assert ovRes.json()["selectedPreset"] == "Ferner Modus"
            assert ovRes.json()["phase"] == "HOMING_WAIT"

            # Confirming again during HOMING_WAIT acknowledges Screen 2 Safety Briefing
            ovBriefRes = client.post("/api/session/overlay/select", json={"confirm": True})
            assert ovBriefRes.status_code == 200

            # Toggle Auto-Cycle via Admin API
            acOff = client.post("/api/admin/session/auto-cycle?enabled=false", headers=headers)
            assert acOff.status_code == 200
            assert acOff.json()["autoCycleEnabled"] is False

            acOn = client.post("/api/admin/session/auto-cycle?enabled=true", headers=headers)
            assert acOn.status_code == 200
            assert acOn.json()["autoCycleEnabled"] is True

            # Advance engine manually into RACING
            serialSpy.hardwareStatus.stateId = 5
            engine.tickOnce()
            assert engine.phase == SessionPhase.RACING

            # Live tablet slider adjusts masterIntensity and ESP interval temporarily
            liveRes = client.post(
                "/api/admin/motion/live",
                json={"masterIntensity": 1.66, "runningIntervalUs": 2150, "axisScale": 1.15},
                headers=headers,
            )
            assert liveRes.status_code == 200
            assert abs(liveRes.json()["masterIntensity"] - 1.66) < 0.01
            assert liveRes.json()["runningIntervalUs"] == 2150

            # Save live values into active Ferner Modus preset
            saveRes = client.post("/api/admin/motion/save-preset", headers=headers)
            assert saveRes.status_code == 200
            assert saveRes.json()["savedPreset"] == "Ferner Modus"

            # Test macro endpoint & admin state richness
            macroRes = client.post("/api/admin/session/test-macro", headers=headers)
            assert macroRes.status_code == 200
            assert len(macroRes.json()["actions"]) >= 1

            stateRes = client.get("/api/admin/state", headers=headers)
            assert stateRes.status_code == 200
            assert stateRes.json()["session"]["phase"] == "RACING"
            assert stateRes.json()["motion"]["activePreset"] == "Ferner Modus"

            # Digital E-Stop propagates into public Stand-TV hardware status
            estopRes = client.post("/api/admin/session/emergency-stop", headers=headers)
            assert estopRes.status_code == 200
            pubState = client.get("/api/state").json()
            assert pubState["hardware"]["eStopActive"] is True

            clearRes = client.post("/api/admin/session/emergency-stop?clear=true", headers=headers)
            assert clearRes.status_code == 200
            assert clearRes.json()["session"]["phase"] == "IDLE"

            # Mock-F1 toggle flags work cleanly
            mockOff = client.post("/api/admin/mock-f1/toggle?enabled=false", headers=headers)
            assert mockOff.status_code == 200
            assert mockOff.json()["running"] is False

            # CSV export returns UTF-8 spreadsheet rows
            csvRes = client.get("/api/admin/export.csv", headers=headers)
            assert csvRes.status_code == 200
            assert "WalkInEnd" in csvRes.text
    finally:
        db.close()


def test_autoStartFirstQueueDriverAndSingleEscPause(tmp_path):
    """Confirms 1-click auto-start calls 1st driver immediately and triggerAutoPause sends 1x ESC."""
    db, profileMgr, serialSpy, f1Mod, _me, _wb, mockSender, engine = _createTestRig(tmp_path)
    try:
        # Subcase A: Queue already contains a waiting driver -> immediately CALLED into WELCOME_PREP
        first = db.createCheckinEntry(nickname="QueueFirst", consentAccepted=True)
        loaded = engine.enableAutoStartFromIdle()
        assert loaded is not None
        assert loaded["id"] == first["id"]
        assert loaded["status"] == "CALLED"
        assert engine.phase == SessionPhase.WELCOME_PREP

        # Abort cleanly back to IDLE and drain queue
        engine.abortActiveSession()
        db.markNoShow(first["id"])

        # Subcase B: Empty queue armed with 1-click auto-start -> next check-in loads immediately
        server = HexaDriveWebServer(
            dbManager=db,
            profileManager=profileMgr,
            serialClient=serialSpy,
            host="127.0.0.1",
            port=0,
            sessionEngine=engine,
            f1Module=f1Mod,
            mockSender=mockSender,
        )
        assert engine.enableAutoStartFromIdle() is None
        assert engine.phase == SessionPhase.IDLE

        with TestClient(server.app) as client:
            checkinRes = client.post(
                "/api/checkin",
                json={"nickname": "FreshCheckin", "consentAccepted": True},
            )
            assert checkinRes.status_code == 200
            assert checkinRes.json()["status"] == "CALLED"
            assert engine.phase == SessionPhase.WELCOME_PREP
            assert engine.driverEntry["nickname"] == "FreshCheckin"

        # Subcase C: Even when live telemetry reports unpaused, triggerAutoPause presses ESC only once
        macroNonDry = GameMacroExecutor(dryRun=False)
        macroNonDry._isWindows = False
        f1Mod.injectPacket(buildF1SessionPacket(gamePaused=False))
        macroNonDry.triggerAutoPause(getTelemetryFn=f1Mod.getSnapshot)
        assert macroNonDry.executedMacros.count("KEY:ESC") == 1
    finally:
        db.close()


def test_overlayRendersAllPhasesAndHudPods(tmp_path):
    """Renders Welcome, Briefing, 5-zone Racing HUD, Session End, and E-Stop screens cleanly."""
    from controller.gui.ingame_overlay import CHROMA_RGB, OverlayArtworkRenderer, rgbaToChromaRgb

    publicState = {
        "hardware": {"connected": True, "stateId": 5, "stateName": "RUNNING", "motionGainPct": 100},
        "leaderboard": [{"lapTimeFormatted": "1:12.405"}],
    }
    phaseSnaps = [
        {"phase": "WELCOME_PREP", "driver": {"nickname": "Max M."}, "selectedPreset": "Standard"},
        {"phase": "WELCOME_PREP", "driver": {"nickname": "Max M."}, "selectedPreset": "Ferner Modus"},
        {"phase": "HOMING_WAIT", "driver": {"nickname": "Max M."}, "selectedPreset": "Standard", "briefingRemainingSec": 6, "briefingTotalSec": 8},
        {
            "phase": "RACING",
            "driver": {"nickname": "Max M."},
            "selectedPreset": "Intensiv / Racer",
            "completedFlyingLaps": 1,
            "targetLaps": 3,
            "bestValidLapFormatted": "1:13.910",
            "raceRemainingSec": 135,
            "telemetry": {
                "currentLapFormatted": "1:14.832",
                "deltaToBestMs": -248,
                "packetRateHz": 60,
                "sector1Ms": 0,
                "sector2Ms": 21405,
                "bestSector2Ms": 25000,
                "sector3Ms": 31832,
                "bestSector3Ms": 31832,
                "drsActive": True,
                "gLat": -1.2,
                "gLong": 1.4,
                "revLightsPercent": 82,
                "gear": 6,
                "speedKmh": 264,
                "throttle": 0.85,
                "brake": 0.0,
                "ersPercent": 92,
            },
        },
        {
            "phase": "SESSION_END",
            "driver": None,
            "selectedPreset": "Standard",
            "endScreenRemainingSec": 15,
            "autoCycleEnabled": True,
            "lastSummary": {
                "nickname": "Max M.",
                "dailyRank": 3,
                "dailyTotal": 42,
                "bestLapFormatted": "1:13.910",
                "preset": "Standard",
            },
        },
        {"phase": "EMERGENCY_STOP", "emergencyReason": "Hardware Not-Aus betätigt"},
    ]

    for basePath in (None, str(tmp_path / "missing_base.png")):
        renderer = OverlayArtworkRenderer(baseImagePath=basePath)
        for snap in phaseSnaps:
            frame = renderer.renderFullScreenFrame(1280, 720, publicState, snap)
            assert frame.size == (1280, 720)
            assert frame.mode == "RGBA"

        pods = renderer.renderHudPods(1280, 720, publicState, phaseSnaps[3])
        assert len(pods) == 5
        for _px, _py, podImg in pods:
            chromaImg = rgbaToChromaRgb(podImg)
            assert chromaImg.mode == "RGB"
            assert chromaImg.getpixel((0, 0)) == CHROMA_RGB


def test_overlayFlagRemovalAndEndCheckeredPreserved():
    """Ensures no country flag renders in top-center HUD pod while Session End keeps checkered flag."""
    from controller.gui.ingame_overlay import OverlayArtworkRenderer

    renderer = OverlayArtworkRenderer()
    centerPod = renderer._renderPodTopCenterTiming(
        1.0,
        {"selectedPreset": "Standard", "completedFlyingLaps": 1, "targetLaps": 3, "raceRemainingSec": 120},
        {"deltaToBestMs": -150, "currentLapFormatted": "1:12.345"},
        {"nickname": "MAX"},
        "RACING",
        settings={"hudDeltaReference": "session_best"},
    )
    # Inspect the left badge band where the 3-stripe flag previously existed: no saturated flag blue allowed.
    for px in range(34, 72):
        for py in range(48, 76):
            r, g, b, _a = centerPod.getpixel((px, py))
            assert not (b > 200 and r < 80), f"Unexpected flag blue pixel at ({px},{py}): {(r, g, b)}"

    endFrame = renderer.renderEndScreen(
        1920,
        1080,
        {
            "driver": {"nickname": "MAX"},
            "selectedPreset": "Standard",
            "endScreenRemainingSec": 15.0,
            "autoCycleEnabled": True,
            "lastSummary": {
                "nickname": "MAX",
                "dailyRank": 2,
                "dailyTotal": 12,
                "bestLapFormatted": "1:12.405",
                "preset": "Standard",
            },
        },
    )
    # Verify tilted checkered flag light square remains visible in top-left of Session End screen.
    lightCells = sum(
        1
        for px in range(132, 185, 3)
        for py in range(154, 188, 3)
        if endFrame.getpixel((px, py))[0] >= 135 and endFrame.getpixel((px, py))[2] >= 160
    )
    assert lightCells > 0


def test_hudPodTogglesAndSettingsPersistence(tmp_path):
    """Verifies DB persistence and individual toggling of all 5 Racing HUD pod switches."""
    from controller.gui.ingame_overlay import OverlayArtworkRenderer

    db, _pm, _spy, _f1, _me, _wb, _ms, _eng = _createTestRig(tmp_path)
    try:
        toggleKeys = [
            "hudShowBestRecord",
            "hudShowCenterTiming",
            "hudShowHexaStatus",
            "hudShowLeftSectorsG",
            "hudShowRightTelemetry",
        ]
        defaults = db.getAllSettings()
        assert defaults["hudDeltaReference"] == "session_best"
        for k in toggleKeys:
            assert defaults[k] is True

        renderer = OverlayArtworkRenderer()
        snap = {"phase": "RACING", "driver": {"nickname": "MAX"}, "selectedPreset": "Standard", "telemetry": {}}

        allOnState = db.getPublicState()
        assert len(renderer.renderHudPods(1920, 1080, allOnState, snap)) == 5

        for k in toggleKeys:
            db.updateSettings({k: False})
            state = db.getPublicState()
            assert state["settings"][k] is False
            assert len(renderer.renderHudPods(1920, 1080, state, snap)) == 4
            db.updateSettings({k: True})

        db.updateSettings(
            {
                "hudDeltaReference": "daily_record",
                "hudShowBestRecord": False,
                "hudShowCenterTiming": False,
                "hudShowHexaStatus": False,
                "hudShowLeftSectorsG": False,
                "hudShowRightTelemetry": False,
            }
        )
        allOffState = db.getPublicState()
        assert allOffState["settings"]["hudDeltaReference"] == "daily_record"
        assert len(renderer.renderHudPods(1920, 1080, allOffState, snap)) == 0
    finally:
        db.close()


def test_liveDistanceDeltaAndReferenceSelection(tmp_path):
    """Checks distance-bucket live delta computation and session_best vs daily_record selection."""
    db, _pm, _spy, f1Mod, _me, _wb, _ms, engine = _createTestRig(tmp_path)
    try:
        # Lap 1 sample at 1500m -> 32_000 ms, then finish lap 1 in 75_000 ms to lock distance map.
        f1Mod.injectPacket(buildF1SessionPacket(trackId=19, gamePaused=False))
        f1Mod.injectPacket(buildF1LapDataPacket(currentLapNum=1, currentLapTimeMs=32_000, lapDistance=1500.0))
        f1Mod.injectPacket(
            buildF1LapDataPacket(
                currentLapNum=2,
                lastLapTimeMs=75_000,
                currentLapTimeMs=500,
                lapDistance=25.0,
                currentLapInvalid=False,
            )
        )
        engine.completedFlyingLaps = 1
        engine.bestValidLapMs = 75_000

        # On lap 2 at 1500m with 31_200 ms -> -800 ms vs 75s session best; vs 70s record gives positive delta.
        f1Mod.injectPacket(
            buildF1LapDataPacket(
                currentLapNum=2,
                lastLapTimeMs=75_000,
                currentLapTimeMs=31_200,
                lapDistance=1500.0,
            )
        )

        deltaSession = f1Mod.computeLiveDeltaMs(75_000)
        deltaRecord  = f1Mod.computeLiveDeltaMs(70_000)
        assert deltaSession == -800
        assert deltaRecord > 0

        snapSession = engine.getFastOverlayState(
            leaderboardRecordMs=70_000,
            settingsOverride={"hudDeltaReference": "session_best"},
        )
        assert snapSession["telemetry"]["deltaToSessionBestMs"] == deltaSession
        assert snapSession["telemetry"]["deltaToRecordMs"] == deltaRecord
        assert snapSession["telemetry"]["deltaToBestMs"] == deltaSession

        snapRecord = engine.getFastOverlayState(
            leaderboardRecordMs=70_000,
            settingsOverride={"hudDeltaReference": "daily_record"},
        )
        assert snapRecord["telemetry"]["deltaToBestMs"] == deltaRecord
    finally:
        db.close()


def test_overlayCachedRenderPerformance():
    """Verifies cached Welcome switches, Briefing/End ticks, and 5-zone HUD render well below frame budget."""
    from controller.gui.ingame_overlay import OverlayArtworkRenderer

    renderer = OverlayArtworkRenderer()
    publicState = {
        "hardware": {"connected": True, "stateId": 5, "motionGainPct": 70},
        "leaderboard": [{"lapTimeFormatted": "1:11.900"}],
        "settings": {
            "hudDeltaReference": "session_best",
            "hudShowBestRecord": True,
            "hudShowCenterTiming": True,
            "hudShowHexaStatus": True,
            "hudShowLeftSectorsG": True,
            "hudShowRightTelemetry": True,
        },
    }
    wSanft = {"phase": "WELCOME_PREP", "driver": {"nickname": "Max"}, "selectedPreset": "Sanft / Besucher"}
    wStd   = {"phase": "WELCOME_PREP", "driver": {"nickname": "Max"}, "selectedPreset": "Standard"}
    brief  = {"phase": "HOMING_WAIT", "driver": {"nickname": "Max"}, "selectedPreset": "Standard", "briefingRemainingSec": 6.2, "briefingTotalSec": 8.0}
    endS   = {"phase": "SESSION_END", "driver": None, "selectedPreset": "Standard", "endScreenRemainingSec": 12.0, "autoCycleEnabled": True, "lastSummary": {"nickname": "Max", "dailyRank": 1, "dailyTotal": 8, "bestLapFormatted": "1:12.100", "preset": "Standard"}}
    raceS  = {"phase": "RACING", "driver": {"nickname": "Max"}, "selectedPreset": "Standard", "completedFlyingLaps": 1, "targetLaps": 3, "bestValidLapFormatted": "1:12.500", "raceRemainingSec": 95, "telemetry": {"deltaToSessionBestMs": -120, "currentLapFormatted": "0:41.200", "gear": 5, "speedKmh": 238, "throttle": 0.9, "brake": 0.0, "revLightsPercent": 72, "ersPercent": 88}}

    # Warm caches first.
    renderer.renderWelcomeScreen(1920, 1080, publicState, wSanft)
    renderer.renderWelcomeScreen(1920, 1080, publicState, wStd)
    renderer.renderBriefingScreen(1920, 1080, publicState, brief)
    renderer.renderEndScreen(1920, 1080, endS)
    renderer.renderHudPods(1920, 1080, publicState, raceS)

    t0 = time.perf_counter()
    renderer.renderWelcomeScreen(1920, 1080, publicState, wSanft)
    welcomeMs = (time.perf_counter() - t0) * 1000.0

    t0 = time.perf_counter()
    renderer.renderBriefingScreen(1920, 1080, publicState, {**brief, "briefingRemainingSec": 5.1})
    briefMs = (time.perf_counter() - t0) * 1000.0

    t0 = time.perf_counter()
    renderer.renderEndScreen(1920, 1080, {**endS, "endScreenRemainingSec": 11.0})
    endMs = (time.perf_counter() - t0) * 1000.0

    t0 = time.perf_counter()
    pods = renderer.renderHudPods(1920, 1080, publicState, raceS)
    hudMs = (time.perf_counter() - t0) * 1000.0

    assert len(pods) == 5
    assert welcomeMs < 80.0
    assert briefMs < 80.0
    assert endMs < 80.0
    assert hudMs < 80.0


def test_macroFocusRecoveryAndWindowTitleMatching():
    """Checks game window title matching filters and FOCUS -> MOUSE -> ENTER restart order."""
    assert GameMacroExecutor._isMatchingGameWindow("F1® 24", "F1 24") is True
    assert GameMacroExecutor._isMatchingGameWindow("F1 24 (DX12)", "F1 24") is True
    assert GameMacroExecutor._isMatchingGameWindow("HEXADRIVE Cockpit Overlay", "F1 24") is False
    assert GameMacroExecutor._isMatchingGameWindow("HEXADRIVE Control Hub — Google Chrome", "F1 24") is False

    macro = GameMacroExecutor(dryRun=True)
    macro.triggerSessionRestart(gameName="F1 24", mode="TIME_TRIAL")

    focusIdx = macro.executedMacros.index("FOCUS:F1 24")
    clickIdx = macro.executedMacros.index("MOUSE:LEFT_CLICK")
    enterIdx = macro.executedMacros.index("KEY:ENTER")
    assert focusIdx < clickIdx < enterIdx


def _setupHeadlessHubForTest(tmpPath, monkeypatch):
    """Creates an isolated HexaDriveControlHubApp wired to HexaDriveWebServer without desktop side effects."""
    from controller.gui.control_hub import HexaDriveControlHubApp
    from controller.web.server import HexaDriveWebServer

    db, profileMgr, _, _, _, _, _, _ = _createTestRig(tmpPath)
    profileMgr.hardware.serialPort = "COM_MOCK"
    profileMgr.hardware.f1UdpPort  = 0

    webServer = HexaDriveWebServer(
        dbManager=db,
        profileManager=profileMgr,
        host="127.0.0.1",
        port=0,
    )
    hub = HexaDriveControlHubApp(profileManager=profileMgr, webServer=webServer)
    hub._macroExec._dryRun = True

    monkeypatch.setattr(hub, "_autoStartNgrokTunnel", lambda: None)
    monkeypatch.setattr(hub, "_attemptInitialConnection", lambda: None)
    monkeypatch.setattr(hub, "toggleMiniOverlay", lambda enabled=None: False if enabled is None else bool(enabled))
    return db, profileMgr, webServer, hub


def test_headlessGuiModulesHaveZeroTkinterImports():
    """Verifies tkinter and ttk imports are completely removed from control_hub.py and app_window.py."""
    import ast
    from pathlib import Path

    repoRoot = Path(__file__).resolve().parent.parent
    for relPath in ("controller/gui/control_hub.py", "controller/gui/app_window.py"):
        sourceText = (repoRoot / relPath).read_text(encoding="utf-8")
        tree       = ast.parse(sourceText, filename=relPath)
        imported   = []

        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                imported.extend(alias.name for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module:
                imported.append(node.module)

        forbidden = [
            name for name in imported
            if name == "tkinter" or name.startswith("tkinter.") or name == "ttk" or name.startswith("ttk.")
        ]
        assert forbidden == [], f"Unexpected Tk imports in {relPath}: {forbidden}"


def test_headlessMotionStudioAndControlHubOperations(tmp_path, monkeypatch):
    """Verifies headless Messe/Free-Play mode switching and integrated SimTools operations."""
    import time

    db, _, _, hub = _setupHeadlessHubForTest(tmp_path, monkeypatch)
    csvPath = tmp_path / "studio_test.csv"

    try:
        resFree = hub.setMesseMode(False)
        assert resFree["operatingMode"] == "FREE_PLAY"
        assert hub.isMesseModeActive() is False

        resMesse = hub.setMesseMode(True)
        assert resMesse["operatingMode"] == "MESSE"
        assert hub.isMesseModeActive() is True

        studio = hub.motionStudio
        studio.toggleF1Telemetry(enabled=False)

        assert studio.selectPreset("Sanft (Demo)") is True or studio.selectPreset("Standard") is True
        tuning = studio.updateTuningParam("masterIntensity", 1.25)
        assert tuning["masterIntensity"] == 1.25

        inverted = studio.setAxisDirection("surgeDirection", True)
        assert inverted["surgeDirection"] == -1.0

        poseSnap = studio.setManualPose(surgeCm=3.5, swayCm=-1.2, pitchDeg=4.0)
        assert poseSnap["pose"]["surgeCm"] == 3.5

        maneuverSnap = studio.runManeuver("full_brake")
        assert maneuverSnap["pose"]["surgeCm"] == 6.0

        uniformSnap = studio.sendUniformAngleDeg(10.0)
        assert uniformSnap["lastPacketStr"].startswith("A")

        sineCfg = studio.configureSineGenerator(axis="heaveCm", freqHz=1.2, amp=3.0)
        assert sineCfg["axis"] == "heaveCm"
        assert sineCfg["freqHz"] == 1.2
        assert studio.toggleSineGenerator(enabled=True) is True
        studio.stepSineGenerator(nowTs=time.time() + 0.25)
        assert studio.toggleSineGenerator(enabled=False) is False

        motorAngles = studio.setSingleMotorAngle(2, 0.25)
        assert motorAngles[2] == 0.25
        neutralAngles = studio.resetAllSingleMotorsNeutral()
        assert len(neutralAngles) == 6

        hwCfg = studio.updateHardwareConfigLive(runningIntervalUs=1800, baudRate=115200)
        assert hwCfg["runningIntervalUs"] == 1800
        clampedHwCfg = studio.updateHardwareConfigLive(runningIntervalUs=420)
        assert clampedHwCfg["runningIntervalUs"] == 1000

        csvStart = studio.toggleCsvRecording(enabled=True, customPath=str(csvPath))
        assert csvStart["active"] is True
        assert csvPath.exists()
        csvStop = studio.toggleCsvRecording(enabled=False)
        assert csvStop["active"] is False

        rawSent = studio.sendManualRawCommand("S450")
        assert rawSent == "S450X"

        fullSnap  = studio.getStudioSnapshot()
        fastFrame = studio.getFastTelemetryFrame()
        assert "tuning" in fullSnap and "hardware" in fullSnap
        assert "cmdAnglesRad" in fastFrame and "espState" in fastFrame
    finally:
        hub.shutdown()
        db.close()
        csvPath.unlink(missing_ok=True)


def test_desktopAppWebEndpointsAndWebsocket(tmp_path, monkeypatch):
    """Tests /app token & JSON hydration, CSS/JS, every button action in /api/app/action, QR/CSV, and WS /ws/app."""
    import json
    import re
    from pathlib import Path
    from fastapi.testclient import TestClient

    db, _, webServer, hub = _setupHeadlessHubForTest(tmp_path, monkeypatch)
    createdCsvPaths = []

    try:
        with TestClient(webServer.app) as testClient:
            pageRes = testClient.get("/app")
            assert pageRes.status_code == 200
            for marker in (
                "app-root",
                "app-nav",
                "app-header",
                "app-main",
                "tabDashboard",
                "tabSimtools",
                "tabMesse",
                "tabDatabase",
                "tabSettings",
                "simSubHardware",
                "simSubPresets",
                "simSubManual",
                "simSubDebug",
                "messeSubSession",
                "messeQrImg",
                "dbSubQueue",
                "recentHistoryTableBody",
                "setSubAppearance",
                "initialAppState",
            ):
                assert marker in pageRes.text
            assert 'id="settings-dock"' not in pageRes.text

            tokenMatch = re.search(r'data-admin-token="([^"]*)"', pageRes.text)
            assert tokenMatch is not None
            extractedToken = tokenMatch.group(1).strip()
            assert extractedToken != "", "data-admin-token rendered empty in desktop_app.html"

            initMatch = re.search(
                r'<script id="initialAppState" type="application/json">(.*?)</script>',
                pageRes.text,
                re.DOTALL,
            )
            assert initMatch is not None
            initialState = json.loads(initMatch.group(1))
            assert "Standard" in initialState["studio"]["presetNames"]
            assert "Intensiv / Racer" in initialState["studio"]["presetNames"]
            assert initialState["settings"]["activeTrack"]
            assert "recentHistory" in initialState

            cssRes = testClient.get("/static/desktop_app.css")
            jsRes  = testClient.get("/static/desktop_app.js")
            assert cssRes.status_code == 200
            for cssMarker in ("--color-brand", "Outfit", "JetBrains Mono", "theme-nordic-ice", "theme-light-auto", "qr-preview-box"):
                assert cssMarker in cssRes.text
            assert "filter: drop-shadow" not in cssRes.text
            assert jsRes.status_code == 200 and "/ws/app" in jsRes.text and "switchSubTab" in jsRes.text

            headers = {"Authorization": f"Bearer {extractedToken}"}

            stateRes = testClient.get("/api/app/state", headers=headers)
            assert stateRes.status_code == 200
            stateData = stateRes.json()
            assert "studio" in stateData
            assert "settings" in stateData
            assert "messeMode" in stateData
            assert "session" in stateData

            actionSequence = [
                ("toggle_messe_mode", {"enabled": False}),
                ("toggle_messe_mode", {"enabled": True}),
                ("toggle_f1_udp", {"enabled": False}),
                ("configure_mock_f1", {"forceInvalid": True, "forceDnf": False}),
                ("test_restart_macro", {}),
                ("select_preset", {"presetName": "Standard"}),
                ("update_tuning", {"key": "masterIntensity", "value": 1.4}),
                ("toggle_invert", {"key": "pitchDirection", "inverted": True}),
                ("set_manual_pose", {"surgeCm": 2.5, "rollDeg": 3.0}),
                ("run_maneuver", {"maneuverId": "bump_up"}),
                ("send_uniform_angle", {"deg": 8.0}),
                ("configure_sine", {"axis": "rollDeg", "freqHz": 1.0, "amp": 4.0}),
                ("toggle_sine", {"enabled": True}),
                ("toggle_sine", {"enabled": False}),
                ("set_single_motor", {"motorIdx": 0, "angleRad": 0.2}),
                ("reset_single_motors", {}),
                ("update_esp_hardware", {"runningIntervalUs": 1800, "f1UdpPort": 20778}),
                (
                    "update_hud_settings",
                    {
                        "checkinEnabled": True,
                        "operatingMode": "MESSE",
                        "leaderboardScope": "today",
                        "changeoverSec": 45,
                        "countOutLap": True,
                        "allowInvalidLapsInLeaderboard": False,
                        "autoEspStopOnComplete": True,
                        "overlayCountdownSec": 8,
                        "endScreenDurationSec": 12,
                    },
                ),
            ]
            for actionName, payload in actionSequence:
                actRes = testClient.post(
                    "/api/app/action",
                    json={"action": actionName, "payload": payload},
                    headers=headers,
                )
                assert actRes.status_code == 200, f"{actionName} failed: {actRes.text}"
                assert actRes.json()["status"] == "ok"

            assert stateData["settings"]["autoEspStopOnComplete"] is not None
            updatedSettings = actRes.json()["state"]["settings"]
            assert updatedSettings["changeoverSec"] == 45
            assert actRes.json()["state"]["mockF1ForceInvalid"] is True

            addReg = testClient.post(
                "/api/app/action",
                json={"action": "queue_add_driver", "payload": {"nickname": "MaxTester", "experiencePreset": "Intensiv / Racer", "isVip": False}},
                headers=headers,
            )
            addVip = testClient.post(
                "/api/app/action",
                json={"action": "queue_add_driver", "payload": {"nickname": "VipDriver", "experiencePreset": "Standard", "isVip": True}},
                headers=headers,
            )
            assert addReg.status_code == 200 and addVip.status_code == 200
            vipQueue = addVip.json()["state"]["public"]["waitingQueue"]
            assert vipQueue[0]["nickname"] == "VipDriver"
            vipId = vipQueue[0]["id"]
            regId = vipQueue[1]["id"]

            for rowAction, rowPayload in (
                ("queue_move_id", {"entryId": vipId, "direction": "down"}),
                ("queue_move_id", {"entryId": vipId, "direction": "up"}),
                ("queue_update_preset", {"entryId": vipId, "presetName": "Intensiv / Racer"}),
                ("queue_call_id", {"entryId": vipId}),
                ("queue_requeue_id", {"entryId": vipId}),
                ("queue_start_id", {"entryId": vipId}),
                ("queue_complete_id", {"entryId": vipId}),
                ("queue_noshow_id", {"entryId": regId}),
            ):
                rowRes = testClient.post(
                    "/api/app/action",
                    json={"action": rowAction, "payload": rowPayload},
                    headers=headers,
                )
                assert rowRes.status_code == 200, f"{rowAction} failed: {rowRes.text}"

            assert len(rowRes.json()["state"]["recentHistory"]) >= 1

            for maintAction in ("queue_gdpr_anonymize", "queue_reset_daily"):
                maintRes = testClient.post(
                    "/api/app/action",
                    json={"action": maintAction, "payload": {}},
                    headers=headers,
                )
                assert maintRes.status_code == 200, f"{maintAction} failed: {maintRes.text}"

            qrRes = testClient.get("/api/qr.png")
            assert qrRes.status_code == 200 and qrRes.headers["content-type"] == "image/png"

            csvExportRes = testClient.get("/api/admin/export.csv", headers=headers)
            assert csvExportRes.status_code == 200 and "VipDriver" in csvExportRes.text

            csvStartRes = testClient.post(
                "/api/app/action",
                json={"action": "toggle_csv_logging", "payload": {"enabled": True}},
                headers=headers,
            )
            assert csvStartRes.status_code == 200
            csvFile = csvStartRes.json()["state"]["studio"]["csv"]["path"]
            if csvFile:
                createdCsvPaths.append(csvFile)

            csvStopRes = testClient.post(
                "/api/app/action",
                json={"action": "toggle_csv_logging", "payload": {"enabled": False}},
                headers=headers,
            )
            assert csvStopRes.status_code == 200
            assert csvStopRes.json()["state"]["studio"]["csv"]["active"] is False

            cfgExport = testClient.get("/api/app/config.json", headers=headers)
            assert cfgExport.status_code == 200
            cfgJson = cfgExport.json()
            cfgJson["hardware"]["runningIntervalUs"] = 1850
            cfgJson["hardware"]["f1UdpPort"] = 0

            cfgImport = testClient.post("/api/app/config.json", json=cfgJson, headers=headers)
            assert cfgImport.status_code == 200
            assert cfgImport.json()["state"]["studio"]["hardware"]["runningIntervalUs"] == 1850

            with testClient.websocket_connect(f"/ws/app?admin_token={extractedToken}") as ws:
                firstMsg = ws.receive_json()
                assert firstMsg["type"] == "app_state"
                assert "studio" in firstMsg["data"]
    finally:
        hub.shutdown()
        db.close()
        for pathStr in createdCsvPaths:
            Path(pathStr).unlink(missing_ok=True)


def test_dualThemeSeparationAndWebHoloGlassUi(tmp_path, monkeypatch):
    """Verifies independent appTheme vs. webTheme persistence, Holo-Glass web CSS, and SSR/API sync."""
    import re
    from fastapi.testclient import TestClient

    db, _, webServer, hub = _setupHeadlessHubForTest(tmp_path, monkeypatch)

    try:
        with TestClient(webServer.app) as testClient:
            stylesRes = testClient.get("/static/styles.css")
            assert stylesRes.status_code == 200
            for cssToken in (
                "Outfit",
                "JetBrains Mono",
                "backdrop-filter",
                "body::before",
                "html.theme-oled",
                "theme-oled",
                "theme-racing-red",
                "theme-nordic-ice",
                "theme-esport-neon",
                "theme-industrial",
                "theme-light-auto",
            ):
                assert cssToken in stylesRes.text

            appPage = testClient.get("/app")
            assert appPage.status_code == 200
            for appMarker in ("web-theme-picker", "webThemeActiveBadge", "applyWebTheme", "theme-picker"):
                assert appMarker in appPage.text

            token = re.search(r'data-admin-token="([^"]+)"', appPage.text).group(1)
            headers = {"Authorization": f"Bearer {token}"}

            res = testClient.post(
                "/api/app/action",
                json={"action": "update_hud_settings", "payload": {"appTheme": "theme-racing-red", "webTheme": "theme-oled"}},
                headers=headers,
            )
            assert res.status_code == 200
            savedSettings = res.json()["state"]["settings"]
            assert savedSettings["appTheme"] == "theme-racing-red"
            assert savedSettings["webTheme"] == "theme-oled"

            for route in ("/tv", "/checkin", "/", "/legal/dsgvo"):
                page = testClient.get(route)
                assert page.status_code == 200
                assert '<html lang="de" class="theme-oled">' in page.text
                assert '<body class="theme-oled">' in page.text
                assert '<body class="theme-racing-red">' not in page.text

            controlCenterPage = testClient.get("/")
            for ccMarker in (
                "admin-kpi-strip",
                "adminSubLive",
                "adminSubMotion",
                "adminSubHistory",
                "ccSetSubMode",
                "ccSetSubTimers",
                "ccSetSubHud",
                "setWebTheme",
                "queueSearchInput",
                "settings-sticky-bar",
            ):
                assert ccMarker in controlCenterPage.text

            ticketCreate = testClient.post(
                "/api/checkin",
                json={"nickname": "ThemeRacer", "consentAccepted": True},
            )
            assert ticketCreate.status_code == 200
            tok = ticketCreate.json()["token"]

            ticketJson = testClient.get(f"/api/ticket/{tok}").json()
            assert ticketJson["webTheme"] == "theme-oled"

            ticketPage = testClient.get(f"/ticket/{tok}")
            assert ticketPage.status_code == 200
            assert '<html lang="de" class="theme-oled">' in ticketPage.text
            assert '<body class="theme-oled">' in ticketPage.text

            ccUpdate = testClient.put(
                "/api/admin/settings",
                json={"webTheme": "theme-racing-red"},
                headers=headers,
            )
            assert ccUpdate.status_code == 200
            assert ccUpdate.json()["webTheme"] == "theme-racing-red"
            assert '<body class="theme-racing-red">' in testClient.get("/tv").text

            sanitized = testClient.post(
                "/api/app/action",
                json={"action": "update_hud_settings", "payload": {"webTheme": "theme-injected<script>"}},
                headers=headers,
            )
            assert sanitized.status_code == 200
            assert sanitized.json()["state"]["settings"]["webTheme"] == ""
    finally:
        hub.shutdown()
        db.close()


def test_digitalTwinEmulatorAndDevSimRoutes(tmp_path, monkeypatch):
    """Verifies VirtualESP32 inductive homing physics, Pilz E-Stop latch, and /dev-sim Workbench APIs."""
    import re
    from fastapi.testclient import TestClient
    from controller.virtual_twin import IND_SENSOR_TRIGGER_RAD, VirtualEsp32Emulator

    emu = VirtualEsp32Emulator()
    assert emu.stateId == 8
    assert emu.isHomed is False

    # 1. Start homing -> drives upward to all 6 upper inductive sensors -> transits to RUNNING (state 5)
    emu.receiveCommand("CSTARTX")
    assert emu.stateId == 2
    for _ in range(180):
        emu.stepPhysics(0.03)
        if emu.stateId == 5:
            break
    assert emu.isHomed is True
    assert emu.stateId == 5
    assert all(abs(a - emu.normalPositionRad) < 0.02 for a in emu.actualAnglesRad)

    # 2. Pilz E-Stop mushroom latch -> cuts state to 9, drops isHomed, blocks START until twisted open
    emu.setEStopLatched(True)
    assert emu.stateId == 9
    assert emu.isHomed is False
    assert emu.pressStartButton() is False
    emu.setEStopLatched(False)
    assert emu.stateId == 0

    # 3. Inductive sensor fault injection pauses homing completion until fault clears
    emu.setSensorFault(1, True)
    emu.pressStartButton()
    for _ in range(100):
        emu.stepPhysics(0.03)
    assert emu.stateId == 2
    assert emu.isHomed is False
    assert emu.sensorStates[1] is False
    assert emu.actualAnglesRad[0] >= IND_SENSOR_TRIGGER_RAD - 0.03

    emu.setSensorFault(1, False)
    for _ in range(120):
        emu.stepPhysics(0.03)
        if emu.stateId == 5:
            break
    assert emu.isHomed is True
    assert emu.stateId == 5

    # 4. Stop-while-unhomed sequence: resets E-Stop so unhomed, CSTOPX homes up then parks at Base (-0.78)
    emu.setEStopLatched(True)
    emu.setEStopLatched(False)
    assert emu.isHomed is False
    emu.receiveCommand("CSTOPX")
    assert emu.goToBaseAfterHome is True
    for _ in range(200):
        emu.stepPhysics(0.03)
        if emu.stateId == 8:
            break
    assert emu.isHomed is True
    assert emu.stateId == 8
    assert all(abs(a - emu.basePositionRad) < 0.02 for a in emu.actualAnglesRad)

    # 5. FastAPI workbench route & Digital Twin API integration
    db, _, webServer, hub = _setupHeadlessHubForTest(tmp_path, monkeypatch)
    try:
        with TestClient(webServer.app) as testClient:
            devPage = testClient.get("/dev-sim")
            assert devPage.status_code == 200
            for marker in ("devSimRoot", "dev_simulator.js", "initialAppState"):
                assert marker in devPage.text

            appPage = testClient.get("/app")
            assert appPage.status_code == 200
            for marker in ("tabDevSim", "devSimRoot", "dev_simulator.js"):
                assert marker in appPage.text

            token = re.search(r'data-admin-token="([^"]+)"', devPage.text).group(1)
            headers = {"Authorization": f"Bearer {token}"}

            bridgeRes = testClient.post(
                "/api/dev-sim/action",
                json={"subAction": "set_coupling_mode", "mode": "BRIDGE"},
                headers=headers,
            )
            assert bridgeRes.status_code == 200
            assert bridgeRes.json()["twin"]["couplingMode"] == "BRIDGE"
            assert webServer.serialClient.isConnected is True

            recStart = testClient.post(
                "/api/dev-sim/action",
                json={"subAction": "recorder_toggle", "active": True},
                headers=headers,
            )
            assert recStart.status_code == 200
            assert recStart.json()["twin"]["recorder"]["active"] is True

            telemRes = testClient.post(
                "/api/dev-sim/action",
                json={"subAction": "set_interactive_telemetry", "gLong": -2.5, "gLat": 1.8, "active": True},
                headers=headers,
            )
            assert telemRes.status_code == 200
            pipe = telemRes.json()["twin"]["pipeline"]
            assert pipe["rawTelemetry"]["gLong"] == -2.5
            assert len(pipe["stepperOutput"]["cmdAnglesRad"]) == 6

            estopRes = testClient.post(
                "/api/dev-sim/action",
                json={"subAction": "cabinet_estop", "latched": True},
                headers=headers,
            )
            assert estopRes.status_code == 200
            assert estopRes.json()["twin"]["esp"]["stateId"] == 9

            csvRes = testClient.get("/api/dev-sim/export.csv", headers=headers)
            assert csvRes.status_code == 200
            assert "cmdM1" in csvRes.text and "indSensors" in csvRes.text

            jsonRes = testClient.get("/api/dev-sim/export.json", headers=headers)
            assert jsonRes.status_code == 200
            assert jsonRes.json()["sampleCount"] >= 1

            # Verify live external F1 telemetry mirrors into Digital Twin when own generator is paused
            from controller.games.f1_mock_sender import buildF1MotionPacket

            testClient.post(
                "/api/dev-sim/action",
                json={"subAction": "cabinet_estop", "latched": False},
                headers=headers,
            )
            testClient.post(
                "/api/dev-sim/action",
                json={"subAction": "set_generator_mode", "active": False},
                headers=headers,
            )
            webServer.f1Module._isRunning = True
            webServer.f1Module.injectPacket(buildF1MotionPacket(gLat=2.1, gLong=-1.9, gVert=0.5))
            webServer._ensureDigitalTwin().step(0.03)
            syncedSnap = testClient.get("/api/dev-sim/state", headers=headers).json()
            assert round(syncedSnap["generator"]["gLat"], 1) == 2.1
            assert round(syncedSnap["generator"]["gLong"], 1) == -1.9
    finally:
        hub.shutdown()
        db.close()


def test_multiGameTelemetryAdaptersAndStudioSwitch(tmp_path):
    """Verifies ACC, EA Sports WRC, Generic UDP adapters and hot game switching in Studio."""
    import json as _json
    import struct as _struct
    from controller.games import (
        AccTelemetryModule,
        GenericUdpTelemetryModule,
        WrcTelemetryModule,
        createTelemetryModule,
    )
    from controller.gui.app_window import SimulatorControlCenterApp
    from controller.config import MotionTuningConfig

    kin = StewartKinematics(MotionTuningConfig())
    serialSpy = SpySerialClient()

    assert isinstance(createTelemetryModule("F1 24", kin, serialSpy), F1TelemetryModule)
    accMod = createTelemetryModule("Assetto Corsa Competizione", kin, serialSpy)
    wrcMod = createTelemetryModule("EA Sports WRC", kin, serialSpy)
    genMod = createTelemetryModule("Generic UDP JSON", kin, serialSpy)
    assert isinstance(accMod, AccTelemetryModule)
    assert isinstance(wrcMod, WrcTelemetryModule)
    assert isinstance(genMod, GenericUdpTelemetryModule)

    # Generic UDP JSON adapter parses motion + world coords
    genPayload = _json.dumps({
        "gLong": -1.5,
        "gLat": 1.2,
        "gVert": 0.4,
        "speedKmh": 185,
        "gear": 5,
        "rpm": 9500,
        "worldX": 120.5,
        "worldZ": -84.2,
        "lapDistM": 640.0,
    }).encode("utf-8")
    genMod.setMotionStreaming(True)
    genMod.injectPacket(genPayload)
    snapGen = genMod.getSnapshot()
    assert snapGen.speedKmh == 185
    assert snapGen.gear == 5
    assert abs(snapGen.worldX - 120.5) < 0.01
    assert len(serialSpy.sentAngles) >= 1

    # EA Sports WRC 66-float binary packet parses speed (m/s -> km/h), world pos & point-to-point flag
    floats = [0.0] * 66
    floats[4] = 15.0     # worldX
    floats[5] = 2.0      # worldY
    floats[6] = -30.0    # worldZ
    floats[7] = 25.0     # xv -> 90 km/h
    floats[33] = 4.0     # gear
    floats[34] = 1.05    # gLat in G
    floats[35] = -1.15   # gLong in G
    floats[37] = 650.0   # RPM * 10 = 6500
    wrcPacket = _struct.pack("<66f", *floats)
    wrcMod.setMotionStreaming(True)
    wrcMod.injectPacket(wrcPacket)
    snapWrc = wrcMod.getSnapshot()
    assert snapWrc.isPointToPointStage is True
    assert snapWrc.speedKmh == 90
    assert snapWrc.gear == 4
    assert abs(snapWrc.gLat - 1.05) < 0.05

    # ACC JSON fallback parses telemetry cleanly
    accPayload = _json.dumps({
        "gLong": 0.8,
        "gLat": -1.4,
        "speedKmh": 210,
        "gear": 4,
        "rpm": 7200,
        "surfaceRumble": 0.35,
    }).encode("utf-8")
    accMod.injectPacket(accPayload)
    snapAcc = accMod.getSnapshot()
    assert snapAcc.speedKmh == 210
    assert abs(snapAcc.surfaceRumble - 0.35) < 0.01

    # Studio game switch cleanly updates selectedGame and telemetry adapter
    cfgPath = tmp_path / "sim_cfg.json"
    prof = ProfileManager(configPath=str(cfgPath))
    studio = SimulatorControlCenterApp(profileManager=prof, serialClient=serialSpy)
    assert studio.setActiveGame("EA Sports WRC") == "EA Sports WRC"
    assert isinstance(studio._activeTelemetryModule, WrcTelemetryModule)
    assert studio.setActiveGame("F1 24") == "F1 24"
    assert studio._activeTelemetryModule is studio._f1Module


def test_antiOscillationAntiPogoWashoutAndPresetSpeeds(tmp_path):
    """Verifies kids pendulum damping, throttle pumping damping, washout decay, and preset motor speeds."""
    from controller.config import MotionTuningConfig
    from controller.web.database import QueueDatabaseManager

    # 1. Anti-Oscillation dampens rapid left/right steering reversals while leaving normal turns untouched
    tuning = MotionTuningConfig()
    tuning.fromDict({
        "antiOscillationEnabled": True,
        "oscillationReversalThreshold": 3,
        "oscillationWindowSec": 2.0,
        "oscillationDampingPct": 0.35,
        "antiPogoEnabled": True,
        "pogoReversalThreshold": 3,
        "pogoDampingPct": 0.45,
        "washoutEnabled": False,
        "softRampEnabled": False,
        "speedScalingEnabled": False,
    })
    # Compare rapid steering reversals with vs without Anti-Oscillation
    kinRaw = StewartKinematics(MotionTuningConfig())
    kinRaw._tuning.fromDict({"antiOscillationEnabled": False, "softRampEnabled": False, "speedScalingEnabled": False})
    kin = StewartKinematics(tuning)
    now = time.monotonic()
    kin.updateDynamicContext(speedKmh=120, revLightsPercent=50)
    kin.convertTelemetryToPose(0.0, 2.0, 0.0, nowTs=now)
    assert kin.getFilterDiagnostics()["latDampingPct"] == 100

    # Inject >=5 rapid reversals in < 0.8s
    for idx, gVal in enumerate((1.5, -1.5, 1.5, -1.5, 1.5, -1.5, 1.5)):
        kin.updateDynamicContext(speedKmh=120, revLightsPercent=55)
        oscPose = kin.convertTelemetryToPose(0.0, gVal, 0.0, nowTs=now + (idx + 1) * 0.08)
        rawPose = kinRaw.convertTelemetryToPose(0.0, gVal, 0.0, nowTs=now + (idx + 1) * 0.08)

    diag = kin.getFilterDiagnostics()
    assert diag["latDampingPct"] < 65
    assert diag["oscillationActive"] is True
    assert abs(oscPose.rollDeg) < abs(rawPose.rollDeg) * 0.75

    # 2. Anti-Pogo dampens rapid throttle/brake reversals while preserving single heavy brake dive
    kinPogo = StewartKinematics(tuning)
    kinRawPogo = StewartKinematics(MotionTuningConfig())
    kinRawPogo._tuning.fromDict({"antiPogoEnabled": False, "softRampEnabled": False, "speedScalingEnabled": False})
    kinPogo.updateDynamicContext(speedKmh=220, revLightsPercent=80)
    kinPogo.convertTelemetryToPose(-2.5, 0.0, 0.0, nowTs=now)
    assert kinPogo.getFilterDiagnostics()["longDampingPct"] == 100

    for idx, gLon in enumerate((2.0, -2.0, 2.0, -2.0, 2.0, -2.0, 2.0)):
        kinPogo.updateDynamicContext(speedKmh=100, revLightsPercent=45)
        pogoPose = kinPogo.convertTelemetryToPose(gLon, 0.0, 0.0, nowTs=now + (idx + 1) * 0.08)
        rawPogoPose = kinRawPogo.convertTelemetryToPose(gLon, 0.0, 0.0, nowTs=now + (idx + 1) * 0.08)
    assert kinPogo.getFilterDiagnostics()["longDampingPct"] < 70
    assert kinPogo.getFilterDiagnostics()["pogoActive"] is True
    assert abs(pogoPose.pitchDeg) < abs(rawPogoPose.pitchDeg) * 0.80

    # 3. Washout filter gradually decays sustained constant lateral sway displacement toward center
    washTuning = MotionTuningConfig()
    washTuning.fromDict({"washoutEnabled": True, "washoutDecayHz": 0.9, "softRampEnabled": False, "smoothingAlpha": 1.0})
    kinWash = StewartKinematics(washTuning)
    kinWash.updateDynamicContext(speedKmh=150, revLightsPercent=60)
    initialSwayCm = abs(kinWash.convertTelemetryToPose(0.0, 2.0, 0.0, nowTs=now).swayCm)
    decayedSwayCm = initialSwayCm
    for idx in range(1, 30):
        decayedSwayCm = abs(kinWash.convertTelemetryToPose(0.0, 2.0, 0.0, nowTs=now + idx * 0.12).swayCm)
    assert decayedSwayCm < initialSwayCm

    # 4. Per-preset motor runningIntervalUs & WebServer live protection toggles
    cfgPath = tmp_path / "preset_speed_cfg.json"
    prof = ProfileManager(configPath=str(cfgPath))
    serialSpy = SpySerialClient()
    prof.selectPreset("Sanft / Besucher")
    assert prof.hardware.runningIntervalUs == 3800
    prof.selectPreset("Ferner Modus")
    assert prof.hardware.runningIntervalUs == 2200

    db = QueueDatabaseManager(dbPath=str(tmp_path / "phase1.db"))
    try:
        ws = HexaDriveWebServer(dbManager=db, profileManager=prof, serialClient=serialSpy)
        desktopAppHtml = open("controller/web/templates/desktop_app.html", encoding="utf-8").read()
        controlCenterHtml = open("controller/web/templates/control_center.html", encoding="utf-8").read()
        assert "tune_runningIntervalUs" in desktopAppHtml
        assert "oscStatusBadge" in desktopAppHtml
        assert "motionAntiOscToggle" in controlCenterHtml

        prof.applyLiveOverride(
            antiOscillationEnabled=False,
            washoutEnabled=True,
            runningIntervalUs=1800,
        )
        snap = ws.getMotionSnapshot()
        assert snap["antiOscillationEnabled"] is False
        assert snap["washoutEnabled"] is True
        assert snap["runningIntervalUs"] == 1800
        assert snap["runningSpeedDegPerSec"] == 50.0
    finally:
        db.close()


def test_trackMapBuilderConsensusGhostZoomAndRecordBanner(tmp_path, monkeypatch):
    """Verifies multi-ride 2D track-map learning, 25m outlier rejection, record ghost & TV broadcast hooks."""
    import math as _math
    from controller.games.base_game import TelemetrySnapshot
    from controller.track_map_builder import TrackMapBuilder
    from controller.web.database import QueueDatabaseManager

    db = QueueDatabaseManager(dbPath=str(tmp_path / "phase2.db"))
    try:
        builder = TrackMapBuilder(dbManager=db)
        track = "Red Bull Ring (Spielberg)"

        # Build Ride 1 & Ride 2 cleanly around a circle (300m x 200m)
        for lap in (1, 2):
            for step in range(40):
                ang = (step / 40.0) * 6.28318
                snap = TelemetrySnapshot(
                    isConnected=True,
                    trackName=track,
                    lapDistance=step * 100.0,
                    currentLapTimeMs=step * 1800,
                    currentLapNum=lap,
                    worldX=300.0 * _math.cos(ang),
                    worldZ=200.0 * _math.sin(ang),
                    trackLengthMeters=4000.0,
                    speedKmh=215,
                    gear=5,
                    throttle=0.92,
                    sector1Ms=24100 if step >= 15 else 0,
                    bestSector1Ms=24500,
                )
                builder.ingestTelemetry(snap, activeTrack=track, driverNickname="Lena", deltaMs=-180)
            builder.commitCompletedLap(trackName=track, nickname="Lena", lapTimeMs=74200 if lap == 1 else 72500, isValid=True)

        # Ride 3 off-track excursion (> 25m away on bucket 500m -> bucket idx 50) should be rejected
        bucket50 = builder._bucketsByTrack[track][50]
        beforeX = bucket50[0]
        outlierSnap = TelemetrySnapshot(
            isConnected=True,
            trackName=track,
            lapDistance=505.0,
            currentLapTimeMs=9000,
            currentLapNum=3,
            worldX=beforeX + 85.0,
            worldZ=bucket50[1] + 85.0,
            trackLengthMeters=4000.0,
            speedKmh=180,
        )
        builder.ingestTelemetry(outlierSnap, activeTrack=track, driverNickname="Lena", deltaMs=-120)
        assert abs(builder._bucketsByTrack[track][50][0] - beforeX) < 1.0

        # Verify persistence reload & ghost promotion + battle zoom flag
        reloaded = TrackMapBuilder(dbManager=db)
        reloaded._ensureTrackLoaded(track)
        assert reloaded._metaByTrack[track]["rideCount"] == 2
        assert reloaded._ghostByTrack[track]["lapTimeMs"] == 72500
        assert reloaded._ghostByTrack[track]["nickname"] == "Lena"

        liveFrame = reloaded.ingestTelemetry(
            TelemetrySnapshot(
                isConnected=True,
                trackName=track,
                lapDistance=1200.0,
                currentLapTimeMs=21600,
                currentLapNum=1,
                speedKmh=245,
                gear=6,
                sector1Ms=23800,
                bestSector1Ms=24000,
            ),
            activeTrack=track,
            driverNickname="Paul",
            deltaMs=-120,
        )
        assert liveFrame["battleZoomActive"] is True
        assert liveFrame["zoomWindow"]["spanMeters"] == 120.0
        assert liveFrame["sectors"]["s1Color"] == "purple"
        assert liveFrame["ghostDot"]["label"] == "Lena"

        # Verify record celebration banner on #1 leaderboard entry & HTML template hooks
        db.createCheckinEntry(nickname="MaxRekord", experiencePreset="Standard", consentAccepted=True)
        db.startDriverSession(None)
        db.completeDriverSession(None, bestLapMs=71200, lapCount=2, validLaps=1, isValidLap=True)
        pub = db.getPublicState()
        assert pub["recordCelebration"] is not None
        assert pub["recordCelebration"]["nickname"] == "MaxRekord"

        tvHtml = open("controller/web/templates/tv_fullscreen.html", encoding="utf-8").read()
        assert "tvTrackMapCanvas" in tvHtml
        assert "tvRecordBanner" in tvHtml
        assert "track_map_renderer.js" in tvHtml

        appHtml = open("controller/web/templates/desktop_app.html", encoding="utf-8").read()
        assert "dashTrackMapCanvas" in appHtml
        assert "dashTrackRecBadge" in appHtml

        appJs = open("controller/web/static/desktop_app.js", encoding="utf-8").read()
        assert "dashTrackRecBadge" in appJs

        ccHtml = open("controller/web/templates/control_center.html", encoding="utf-8").read()
        assert "ccPubTrackCanvas" in ccHtml

        # Verify reset clears learned layout
        ws = HexaDriveWebServer(dbManager=db, serialClient=SpySerialClient())
        ws._dispatchAppAction("reset_track_map", {"trackName": track})
        assert ws.trackMapBuilder._metaByTrack[track]["rideCount"] == 0

        # Verify automatic 2D Track-Map & #1 Ghost recording in FREE_PLAY mode without Queue session
        freeTrack = "Autodromo Nazionale Monza"
        engine = ws._ensureSessionEngine()
        monkeypatch.setattr(engine.f1Module, "startBackground", lambda **kw: None)
        engine.enterFreePlayMode()
        assert db.getAllSettings()["operatingMode"] == "FREE_PLAY"
        assert engine.phase == SessionPhase.IDLE

        liveSnap = {"val": None}
        monkeypatch.setattr(engine.f1Module, "getSnapshot", lambda: liveSnap["val"])

        for step in range(25):
            ang = (step / 25.0) * 6.28318
            liveSnap["val"] = TelemetrySnapshot(
                isConnected=True,
                trackName=freeTrack,
                trackLengthMeters=5793.0,
                lapDistance=step * 210.0,
                currentLapTimeMs=step * 2700,
                currentLapNum=1,
                worldX=420.0 * _math.cos(ang),
                worldZ=240.0 * _math.sin(ang),
                speedKmh=260,
                gear=7,
                throttle=1.0,
            )
            engine.tickOnce()

        # Crossing finish line into Lap 2 auto-commits learned segments and promotes #1 Free-Play Ghost
        liveSnap["val"] = TelemetrySnapshot(
            isConnected=True,
            trackName=freeTrack,
            trackLengthMeters=5793.0,
            lapDistance=25.0,
            currentLapTimeMs=250,
            lastLapTimeMs=70500,
            currentLapNum=2,
            worldX=420.0,
            worldZ=0.0,
            speedKmh=295,
            gear=8,
            throttle=1.0,
        )
        engine.tickOnce()

        assert db.getAllSettings()["activeTrack"] == freeTrack
        assert ws.trackMapBuilder._metaByTrack[freeTrack]["rideCount"] >= 1
        savedLayout = db.loadTrackLayout(freeTrack)
        assert savedLayout is not None
        assert len(savedLayout.get("buckets", {})) >= 20
        savedGhost = db.loadTrackGhost(freeTrack)
        assert savedGhost is not None
        assert savedGhost["lapTimeMs"] == 70500
        assert savedGhost["nickname"] == "Free-Play"

        # Also confirm headless supervisor scheduleAppTelemetryBroadcast feeds TrackMap when no UI client is attached
        assert not ws.wsHub.hasAppClients
        liveSnap["val"] = TelemetrySnapshot(
            isConnected=True,
            trackName=freeTrack,
            trackLengthMeters=5793.0,
            lapDistance=235.0,
            currentLapTimeMs=3100,
            currentLapNum=2,
            worldX=390.0,
            worldZ=95.0,
            speedKmh=255,
        )
        ws.scheduleAppTelemetryBroadcast()
        assert ws.trackMapBuilder._lastSnapshot["recordingActive"] is True
        assert ws.trackMapBuilder._lastSnapshot["activeDot"]["label"] == "Free-Play"
    finally:
        db.close()


def test_tournamentAllModesBracketHotSeatGhostAndShareCard(tmp_path):
    """Verifies standalone TURNIER mode, all 6 formats, Hot-Seat Ghost Duel, Re-Run, Podium & Share-Card."""
    from controller.web.database import QueueDatabaseManager
    from controller.web.share_card import ShareCardGenerator

    db = QueueDatabaseManager(dbPath=str(tmp_path / "phase3.db"))
    try:
        ws = HexaDriveWebServer(dbManager=db, serialClient=SpySerialClient())
        eng = ws.tournamentEngine

        # 1. Quali + K.O. Bracket with 3 drivers -> auto-generates 4-slot bracket with 1 BYE
        resCreate = ws._dispatchAppAction(
            "tournament_create",
            {
                "name": "HTL Meisterschaft",
                "format": "QUALI_KO",
                "bracketSize": 4,
                "lockedPreset": "Intensiv / Racer",
                "trackLimitRule": "PENALTY_2S",
                "requireTeam": True,
                "activateMode": True,
            },
        )
        assert "HTL Meisterschaft" in resCreate["message"]
        assert db.getAllSettings()["operatingMode"] == "TURNIER"

        p1 = eng.registerParticipant("Lukas", teamName="4AHET", schoolClass="4AHET")
        eng.registerParticipant("Mia", teamName="4BHET", schoolClass="4BHET")
        eng.registerParticipant("Noah", teamName="4AHET", schoolClass="4AHET")
        assert p1["token"].startswith("trn_")

        # Run qualifying for all 3 players (+2s penalty when invalid!)
        for nick, lapStr, valid in (("Lukas", "1:12.000", True), ("Mia", "1:11.500", False), ("Noah", "1:13.200", True)):
            step = eng.startNextTournamentStep()
            assert step["action"] == "START_HEAT"
            assert step["lockedPreset"] if "lockedPreset" in step else step["heat"]["lockedPreset"] == "Intensiv / Racer"
            eng.submitActiveRunResult(lapTimeStr=lapStr, isValid=valid)

        # Mia's 1:11.500 invalid got +2.0s -> 1:13.500, so seeding order: #1 Lukas (72s), #2 Noah (73.2s), #3 Mia (73.5s)
        state = eng.generateBracketOrAdvance()
        assert state["status"] == "BRACKET"
        assert len(state["rounds"]) == 2  # Halbfinale + Finale
        assert state["participants"][0]["nickname"] == "Lukas"
        assert len(state["teamStandings"]) >= 1

        # 2. Hot-Seat Ghost Duel in Semifinal #2 (Player A Noah sets Ghost, Player B Mia races vs Noah's ghost)
        ws._dispatchAppAction("tournament_start_next", {})
        assert eng._activeHeat["activeSlot"] == "A"
        eng.submitActiveRunResult(lapTimeMs=73100, isValid=True, ghostTrace={"10": {"ms": 1800}, "50": {"ms": 9500}})

        # Before Player B finishes, check Re-Run works cleanly
        matchId = eng.getPublicTournamentState()["rounds"][0]["matches"][1]["id"]
        eng.rerunMatch(matchId)
        assert eng.getPublicTournamentState()["rounds"][0]["matches"][1]["playerA"]["lapFormatted"] == "--:--.---"

        # Now complete Semifinal Player A + Player B (Ghost Duel) + Final
        eng.startNextTournamentStep()
        eng.submitActiveRunResult(lapTimeMs=72900, isValid=True, ghostTrace={"10": {"ms": 1750}, "50": {"ms": 9400}})
        eng.startNextTournamentStep()
        assert eng._activeHeat["activeSlot"] == "B"
        assert eng.getActiveOpponentGhost() is not None
        assert eng.getActiveOpponentGhost()["lapTimeMs"] == 72900
        eng.submitActiveRunResult(lapTimeMs=73800, isValid=True)

        # Final match: Lukas vs Noah
        eng.startNextTournamentStep()
        eng.submitActiveRunResult(lapTimeMs=71400, isValid=True)
        eng.startNextTournamentStep()
        finalState = eng.submitActiveRunResult(lapTimeMs=72200, isValid=True)
        assert finalState["status"] == "FINISHED"
        assert finalState["podium"][0]["nickname"] == "Lukas"

        # Verify Podium Share-Card PNG renders cleanly with GOLD placement banner
        champTicket = eng.getParticipantTicketPayload(p1["token"])
        assert champTicket["tournamentPlacement"] == 1
        pngBytes = ShareCardGenerator.renderShareCardPng(champTicket, webTheme="theme-racing-red")
        assert pngBytes[:4] == b"\x89PNG"

        # 3. Verify remaining formats instantiate & run cleanly (DIRECT_KO, TIME_ATTACK, TEAM_CUP, ELIMINATOR, KING_OF_THE_HILL)
        for fmt in ("DIRECT_KO", "TIME_ATTACK", "TEAM_CUP", "ELIMINATOR", "KING_OF_THE_HILL"):
            eng.createTournament(name=f"Cup-{fmt}", format=fmt, activateMode=False)
            eng.registerParticipant("Alpha", teamName="A")
            eng.registerParticipant("Beta", teamName="B")
            st = eng.generateBracketOrAdvance()
            assert st["format"] == fmt

        # 4. Verify UI templates carry Tournament & SVG Bracket hooks
        for path, marker in (
            ("controller/web/templates/desktop_app.html", "tabTournament"),
            ("controller/web/templates/tv_fullscreen.html", "tvTournamentSection"),
            ("controller/web/templates/checkin.html", "trnExtraFields"),
            ("controller/web/templates/control_center.html", "TURNIER"),
        ):
            assert marker in open(path, encoding="utf-8").read()
    finally:
        db.close()


def test_operatorToolsPausePreflightStatsAndDigitalTwinReplay(tmp_path):
    """Verifies variable Pause Timer, 10s Pre-Flight Check, Watchdog, Arrived Ping, Skip-Next, Live Edit, Stats & Twin 2.0."""
    from controller.web.database import QueueDatabaseManager

    db = QueueDatabaseManager(dbPath=str(tmp_path / "phase4.db"))
    try:
        ws = HexaDriveWebServer(dbManager=db, serialClient=SpySerialClient())

        # 1. Variable Pause Timer (15 min -> adjust +5 -> check status & block check-in when disallowed -> end pause)
        pRes = ws._dispatchAppAction(
            "set_pause",
            {"active": True, "durationMinutes": 15, "reason": "Mittagspause", "allowCheckin": False},
        )
        assert "Standpause aktiv" in pRes["message"]
        pStat = db.getPauseStatus()
        assert pStat["active"] is True
        assert 850 <= pStat["remainingSec"] <= 905
        ws._dispatchAppAction("adjust_pause", {"deltaMinutes": 5})
        assert db.getPauseStatus()["remainingSec"] >= 1150

        # Check-in blocked while allowCheckinDuringPause is False
        try:
            db.createCheckinEntry(nickname="BlockedVisitor", consentAccepted=True)
            assert False, "Expected QueueError during disallowed pause"
        except Exception as exc:
            assert "Standpause aktiv" in str(exc)

        ws._dispatchAppAction("set_pause", {"active": False, "durationMinutes": 0})
        assert db.getPauseStatus()["active"] is False

        # 2. Arrived at Stand ping + 1-click Skip & Load Next + Live Nick/Preset edit + Daily Stats
        e1 = db.createCheckinEntry(nickname="AnnaOne", consentAccepted=True)
        e2 = db.createCheckinEntry(nickname="BenTwo", consentAccepted=True)
        db.callDriverById(e1["id"])
        arrived = db.markTicketArrivedByToken(e1["token"])
        assert arrived["arrivedAtStand"] is True

        skipped = ws._dispatchAppAction("skip_and_next", {"entryId": e1["id"]})
        assert "BenTwo" in skipped["message"]

        edited = ws._dispatchAppAction(
            "update_driver_live",
            {"entryId": e2["id"], "nickname": "BenRenamed", "experiencePreset": "Intensiv / Racer"},
        )
        assert "BenRenamed" in edited["message"]

        db.startDriverSession(e2["id"])
        db.completeDriverSession(e2["id"], bestLapMs=73450, lapCount=3, validLaps=3, isValidLap=True)
        stats = db.getExpandedDailyStats()
        assert stats["completedDrivers"] == 1
        assert stats["totalLaps"] == 3
        assert stats["totalDistanceKm"] > 12.0

        # 3. 10s Guided Pre-Flight Systemcheck + Watchdog
        pf = ws._dispatchAppAction("run_preflight", {"executeManeuver": True})["preFlight"]
        assert pf["status"] == "AWAITING_OPERATOR_CONFIRM"
        assert len(pf["checks"]) == 6
        ws._dispatchAppAction("confirm_preflight", {})
        assert ws._preFlightState["status"] == "PASSED"
        assert ws.getWatchdogSnapshot()["healthy"] is True

        # 4. Digital Twin 2.0: Multi-Game Autopilot, CSV Replay (0.25x..2.0x), Ghost Angles & Step-Loss Diagnostics
        twin = ws._ensureDigitalTwin()
        resGp = twin.handleAction("set_game_profile", {"gameProfile": "EA Sports WRC"})
        assert resGp["twin"]["gameProfile"] == "EA Sports WRC"

        resRep = twin.handleAction(
            "load_csv_replay",
            {"csvText": "gLong,gLat,gVert,speedKmh\n-1.5,1.2,0.4,195\n1.0,-0.8,0.1,210\n"},
        )
        assert resRep["twin"]["replay"]["active"] is True
        assert resRep["twin"]["replay"]["totalFrames"] == 2
        resSpd = twin.handleAction("replay_control", {"speed": 2.0, "active": True})
        assert resSpd["twin"]["replay"]["speed"] == 2.0
        assert len(resSpd["twin"]["pipeline"]["stepperOutput"]["rawAnglesRad"]) == 6
        assert "utilizationPct" in resSpd["twin"]["pipeline"]["stepperDiagnostics"]

        twin.handleAction("save_custom_scenario", {"name": "HarshCurb"})
        assert "HarshCurb" in twin.getSnapshot()["customScenarios"]
        twin.stop()

        # 5. Verify Skills & Docs + UI markers
        assert "tvPauseBanner" in open("controller/web/templates/tv_fullscreen.html", encoding="utf-8").read()
        assert "arrivedStandBtn" in open("controller/web/templates/ticket.html", encoding="utf-8").read()
        assert "pauseCountdownLbl" in open("controller/web/templates/desktop_app.html", encoding="utf-8").read()
        assert "twinOscilloscopeCanvas" in open("controller/web/static/dev_simulator.js", encoding="utf-8").read()
        assert "IGameTelemetrySource" in open(".agent/skills/hexadrive-game-integration/SKILL.md", encoding="utf-8").read()
        assert "90.000" in open("docs/09_Multi_Game_Turnier_und_Operator_Handbuch.md", encoding="utf-8").read()
    finally:
        db.close()


def test_webserverStartupResilienceTutorialAndFeatureCatalog(tmp_path, monkeypatch):
    """Verifies JS/template bugfixes, server startInBackground readiness, 18-step tutorial, and feature docs."""
    import inspect
    from controller.web.database import QueueDatabaseManager

    # 1. dev_simulator.js pipe declaration & token export links + desktop_app.js decoupled error handling
    devSimJs = open("controller/web/static/dev_simulator.js", encoding="utf-8").read()
    assert "const pipe = twin.pipeline || {};" in devSimJs
    assert "/api/dev-sim/export.csv${tokenQuery}" in devSimJs
    assert "/api/dev-sim/export.json${tokenQuery}" in devSimJs

    appJs = open("controller/web/static/desktop_app.js", encoding="utf-8").read()
    assert "setServerConnectionStatus" in appJs
    assert "window.HexaTutorial && window.HexaTutorial.isActive()" in appJs

    # 2. ticket.html escapeHtml & tv_fullscreen.html unique IDs
    ticketHtml = open("controller/web/templates/ticket.html", encoding="utf-8").read()
    assert "function escapeHtml(" in ticketHtml
    tvHtml = open("controller/web/templates/tv_fullscreen.html", encoding="utf-8").read()
    assert tvHtml.count('id="tvLeaderboardCard"') == 1
    assert 'id="tvQueueCard"' in tvHtml

    # 3. Interactive Tutorial JS & Settings trigger + clean header & relocated 2D Track-Map + 1-PC Test Lab
    tutJs = open("controller/web/static/app_tutorial.js", encoding="utf-8").read()
    assert "window.HexaTutorial" in tutJs or "global.HexaTutorial" in tutJs
    assert tutJs.count("tab: ") >= 15
    assert "messeSubTrackMap" in tutJs
    appHtml = open("controller/web/templates/desktop_app.html", encoding="utf-8").read()
    assert "/static/app_tutorial.js?v=" in appHtml
    assert "startTutorialBtn" in appHtml
    assert "headerStatusSummaryBtn" in appHtml
    assert "headerStatusPopover" in appHtml
    assert 'id="headerTutorialBtn"' not in appHtml
    assert "setSubTestLab" in appHtml
    assert "demoVirtualPhonesList" in appHtml
    assert "clear_demo_data" in appHtml
    assert appHtml.count('id="dashHeroCardsGrid"') == 1
    # Verify dashTrackMapCard sits inside #messeSubTrackMap and NOT inside #tabDashboard,
    # and headerStatusPopover sits inside #setSubAutomation (never unfolding inside #app-header)
    headerSection = appHtml.split('<header id="app-header">')[1].split("</header>")[0]
    assert 'id="headerStatusPopover"' not in headerSection
    dashSection = appHtml.split('<section id="tabDashboard"')[1].split("</section>")[0]
    messeSection = appHtml.split('<section id="tabMesse"')[1].split("</section>")[0]
    settingsAutoSection = appHtml.split('id="setSubAutomation"')[1].split('id="setSubBackup"')[0]
    assert 'id="headerStatusPopover"' in settingsAutoSection
    assert 'id="dashTrackMapCard"' not in dashSection
    assert 'id="dashTrackMapCard"' in messeSection and "messeSubTrackMap" in messeSection

    # 4. startInBackground readiness wait + /api/admin/state includes trackMap & tournament
    sig = inspect.signature(HexaDriveWebServer.startInBackground)
    assert "waitReadySec" in sig.parameters
    serverPy = open("controller/web/server.py", encoding="utf-8").read()
    assert 'state["trackMap"] = self.getTrackMapSnapshot()' in serverPy
    assert 'state["tournament"] = self.tournamentEngine.getPublicTournamentState()' in serverPy

    # 5. Master feature directory + 1-PC test guide exist & are linked from docs/README.md and README.md
    featDoc = open("docs/10_Alle_Features_Gesamtverzeichnis.md", encoding="utf-8").read()
    assert "Interaktives 18-Schritte App-Tutorial" in featDoc
    assert "11_Komplett_Test_Guide_Ohne_Handys.md" in open("docs/README.md", encoding="utf-8").read()
    assert "10_Alle_Features_Gesamtverzeichnis.md" in open("docs/README.md", encoding="utf-8").read()
    assert "11_Komplett_Test_Guide_Ohne_Handys.md" in open("README.md", encoding="utf-8").read()

    # 6. Verify control_hub preserves TURNIER mode + theme-adaptive brand assets (SVG/PNG/ICO/Manifest) + 1-PC demo seeders
    hubPy = open("controller/gui/control_hub.py", encoding="utf-8").read()
    assert 'if modeNow == "FREE_PLAY":' in hubPy
    assert "elapsed >= 5.0" in hubPy
    assert "applyWindowThemeOnWindows" in hubPy

    from fastapi.testclient import TestClient

    dbDemo = QueueDatabaseManager(dbPath=str(tmp_path / "demo_lab.db"))
    try:
        wsDemo = HexaDriveWebServer(dbManager=dbDemo, serialClient=SpySerialClient())
        with TestClient(wsDemo.app) as client:
            assert "image/svg+xml" in client.get("/api/app/logo.svg?theme=theme-racing-red").headers["content-type"]
            pngRes = client.get("/api/app/icon.png?theme=theme-oled&size=64")
            assert pngRes.status_code == 200 and pngRes.content[:4] == b"\x89PNG"
            icoRes = client.get("/favicon.ico?theme=theme-industrial")
            assert icoRes.status_code == 200 and icoRes.content[:4] == b"\x00\x00\x01\x00"
            manRes = client.get("/api/app/manifest.webmanifest?theme=theme-nordic-ice")
            assert manRes.status_code == 200 and manRes.json()["theme_color"] == "#071022"

        rQueue = wsDemo._dispatchAppAction("seed_demo_queue", {})
        assert "Demo-Besucher" in rQueue["message"]
        assert len(dbDemo.getPublicState()["waitingQueue"]) >= 4

        rMap = wsDemo._dispatchAppAction("seed_demo_track_map", {})
        assert "Battle-Zoom" in rMap["message"]
        assert wsDemo.getTrackMapSnapshot()["ghostDot"]["lapTimeFormatted"] == "1:12.140"

        rTrn = wsDemo._dispatchAppAction("seed_demo_tournament", {"format": "QUALI_KO", "autoSimulateQuali": True})
        assert "8-Spieler Demo-Turnier" in rTrn["message"]
        assert wsDemo.tournamentEngine.getPublicTournamentState()["status"] == "BRACKET"

        rLap = wsDemo._dispatchAppAction("simulate_demo_lap", {})
        assert "Turnier-Lauf" in rLap["message"]

        rClr = wsDemo._dispatchAppAction("clear_demo_data", {})
        assert "zurückgesetzt" in rClr["message"]
        assert dbDemo.getAllSettings()["operatingMode"] == "MESSE"

        # Auto track-name synchronization across any operating mode via live telemetry snapshot
        from controller.games.base_game import TelemetrySnapshot
        monkeypatch.setattr(
            wsDemo.f1Module,
            "getSnapshot",
            lambda: TelemetrySnapshot(isConnected=True, trackName="Spa-Francorchamps", trackLengthMeters=7004.0),
        )
        tmAuto = wsDemo.getTrackMapSnapshot()
        assert tmAuto["trackName"] == "Spa-Francorchamps"
        assert dbDemo.getAllSettings()["activeTrack"] == "Spa-Francorchamps"
    finally:
        dbDemo.close()


def _buildAcEvoPhysicsFrame(
    packetId: int = 10,
    speedKmh: float = 195.0,
    gear: int = 4,
    rpms: int = 6000,
    maxRpm: int = 8000,
    gLat: float = 1.35,
    gVertRaw: float = 1.45,
    gLong: float = -1.10,
    yawRate: float = 0.42,
    worldX: float = 100.0,
    worldZ: float = -50.0,
    kerbVib: float = 0.65,
) -> bytes:
    """Builds an 800-byte AC EVO SPageFilePhysics fixture."""
    import struct as _struct

    buf = bytearray(800)
    _struct.pack_into("<i", buf, 0, packetId)
    _struct.pack_into("<ff", buf, 4, 0.85, 0.15)
    _struct.pack_into("<ii", buf, 16, gear, rpms)
    _struct.pack_into("<ff", buf, 24, 0.12, speedKmh)
    _struct.pack_into("<fff", buf, 44, gLat, gVertRaw, gLong)
    _struct.pack_into("<f", buf, 300, yawRate)
    corners = (
        worldX - 1.0, 0.0, worldZ + 2.0,
        worldX + 1.0, 0.0, worldZ + 2.0,
        worldX - 1.0, 0.0, worldZ - 2.0,
        worldX + 1.0, 0.0, worldZ - 2.0,
    )
    _struct.pack_into("<12f", buf, 420, *corners)
    _struct.pack_into("<i", buf, 588, maxRpm)
    _struct.pack_into("<4f", buf, 656, -0.10, 0.10, -0.20, 0.20)
    _struct.pack_into("<4f", buf, 784, kerbVib, 0.20, 0.40, 0.0)
    return bytes(buf)


def _buildAcEvoStaticFrame(track: str, trackCfg: str, trackLenM: float) -> bytes:
    """Builds a 256-byte AC EVO SPageFileStatic fixture."""
    import struct as _struct

    buf = bytearray(256)
    trackBytes = track.encode("ascii")[:32]
    cfgBytes = trackCfg.encode("ascii")[:32]
    buf[136:136 + len(trackBytes)] = trackBytes
    buf[169:169 + len(cfgBytes)] = cfgBytes
    _struct.pack_into("<f", buf, 204, trackLenM)
    return bytes(buf)


def test_acEvoTelemetryFactoryAndBinaryDecoding(monkeypatch, tmp_path):
    """Verifies AC EVO factory wiring, 800-byte physics/graphics/static SHM decoding, and motion gate."""
    import struct as _struct
    from controller.config import MotionTuningConfig
    from controller.games import AcEvoTelemetryModule, createTelemetryModule
    from controller.games.acevo_telemetry import (
        ACEVO_GRAPHICS_SHM,
        ACEVO_PHYSICS_SHM,
        ACEVO_STATIC_SHM,
        ACEVO_STATUS_LIVE,
        ACEVO_STATUS_OFF,
        ACEVO_STATUS_PAUSE,
    )
    from controller.gui.app_window import SimulatorControlCenterApp

    kin = StewartKinematics(MotionTuningConfig())
    serialSpy = SpySerialClient()

    evoMod = createTelemetryModule("Assetto Corsa EVO", kin, serialSpy)
    assert isinstance(evoMod, AcEvoTelemetryModule)
    assert evoMod.getSnapshot().gameName == "Assetto Corsa EVO"

    # 1. Direct 800-byte binary frame injection via injectPacket
    physBytes = _buildAcEvoPhysicsFrame()
    evoMod.setMotionStreaming(True)
    evoMod.injectPacket(physBytes)
    snapInject = evoMod.getSnapshot()
    assert snapInject.gameName == "Assetto Corsa EVO"
    assert snapInject.isPointToPointStage is False
    assert snapInject.speedKmh == 195
    assert snapInject.gear == 3
    assert snapInject.engineRpm == 6000
    assert snapInject.revLightsPercent == 75
    assert abs(snapInject.gLong - (-1.10)) < 0.01
    assert abs(snapInject.gLat - 1.35) < 0.01
    assert abs(snapInject.gVert - 0.45) < 0.01
    assert abs(snapInject.yawRate - 0.42) < 0.01
    assert abs(snapInject.worldX - 100.0) < 0.01
    assert abs(snapInject.worldZ - (-50.0)) < 0.01
    assert abs(snapInject.surfaceRumble - 0.65) < 0.01
    assert len(serialSpy.sentAngles) == 1

    # 2. Mocked shmReader with LIVE / OFF / PAUSE + static track metadata
    import json as _json
    import math as _math

    shmState = {
        ACEVO_PHYSICS_SHM: _buildAcEvoPhysicsFrame(packetId=42, speedKmh=212.0, gear=5, rpms=7200, maxRpm=8000),
        ACEVO_GRAPHICS_SHM: _struct.pack("<ii", 10, ACEVO_STATUS_LIVE),
        ACEVO_STATIC_SHM: _buildAcEvoStaticFrame("Brands Hatch", "GP", 3916.0),
    }
    gfxReadSizes = []

    def _mockShmReader(name, maxBytes):
        if name == ACEVO_GRAPHICS_SHM:
            gfxReadSizes.append(maxBytes)
        buf = shmState.get(name)
        return buf[:maxBytes] if buf is not None else None

    evoShm = AcEvoTelemetryModule(
        kinematics=kin,
        serialClient=serialSpy,
        shmReader=_mockShmReader,
    )
    evoShm.setMotionStreaming(True)
    liveFrame = evoShm._readSharedMemory()
    assert liveFrame is not None
    assert gfxReadSizes[-1] == 8
    evoShm._applyTelemetryDict(liveFrame)
    snapShm = evoShm.getSnapshot()
    assert snapShm.speedKmh == 212
    assert snapShm.gear == 4
    assert snapShm.revLightsPercent == 90
    assert snapShm.trackName == "Brands Hatch - GP"
    assert abs(snapShm.trackLengthMeters - 3916.0) < 0.1
    assert snapShm.gamePaused is False

    # AC_OFF (status=0) must be ignored to prevent -1.0G drop in menu/showroom
    shmState[ACEVO_GRAPHICS_SHM] = _struct.pack("<ii", 11, ACEVO_STATUS_OFF)
    assert evoShm._readSharedMemory() is None

    # AC_PAUSE (status=3) sets gamePaused=True and neutralizes G-forces
    shmState[ACEVO_GRAPHICS_SHM] = _struct.pack("<ii", 12, ACEVO_STATUS_PAUSE)
    pausedFrame = evoShm._readSharedMemory()
    assert pausedFrame is not None
    evoShm._applyTelemetryDict(pausedFrame)
    snapPaused = evoShm.getSnapshot()
    assert snapPaused.gamePaused is True
    assert snapPaused.gLong == 0.0
    assert snapPaused.gLat == 0.0
    assert snapPaused.gVert == 0.0
    assert snapPaused.speedKmh == 0

    # Uninitialized zero buffer must be ignored both when graphics is missing and when graphics reads LIVE
    shmState[ACEVO_GRAPHICS_SHM] = None
    shmState[ACEVO_PHYSICS_SHM] = bytes(800)
    assert evoShm._readSharedMemory() is None
    shmState[ACEVO_GRAPHICS_SHM] = _struct.pack("<ii", 13, ACEVO_STATUS_LIVE)
    assert evoShm._readSharedMemory() is None

    # G-force clamping in binary parser (gVertRaw=6.0 -> 4.0, gVertRaw=-4.0 -> -4.0, gLong=9.0 -> 4.0)
    clampedHigh = evoShm._parseBinaryPhysics(_buildAcEvoPhysicsFrame(packetId=43, gVertRaw=6.0, gLong=9.0, gLat=-7.5))
    assert clampedHigh is not None
    assert clampedHigh["gVert"] == 4.0
    assert clampedHigh["gLong"] == 4.0
    assert clampedHigh["gLat"] == -4.0
    clampedLow = evoShm._parseBinaryPhysics(_buildAcEvoPhysicsFrame(packetId=44, gVertRaw=-4.0))
    assert clampedLow is not None
    assert clampedLow["gVert"] == -4.0

    # JSON UDP payload via injectPacket
    evoShm.setMotionStreaming(True)
    evoShm.injectPacket(_json.dumps({
        "gLong": 1.2,
        "gLat": -0.75,
        "gVert": 0.3,
        "speedKmh": 168,
        "gear": 3,
        "rpm": 5800,
        "revLightsPercent": 72,
    }).encode("utf-8"))
    snapJson = evoShm.getSnapshot()
    assert snapJson.speedKmh == 168
    assert snapJson.gear == 3
    assert abs(snapJson.gLong - 1.2) < 0.01
    assert abs(snapJson.gLat - (-0.75)) < 0.01

    # NaN / Inf / null / invalid-type JSON resilience (must not raise or leak NaN)
    evoShm.injectPacket(b'{"gLong": NaN, "gLat": Infinity, "gVert": null, "speedKmh": "bad", "gear": null, "rpm": true, "worldX": "NaN", "slipAngle": null}')
    snapBad = evoShm.getSnapshot()
    assert _math.isfinite(snapBad.gLong) and snapBad.gLong == 0.0
    assert _math.isfinite(snapBad.gLat) and snapBad.gLat == 0.0
    assert _math.isfinite(snapBad.gVert) and snapBad.gVert == 0.0
    assert snapBad.speedKmh == 0
    assert _math.isfinite(snapBad.worldX)
    assert _math.isfinite(snapBad.slipAngle)

    # Motion gate: motionStreamingEnabled=False must send 0 packets
    evoShm.setMotionStreaming(False)
    sentBefore = len(serialSpy.sentAngles)
    evoShm.injectPacket(physBytes)
    assert len(serialSpy.sentAngles) == sentBefore

    # Stale/frozen packetId timeout (> 1.0s) returns None when not paused
    fakeNow = [100.0]
    monkeypatch.setattr("controller.games.acevo_telemetry.time.time", lambda: fakeNow[0])
    shmState[ACEVO_GRAPHICS_SHM] = _struct.pack("<ii", 20, ACEVO_STATUS_LIVE)
    shmState[ACEVO_PHYSICS_SHM] = _buildAcEvoPhysicsFrame(packetId=99, speedKmh=140.0)
    assert evoShm._readSharedMemory() is not None
    fakeNow[0] = 101.2
    assert evoShm._readSharedMemory() is None

    # Studio switch to Assetto Corsa EVO uses AcEvoTelemetryModule cleanly
    prof = ProfileManager(configPath=str(tmp_path / "sim_evo_cfg.json"))
    studio = SimulatorControlCenterApp(profileManager=prof, serialClient=serialSpy)
    assert studio.setActiveGame("Assetto Corsa EVO") == "Assetto Corsa EVO"
    assert isinstance(studio._activeTelemetryModule, AcEvoTelemetryModule)


def test_win32SharedMemoryReader():
    """Verifies readWindowsSharedMemory never creates missing mappings and reads real Win32 SHM."""
    import ctypes
    from ctypes import wintypes
    import os
    import platform
    from controller.games.win32_shm import readWindowsSharedMemory

    missingName = f"Local\\hexadrive_nonexistent_shm_{os.getpid()}"
    assert readWindowsSharedMemory(missingName, maxBytes=512) is None
    # Second call proves the first call did not prematurely create the mapping
    assert readWindowsSharedMemory(missingName, maxBytes=512) is None

    if platform.system() != "Windows":
        return

    kernel32 = ctypes.windll.kernel32
    kernel32.CreateFileMappingW.argtypes = [
        wintypes.HANDLE,
        ctypes.c_void_p,
        wintypes.DWORD,
        wintypes.DWORD,
        wintypes.DWORD,
        wintypes.LPCWSTR,
    ]
    kernel32.CreateFileMappingW.restype = wintypes.HANDLE
    kernel32.MapViewOfFile.argtypes = [
        wintypes.HANDLE,
        wintypes.DWORD,
        wintypes.DWORD,
        wintypes.DWORD,
        ctypes.c_size_t,
    ]
    kernel32.MapViewOfFile.restype = ctypes.c_void_p
    kernel32.UnmapViewOfFile.argtypes = [ctypes.c_void_p]
    kernel32.UnmapViewOfFile.restype = wintypes.BOOL
    kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
    kernel32.CloseHandle.restype = wintypes.BOOL

    invalidHandle = ctypes.c_void_p(-1).value
    pageReadWrite = 0x04
    fileMapAllAccess = 0x000F001F
    payload = b"HEXADRIVE_ACEVO_SHM_FIXTURE_" + bytes(range(64))
    mapName = f"Local\\hexadrive_test_shm_{os.getpid()}"

    hMap = kernel32.CreateFileMappingW(invalidHandle, None, pageReadWrite, 0, len(payload), mapName)
    assert hMap
    viewPtr = None
    try:
        viewPtr = kernel32.MapViewOfFile(hMap, fileMapAllAccess, 0, 0, len(payload))
        assert viewPtr
        ctypes.memmove(viewPtr, payload, len(payload))

        exactBytes = readWindowsSharedMemory(mapName, maxBytes=len(payload))
        assert exactBytes == payload
        fullPageBytes = readWindowsSharedMemory(mapName, maxBytes=8192)
        assert fullPageBytes is not None
        assert fullPageBytes[:len(payload)] == payload
    finally:
        if viewPtr:
            kernel32.UnmapViewOfFile(viewPtr)
        kernel32.CloseHandle(hMap)



