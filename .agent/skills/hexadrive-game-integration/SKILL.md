---
name: hexadrive-game-integration
description: Authoritative step-by-step developer and AI agent skill for integrating any new racing, rally, truck, or flight simulator game into the HEXADRIVE 6DoF Driving Simulator (UDP, Windows Shared Memory, motion gating, TrackMapBuilder coordinates, GameMacroExecutor restart/pause automation, Digital Twin profiles, and preset tuning).
---

# HEXADRIVE Multi-Game Integration Skill

Use this skill whenever adding a new simulation title (e.g., *iRacing*, *BeamNG.drive*, *Forza Horizon / Motorsport*, *Dirt Rally 2.0*, *Assetto Corsa Evo*, *Microsoft Flight Simulator*) to HEXADRIVE.

---

## 1. Non-Negotiable Safety & Motion-Gating Rules

Every game adapter **MUST** uphold these 4 invariants:

1. **Implement `IGameTelemetrySource` (`controller/games/base_game.py`):**
   - Inherit from `IGameTelemetrySource`.
   - Implement `name`, `isRunning`, `isReceivingPackets`, `udpPort`, `startBackground(udpPort=None)`, `stopBackground()`, `getSnapshot() -> TelemetrySnapshot`, `resetSessionCounters()`, and `registerButtonCallback(...)`.
2. **Enforce `self.motionStreamingEnabled` Strictly:**
   - Compute kinematics (`StewartKinematics`) cleanly so the UI & Digital Twin preview update, **but ONLY call `self._serialClient.sendAnglesRad(angles)` when `self.motionStreamingEnabled` is `True`**.
   - Never stream platform angles while `WELCOME_PREP`, `HOMING_WAIT`, `SESSION_END`, or `EMERGENCY_STOP` is active.
3. **Feed Dynamic Physics Context Before `convertTelemetryToPose`:**
   - Call `self._kinematics.updateDynamicContext(speedKmh=..., surfaceRumble=..., revLightsPercent=...)` on every frame so **Anti-Oscillation**, **Anti-Pogo**, **Speed-Scaling**, **Road/Curb Texture**, and **RPM Vibration** automatically protect children and hardware without per-game hacks.
4. **Populate Spatial Coordinates for 2D Track-Map Learning:**
   - Populate `TelemetrySnapshot.worldX`, `TelemetrySnapshot.worldZ`, `lapDistance`, `trackLengthMeters`, and `isPointToPointStage` (`True` for rally stages like WRC, `False` for closed circuits).
   - `TrackMapBuilder` automatically learns the 2D outline across multiple drivers and filters out `> 25 m` off-track excursions.

---

## 2. Step-by-Step Integration Checklist (5 Files)

### Step A — Create `controller/games/<slug>_telemetry.py`
1. Normalize coordinate conventions into HEXADRIVE's standard **SAE / F1-aligned vehicle frame**:
   - `gLong`: Longitudinal acceleration in **G** (`+` throttle/forward push, `-` heavy braking dive).
   - `gLat`: Lateral cornering acceleration in **G** (`+` right-hand load, `-` left-hand load).
   - `gVert`: Vertical heave bump acceleration in **G** (`0.0` at static 1G Earth gravity! Subtract `1.0 G` if raw telemetry includes Earth gravity).
   - `yawRate`: Radians per second (`yawRateRadSec`).
   - Clamp inputs smoothly (`[-4.0, +4.0]` G) to prevent UDP NaN or collision spikes from saturating the platform.
2. Provide `injectPacket(self, packetData: bytes, cliPrint: bool = False) -> None` so headless unit tests and the Digital Twin can feed synthetic frames synchronously without binding real sockets.

### Step B — Register Game Profile & Restart Macros (`controller/games/base_game.py`)
Add an entry to `GAME_MACRO_PROFILES`:
```python
"BeamNG.drive": {
    "protocol": "OUTGAUGE_UDP",
    "defaultUdpPort": 4444,
    "windowTitles": ("BeamNG.drive",),
    "supportsLapTiming": True,
    "restartSequence": ("esc", "wait:0.4", "r"),
    "pauseSequence": ("esc",),
},
```

### Step C — Wire Factory & Preset Discovery (`controller/games/__init__.py` & `controller/profile_manager.py`)
1. Export your class in `controller/games/__init__.py` and add an `if gameName == "<Game Display Name>": return <Class>(...)` branch inside `createTelemetryModule(...)`.
2. Verify `ProfileManager.getAvailableGames()` returns every key from `GAME_MACRO_PROFILES` in UI order, and verify `"Ferner Modus"` keeps `runningIntervalUs = 2200` on every game.

### Step D — Optional: Add Autopilot Physics Signature (`controller/virtual_twin.py`)
1. Add your game name to `set_game_profile` in `DigitalTwinController.handleAction(...)` so engineers can test G-loads, Washout, and Anti-Oscillation for your game without launching the actual 3D simulator.

### Step E — Add Synchronous Unit Test (`tests/test_session_engine_and_udp.py`)
Add a synchronous test verifying:
1. Binary/JSON packet decoding (`speedKmh`, `gLong`, `gLat`, `worldX`, `worldZ`, `isPointToPointStage`).
2. `motionStreamingEnabled=False` sends **0** packets to `SpySerialClient`.
3. `createTelemetryModule("<Game>", ...)` instantiates cleanly and `SimulatorControlCenterApp.setActiveGame("<Game>")` swaps without error.

---

## 3. Coordinate & Unit Conversion Quick-Reference

| Game Engine | G-Force Unit | World Pos Axes | Earth Gravity Offset? | Recommended Protocol |
| :--- | :--- | :--- | :--- | :--- |
| **F1 23 / 24** | Already `G` | `m_worldPositionX`, `Z` | No (`gVert` centered) | Binary UDP `4123` |
| **AC / ACC / EVO** | Already `G` | `SPageFilePhysics` / UDP | **Yes (`accG[1] - 1.0`)** | Win32 `Local\acpmf_physics` + UDP `9000` |
| **Codemasters / EA WRC / DiRT** | `gforce_lon/lat` in `G` | `pos_x` `[4]`, `pos_z` `[6]` (`m/s` vel `[7..9]`) | Optional depending on patch | 66-float Binary UDP `20777` |
| **Forza Motorsport / Horizon** | `m/s^2` (÷ `9.80665`) | `PositionX`, `PositionZ` | **Subtract gravity** | Data Out UDP `5300` |
| **Generic Simulink / Custom** | Already `G` | `worldX`, `worldZ` | No | JSON UDP `4125` |
