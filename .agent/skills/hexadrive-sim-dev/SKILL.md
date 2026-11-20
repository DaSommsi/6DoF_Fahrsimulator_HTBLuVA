---
name: hexadrive-sim-dev
description: Authoritative engineering skill for the HEXADRIVE 6DoF Driving Simulator (Python controller, Stewart kinematics, F1 23/24 UDP telemetry, Win32 layered overlay, DirectInput/MOZA wheelbase & shifters, FastAPI/SQLite-WAL web hub, and ESP32 C++ firmware). Activate whenever modifying, debugging, extending, or reviewing any code or documentation in this repository.
---

# HEXADRIVE 6DoF Simulator Engineering Skill

Use this skill as the single source of truth for **safe, modular, portable, and bug-free development** across the HEXADRIVE 6DoF Stewart-Platform Simulator (`controller/`, `src/`, `include/`, `tests/`, `main_controller.py`).

---

## 1. Non-Negotiable Hardware & Safety Invariants

Never violate these physical and real-time constraints:

1. **Mechanical Servo Limits (Collision Prevention):**
   - Firmware (`include/Config.h`): `MIN_SAFE_ANGLE_RAD = -0.95f`, `MAX_SAFE_ANGLE_RAD = +1.55f`, `MAX_STEP_CHANGE_RAD = 0.20f`.
   - Python (`controller/config.py`): `MIN_SERVO_ANGLE_RAD = -0.90`, `MAX_SERVO_ANGLE_RAD = 1.50`.
   - Workspace limits: Surge/Sway `±9.0 cm`, Heave `±8.0 cm`, Roll/Pitch/Yaw `±22.0°`.
   - **Rule:** Never widen these limits without explicit mechanical re-measurement of crank arms (`37.5 cm`), connecting rods (`72.0 cm`), and base/platform coordinates.

2. **ESP32 Real-Time & Step-Loss Prevention (`src/main.cpp`, `src/MotorController.cpp`):**
   - **Hardware E-Stop (`GPIO 21`):** `onEStopInterrupt()` (`IRAM_ATTR`) + `handleEmergencyStop()` must always execute first in `loop()` and immediately halt all MCP23S17 outputs (`STATE_ERROR`).
   - **Zero Blocking Delays in `loop()`:** Never introduce `delay()` or blocking serial writes in the main pulse loop. `sendStatusTelemetry()` must check `Serial.availableForWrite() >= 80`.
   - **Edge Symmetry (Zero Drift):** Count steps strictly on the **rising** edge (`_pwmState[i] == true`) and disable a motor strictly on the **falling** edge (`_motorActive[i] = false`). Always write `DIR` bits to the MCP23S17 *before* pulsing `STEP`.

3. **Motion Streaming Gate (`controller/games/base_game.py`, `controller/games/f1_telemetry.py`):**
   - Any telemetry source inheriting `IGameTelemetrySource` MUST check `self.motionStreamingEnabled` before calling `self._serialClient.sendAnglesRad(...)`.
   - In Messe Mode, `AutomatedSessionEngine` disables motion streaming during `WELCOME_PREP`, `SESSION_END`, `ABORT`, and `EMERGENCY_STOP`.
   - In Free-Play Mode (`enterFreePlayMode()`), `motionStreamingEnabled` MUST be `True` and `operatingMode` set to `"FREE_PLAY"`.

---

## 2. System Architecture & Concurrency Model

| Layer | File(s) | Threading / Lock | Core Responsibility |
| :--- | :--- | :--- | :--- |
| **Entry Point** | `main_controller.py` | Main Thread | Enables Windows Per-Monitor DPI Awareness v2 (`SetProcessDpiAwareness(2)`), launches `HexaDriveControlHubApp` or headless CLI/Web modes. |
| **Control Hub** | `controller/gui/control_hub.py`, `desktop_app.html/.js` | Headless / `/app` WS (`60 Hz`) | Integrated Holo-Glass Desktop Hub, `MESSE`/`FREIZEIT` toggle, auto-UDP, portable auto-Ngrok, `/app` & `/dev-sim` hosting. |
| **Motion Studio** | `controller/gui/app_window.py` | `threading.RLock` (`60 Hz`) | Headless 4-tab SimTools tuning, hot multi-game switching, per-preset speeds, manual pose/sine testing, single-motor debug, sensor monitor, CSV logger. |
| **Digital Twin** | `controller/virtual_twin.py`, `dev_simulator.js/.html` | Daemon (`30 Hz`) + `threading.RLock` | 1:1 `VirtualEsp32Emulator`, Multi-Game Autopilot (`F1 24`/`ACC`/`WRC`), CSV-Replay (`0.25x..2.0x`), A/B Ghost Wireframe, 6-Ch Oscilloscope & Step-Loss Warner. |
| **Track-Map Engine** | `controller/track_map_builder.py`, `track_map_renderer.js` | Stateful / SQLite `track_layouts` & `track_ghosts` | Multi-ride 10m bucket consensus builder (`25m` outlier filter), 60 FPS 2-dot Ghost vs Driver comparison, Dynamic `±120m` Battle-Zoom Loupe. |
| **Tournament Engine** | `controller/web/tournament_engine.py`, `tournament_ui.js` | SQLite WAL Lock | Standalone `TURNIER` mode (6 formats: `QUALI_KO`, `DIRECT_KO`, `TIME_ATTACK`, `TEAM_CUP`, `ELIMINATOR`, `KING_OF_THE_HILL`), Hot-Seat Ghost Duel, SVG Bracket. |
| **Game Adapters** | `controller/games/*` | Socket/SharedMem Thread + `threading.Lock` | `createTelemetryModule(...)` factory for `F1 24`, `F1 23`, `Assetto Corsa Competizione`, `EA Sports WRC`, `Forza Motorsport`, `Generic UDP JSON`. |
| **Kinematics** | `controller/kinematics.py` | Stateless + Rolling Filter State | Analytical inverse kinematics + tilt-coordination + Washout + Kinder-Aufschwing-Schutz (`Anti-Oscillation`, `Anti-Pogo`, Slew Cap) + Soft-Ramp/Knee. |
| **Serial Client** | `controller/serial_client.py` | `threading.Lock` + Reader Thread | Non-blocking UART (`115200` baud), `A..X` / `S..X` / `P..X` / `C..X` commands, `STAT:` parser, `allowDryRun=True`. |
| **Input & Macros** | `controller/input_macros.py` | Synchronous / Engine Thread | `WindowsJoystickReader` (`winmm` IDs `0..7`, MOZA ES bits `12`/`13`), `GameMacroExecutor` (`AttachThreadInput`, Scan-Codes). |
| **Wheelbase FFB** | `controller/wheelbase.py` | Synchronous | `MozaWheelbaseAdapter` using `dinput8.dll` `DIPROP_FFGAIN` (`7`, range `0..10000`). |
| **Web & DB** | `controller/web/server.py`, `database.py` | Uvicorn Async + `SQLite WAL` Lock | FastAPI REST/WebSockets, PBKDF2 admin auth + IP lockout, GDPR anonymization, offline QR & 9:16 Share-Cards. |

---

## 3. Hard-Won Domain Nuances (Do NOT Reintroduce These Bugs)

1. **Out-Lap vs. Flying-Lap Counting (`controller/session_engine.py`, `controller/games/f1_telemetry.py`):**
   - *Never* increment `completedFlyingLaps` just because `m_lastLapTimeInMS > 0` in an `else` branch! F1 24 broadcasts sticky pre-reset `m_lastLapTimeInMS` values after a Time Trial restart.
   - Always call `f1Module.resetSessionCounters()` **after** `macroExecutor.triggerSessionRestart()` finishes, latching any leftover `lastLapTimeMs` into `_staleLastLapMs`.
   - Count a lap only when `countOutLap` is enabled, `finishedLapNum > _initialLapNum`, or `droveFullLapFromStart` (`_minLapDistInCurLap < 400.0`, `_maxLapDistInCurLap > 1500.0`, `_maxLapTimeInCurLapMs > 25000`).

2. **Live Delta & Sector Splits (`controller/games/f1_telemetry.py`):**
   - In `_parseLapDataPacket`, update sector deltas **only on rising value changes** (`s1Ms != prevS1` and `s2Ms != prevS2`). Updating on every 60 Hz packet overwrites `_deltaToBestMs` with `s1Ms - _bestSector1Ms == 0` on the very next packet.
   - Keep `_bestLapDistMap` (10 m buckets) across same-track driver swaps; clear it only when `trackId` changes.
   - Tier-3 Lap-1 pace fallback MUST verify `22.0 <= avgSpeedMps <= 95.0` so Out-Lap distance/time mismatches cannot spike the delta.

3. **Win32 Layered Overlay & Game Focus (`controller/gui/ingame_overlay.py`, `controller/input_macros.py`):**
   - Set `WS_EX_LAYERED | WS_EX_TRANSPARENT | WS_EX_NOACTIVATE` **before** `focusGameWindow()` + `sendMouseLeftClick()` + `ENTER`.
   - In `triggerAutoPause()`, press `ESC` **only once** (`maxRetries=1`) — F1 24 updates `m_gamePaused` at 2 Hz, so retrying `ESC` would unpause the game.
   - Cache static pod plates (`_getHudTemplate`) and composite tight-bbox glow layers (`alpha_composite` / `paste`) — never render heavy full-screen blurs inside the 60 Hz loop.

4. **MOZA R9 + ES Wheel Hardware (`controller/input_macros.py`, `controller/wheelbase.py`):**
   - On MOZA ES (`VID 0x346E`, `PID 0x0002`), Shift Paddles are Windows DirectInput Buttons 13 & 14 (**0-based bit `12` = prev, bit `13` = next**).
   - DirectInput `DIPROP_FFGAIN` property ID is **`7`** (not `9`, which is `DIPROP_AUTOCENTER`). In 64-bit Python `ctypes`, always set `kernel32.GetModuleHandleW.restype = ctypes.c_void_p` before calling `DirectInput8Create`.

5. **Web Security & GDPR (`controller/web/database.py`, `controller/web/server.py`):**
   - Public endpoints (`/api/state`, `/tv`, `/ws/live?role=public`) MUST NEVER expose visitor `email` or `phone` fields.
   - Admin PINs use `120,000` iterations of `PBKDF2-HMAC-SHA256` with per-installation random salt and IP lockout (`429`) after 5 failed attempts in 10 minutes.

---

## 4. Coding Style & Portability Standards

Follow these conventions strictly on every edit:

* **Naming:**
  * Variables, functions, and methods: `camelCase` (`userProfile`, `computeLiveDeltaMs()`).
  * Classes and Enums: `PascalCase` (`AutomatedSessionEngine`, `SessionPhase`).
  * Module-level constants: `SCREAMING_SNAKE_CASE` (`MAX_SERVO_ANGLE_RAD`, `DEFAULT_F1_UDP_PORT`).
  * Private members/helpers: leading underscore (`_internalState`, `_recordCompletedLapTime()`).
* **Structure & Modularity:**
  * Keep functions short and single-purpose (aim for 20–30 lines) with shallow nesting and early returns.
  * Never duplicate logic — extract shared helpers or parameterize variants via tables/mappings.
  * Separate logical blocks (init, computation, return) with a single blank line ("vertical air").
* **Comments & Docstrings:**
  * Use concise docstrings (`"""..."""` in Python, `/** ... */` in C++) for classes and functions.
  * Write all code comments in clear, professional **English**, explaining **why** (intent, edge case, hardware timing), never **what**.
  * Preserve all unrelated existing comments and docstrings.
* **Portability (Zero PC Dependencies):**
  * Never hardcode local user paths (`C:\Users\...`, `D:\...`), private Ngrok domains, or single-machine assumptions.
  * Resolve config, templates, and binaries dynamically (`os.path`, `shutil.which`, `os.environ.get("HEXADRIVE_NGROK_DOMAIN")`, `os.path.expandvars`).
  * All hardware integrations (`EspSerialClient`, `GameMacroExecutor`, `MozaWheelbaseAdapter`, `WindowsJoystickReader`) must degrade cleanly when hardware or Windows-only APIs are absent.

---

## 5. Extension Recipes & Verification Checklist

### Adding a New Game
Follow the dedicated agent guide: [../hexadrive-game-integration/SKILL.md](../hexadrive-game-integration/SKILL.md). Summary:
1. Subclass `IGameTelemetrySource` in `controller/games/<game>_telemetry.py`.
2. Enforce `if self.motionStreamingEnabled and self._serialClient is not None:` and call `_kinematics.updateDynamicContext(...)`.
3. Register macro & default UDP port in `GAME_MACRO_PROFILES` (`controller/games/base_game.py`) + wire factory in `createTelemetryModule(...)` (`controller/games/__init__.py`).

### Adding a New Wheelbase SDK
1. Subclass `IWheelbaseController` in `controller/wheelbase.py` (`adapterName`, `applyProfile(presetName)`).
2. Pass it to `WheelbaseManager(adapter=...)`.

### Verification Before Committing
1. Syntax check all touched Python files:
   ```powershell
   python -B -c "import ast, sys; [ast.parse(open(p, encoding='utf-8').read(), filename=p) for p in sys.argv[1:]]" <files>
   ```
2. Run full test suite (uses isolated `tmp_path` SQLite/JSON, `SpySerialClient`, and `dryRun=True` macros):
   ```powershell
   python -B -m pytest -p no:cacheprovider -v
   ```
3. Check `git status --short` to ensure `simulator_config.json`, `*.db`, or local scratch files are not unintentionally staged.
