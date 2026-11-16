"""Low-level Windows hardware scan-code emitter and Moza/DirectInput wheel reader."""

import ctypes
from ctypes import wintypes
import platform
import time
from typing import Callable, Dict, List, Optional, Tuple

from controller.games.base_game import GAME_MACRO_PROFILES, TelemetrySnapshot


KEYEVENTF_EXTENDEDKEY = 0x0001
KEYEVENTF_KEYUP       = 0x0002
KEYEVENTF_SCANCODE    = 0x0008
INPUT_MOUSE           = 0
INPUT_KEYBOARD        = 1
MOUSEEVENTF_LEFTDOWN  = 0x0002
MOUSEEVENTF_LEFTUP    = 0x0004
GWL_EXSTYLE           = -20
WS_EX_LAYERED         = 0x00080000
WS_EX_TRANSPARENT     = 0x00000020
WS_EX_TOPMOST         = 0x00000008
WS_EX_NOACTIVATE      = 0x08000000
SW_RESTORE            = 9

SCAN_CODES: Dict[str, int] = {
    "ESC":   0x01,
    "1":     0x02,
    "2":     0x03,
    "3":     0x04,
    "4":     0x05,
    "ENTER": 0x1C,
    "SPACE": 0x39,
    "UP":    0x48,
    "LEFT":  0x4B,
    "RIGHT": 0x4D,
    "DOWN":  0x50,
}

VK_CODES: Dict[str, int] = {
    "ESC":   0x1B,
    "1":     0x31,
    "2":     0x32,
    "3":     0x33,
    "4":     0x34,
    "ENTER": 0x0D,
    "SPACE": 0x20,
    "UP":    0x26,
    "LEFT":  0x25,
    "RIGHT": 0x27,
    "DOWN":  0x28,
}

EXTENDED_KEYS = {"UP", "DOWN", "LEFT", "RIGHT"}
_IGNORED_FOCUS_TITLES = (
    "hexadrive",
    "control hub",
    "chrome",
    "edge",
    "firefox",
    "visual studio",
    "powershell",
    "cmd",
)


class _KEYBDINPUT(ctypes.Structure):
    _fields_ = [
        ("wVk", wintypes.WORD),
        ("wScan", wintypes.WORD),
        ("dwFlags", wintypes.DWORD),
        ("time", wintypes.DWORD),
        ("dwExtraInfo", ctypes.c_size_t),
    ]


class _MOUSEINPUT(ctypes.Structure):
    _fields_ = [
        ("dx", wintypes.LONG),
        ("dy", wintypes.LONG),
        ("mouseData", wintypes.DWORD),
        ("dwFlags", wintypes.DWORD),
        ("time", wintypes.DWORD),
        ("dwExtraInfo", ctypes.c_size_t),
    ]


class _HARDWAREINPUT(ctypes.Structure):
    _fields_ = [
        ("uMsg", wintypes.DWORD),
        ("wParamL", wintypes.WORD),
        ("wParamH", wintypes.WORD),
    ]


class _INPUT_UNION(ctypes.Union):
    _fields_ = [
        ("ki", _KEYBDINPUT),
        ("mi", _MOUSEINPUT),
        ("hi", _HARDWAREINPUT),
    ]


class _INPUT(ctypes.Structure):
    _fields_ = [
        ("type", wintypes.DWORD),
        ("ii", _INPUT_UNION),
    ]


class _JOYINFOEX(ctypes.Structure):
    _fields_ = [
        ("dwSize", wintypes.DWORD),
        ("dwFlags", wintypes.DWORD),
        ("dwXpos", wintypes.DWORD),
        ("dwYpos", wintypes.DWORD),
        ("dwZpos", wintypes.DWORD),
        ("dwRpos", wintypes.DWORD),
        ("dwUpos", wintypes.DWORD),
        ("dwVpos", wintypes.DWORD),
        ("dwButtons", wintypes.DWORD),
        ("dwButtonNumber", wintypes.DWORD),
        ("dwPOV", wintypes.DWORD),
        ("dwReserved1", wintypes.DWORD),
        ("dwReserved2", wintypes.DWORD),
    ]


class GameMacroExecutor:
    """
    Dispatches hardware DirectX scan-codes for auto-pausing (ESC) and navigating
    in-game pause menus ('Session neu starten') without relying on virtual keys.
    """

    def __init__(self, dryRun: bool = False):
        self.dryRun: bool = bool(dryRun)
        self.executedMacros: List[str] = []
        self._isWindows: bool = (platform.system() == "Windows")

    def sendScanCode(self, keyName: str, holdSec: float = 0.045) -> bool:
        """Emits a hardware scan-code and virtual-key press/release via Win32 SendInput."""
        keyUpper = keyName.strip().upper()
        self.executedMacros.append(f"KEY:{keyUpper}")
        if self.dryRun or not self._isWindows:
            return True

        scanCode = SCAN_CODES.get(keyUpper)
        if scanCode is None:
            return False

        vkCode    = VK_CODES.get(keyUpper, 0)
        flagsDown = KEYEVENTF_SCANCODE | (KEYEVENTF_EXTENDEDKEY if keyUpper in EXTENDED_KEYS else 0)
        flagsUp   = flagsDown | KEYEVENTF_KEYUP

        downInput = _INPUT(type=INPUT_KEYBOARD)
        downInput.ii.ki = _KEYBDINPUT(wVk=vkCode, wScan=scanCode, dwFlags=flagsDown, time=0, dwExtraInfo=0)

        upInput = _INPUT(type=INPUT_KEYBOARD)
        upInput.ii.ki = _KEYBDINPUT(wVk=vkCode, wScan=scanCode, dwFlags=flagsUp, time=0, dwExtraInfo=0)

        user32 = ctypes.windll.user32
        user32.SendInput(1, ctypes.byref(downInput), ctypes.sizeof(_INPUT))
        time.sleep(holdSec)
        user32.SendInput(1, ctypes.byref(upInput), ctypes.sizeof(_INPUT))
        return True

    def _emitMouseEvent(self, dwFlags: int) -> bool:
        """Dispatches a single mouse flag event via Win32 SendInput."""
        if self.dryRun or not self._isWindows:
            return True

        evt = _INPUT(type=INPUT_MOUSE)
        evt.ii.mi = _MOUSEINPUT(dx=0, dy=0, mouseData=0, dwFlags=dwFlags, time=0, dwExtraInfo=0)
        ctypes.windll.user32.SendInput(1, ctypes.byref(evt), ctypes.sizeof(_INPUT))
        return True

    @staticmethod
    def _isMatchingGameWindow(title: str, gameName: str) -> bool:
        """Matches game titles such as 'F1 24' or 'F1® 24' while excluding Hub/browser windows."""
        low = title.strip().lower()
        if not low or any(ignored in low for ignored in _IGNORED_FOCUS_TITLES):
            return False

        normalized = low.replace("®", "").replace("™", "")
        candidates = ("f1 24", "f1® 24", "f1 23", "f1® 23", gameName.strip().lower())
        return any(tok and (tok in low or tok in normalized) for tok in candidates)

    def _findGameWindowHandle(self, gameName: str) -> Optional[int]:
        """Enumerates visible top-level windows to locate the active game window handle."""
        user32 = ctypes.windll.user32
        foundHwnds: List[int] = []
        enumProcType = ctypes.WINFUNCTYPE(wintypes.BOOL, wintypes.HWND, wintypes.LPARAM)

        def _enumCallback(hwnd: int, _lParam: int) -> bool:
            if not user32.IsWindowVisible(hwnd):
                return True
            length = user32.GetWindowTextLengthW(hwnd)
            if length <= 0:
                return True
            buf = ctypes.create_unicode_buffer(length + 1)
            user32.GetWindowTextW(hwnd, buf, length + 1)
            if self._isMatchingGameWindow(buf.value, gameName):
                foundHwnds.append(int(hwnd))
                return False
            return True

        cb = enumProcType(_enumCallback)
        user32.EnumWindows(cb, 0)
        return foundHwnds[0] if foundHwnds else None

    def focusGameWindow(self, gameName: str = "F1 24") -> bool:
        """Forces overlay click-through/no-activate and brings the target game window to foreground."""
        self.executedMacros.append(f"FOCUS:{gameName}")
        if self.dryRun or not self._isWindows:
            return True

        try:
            user32   = ctypes.windll.user32
            kernel32 = ctypes.windll.kernel32

            # Prevent the overlay from swallowing focus or mouse clicks before Tk's next poll tick.
            overlayHwnd = user32.FindWindowW(None, "HEXADRIVE Cockpit Overlay")
            if overlayHwnd:
                curStyle = user32.GetWindowLongW(overlayHwnd, GWL_EXSTYLE)
                user32.SetWindowLongW(
                    overlayHwnd,
                    GWL_EXSTYLE,
                    curStyle | WS_EX_LAYERED | WS_EX_TRANSPARENT | WS_EX_TOPMOST | WS_EX_NOACTIVATE,
                )

            gameHwnd = self._findGameWindowHandle(gameName)
            if not gameHwnd:
                return False

            if user32.IsIconic(gameHwnd):
                user32.ShowWindow(gameHwnd, SW_RESTORE)

            fgHwnd       = user32.GetForegroundWindow()
            fgThreadId   = user32.GetWindowThreadProcessId(fgHwnd, None) if fgHwnd else 0
            gameThreadId = user32.GetWindowThreadProcessId(gameHwnd, None)
            curThreadId  = kernel32.GetCurrentThreadId()

            # Temporarily attach thread input queues so SetForegroundWindow succeeds from background threads.
            if fgThreadId and fgThreadId != curThreadId:
                user32.AttachThreadInput(curThreadId, fgThreadId, True)
            if gameThreadId and gameThreadId != curThreadId:
                user32.AttachThreadInput(curThreadId, gameThreadId, True)

            try:
                user32.BringWindowToTop(gameHwnd)
                user32.SetForegroundWindow(gameHwnd)
                user32.SetFocus(gameHwnd)
            finally:
                if gameThreadId and gameThreadId != curThreadId:
                    user32.AttachThreadInput(curThreadId, gameThreadId, False)
                if fgThreadId and fgThreadId != curThreadId:
                    user32.AttachThreadInput(curThreadId, fgThreadId, False)

            return True
        except Exception:
            return False

    def sendMouseLeftClick(self, holdSec: float = 0.045, centerCursor: bool = True) -> bool:
        """Moves cursor to primary monitor center (optional) and left-clicks to lock game focus."""
        self.executedMacros.append("MOUSE:LEFT_CLICK")
        if self.dryRun or not self._isWindows:
            return True

        if centerCursor:
            try:
                user32  = ctypes.windll.user32
                screenW = int(user32.GetSystemMetrics(0)) or 1920
                screenH = int(user32.GetSystemMetrics(1)) or 1080
                user32.SetCursorPos(screenW // 2, screenH // 2)
            except Exception:
                pass

        self._emitMouseEvent(MOUSEEVENTF_LEFTDOWN)
        time.sleep(max(0.01, float(holdSec)))
        self._emitMouseEvent(MOUSEEVENTF_LEFTUP)
        return True

    def triggerAutoPause(
        self,
        getTelemetryFn: Optional[Callable[[], TelemetrySnapshot]] = None,
        maxRetries: int = 1,
        retryDelaySec: float = 0.35,
    ) -> bool:
        """
        Presses ESC once if the game is currently unpaused.
        Never sends a second retry ESC because F1 24 UDP pauses at 2 Hz and a retry would unpause.
        """
        if getTelemetryFn is not None:
            snap = getTelemetryFn()
            if snap.isConnected and snap.gamePaused:
                self.executedMacros.append("PAUSE:ALREADY_PAUSED")
                return True

        attempts = max(1, int(maxRetries))
        for attemptIdx in range(attempts):
            self.executedMacros.append("PAUSE:ESC")
            self.sendScanCode("ESC")
            if attempts == 1 or getTelemetryFn is None or self.dryRun:
                return True

            if attemptIdx + 1 < attempts:
                time.sleep(retryDelaySec)
                snap = getTelemetryFn()
                if not snap.isConnected or snap.gamePaused:
                    return True

        return True

    def triggerSessionRestart(
        self,
        gameName: str = "F1 24",
        mode: str = "TIME_TRIAL",
        getTelemetryFn: Optional[Callable[[], TelemetrySnapshot]] = None,
    ) -> List[str]:
        """Focuses F1 24 explicitly, left-clicks screen center, and fires the restart key macro."""
        profile = GAME_MACRO_PROFILES.get(gameName, GAME_MACRO_PROFILES["F1 24"])
        seqKey  = "timeTrialRestartSequence" if mode == "TIME_TRIAL" else "raceRestartSequence"
        steps   = profile.get(seqKey, [])
        ranKeys: List[str] = []

        self.executedMacros.append(f"RESTART:{gameName}:{mode}")

        # Let WS_EX_TRANSPARENT settle, then focus game window and click center of primary monitor.
        if not self.dryRun:
            time.sleep(0.12)
        self.focusGameWindow(gameName)
        self.sendMouseLeftClick(holdSec=0.045, centerCursor=True)
        ranKeys.append("MOUSE:LEFT_CLICK")
        if not self.dryRun:
            time.sleep(0.15)

        for step in steps:
            keyName  = str(step.get("key", "ENTER"))
            delaySec = float(step.get("delaySec", 0.2))
            self.sendScanCode(keyName, holdSec=0.065)
            ranKeys.append(keyName)
            if not self.dryRun and delaySec > 0:
                time.sleep(delaySec)

        return ranKeys


class WindowsJoystickReader:
    """
    Lightweight DirectInput/winmm joystick reader for Moza Racing wheels and pedals.
    Detects edge-triggered paddle shifts and button confirms even while F1 24 is paused.
    """

    JOY_RETURNBUTTONS = 0x00000080
    JOY_RETURNPOV     = 0x00000040
    JOY_RETURNALL     = 0x000000FF

    def __init__(
        self,
        leftButtons: Tuple[int, ...] = (12, 0, 4),
        rightButtons: Tuple[int, ...] = (13, 1, 5),
        confirmButtons: Tuple[int, ...] = (2, 3, 6, 7, 18, 19, 20, 21, 22, 23, 24, 30, 31),
    ):
        self._leftButtons    = leftButtons
        self._rightButtons   = rightButtons
        self._confirmButtons = confirmButtons
        self._lastButtons    = 0
        self._lastPov        = 65535
        self._isWindows      = (platform.system() == "Windows")
        self.deviceFound: bool = False
        self.lastPressedBit: Optional[int] = None

    def pollAction(self) -> Optional[str]:
        """Polls joystick IDs 0..7 and returns 'prev', 'next', or 'confirm' on rising edge."""
        if not self._isWindows:
            return None

        try:
            winmm = ctypes.windll.winmm
        except Exception:
            return None

        info = _JOYINFOEX()
        info.dwSize  = ctypes.sizeof(_JOYINFOEX)
        info.dwFlags = self.JOY_RETURNALL

        activeButtons = 0
        activePov     = 65535
        foundAny      = False

        for joyId in range(8):
            if winmm.joyGetPosEx(joyId, ctypes.byref(info)) == 0:
                foundAny      = True
                activeButtons |= int(info.dwButtons)
                if info.dwPOV != 65535:
                    activePov = int(info.dwPOV)

        self.deviceFound = foundAny
        if not foundAny:
            self._lastButtons = 0
            self._lastPov     = 65535
            return None

        risingButtons = activeButtons & (~self._lastButtons)
        self._lastButtons = activeButtons

        povChanged = (activePov != self._lastPov)
        self._lastPov = activePov

        if risingButtons:
            for bitIdx in range(32):
                if risingButtons & (1 << bitIdx):
                    self.lastPressedBit = bitIdx
                    break
            for idx in self._leftButtons:
                if risingButtons & (1 << idx):
                    return "prev"
            for idx in self._rightButtons:
                if risingButtons & (1 << idx):
                    return "next"
            for idx in self._confirmButtons:
                if risingButtons & (1 << idx):
                    return "confirm"

        if povChanged:
            if activePov == 27000:
                return "prev"
            if activePov == 9000:
                return "next"

        return None

    def readEvents(self) -> List[str]:
        """Returns mapped wheel navigation tokens ('left', 'right', 'confirm') for overlay loops."""
        act = self.pollAction()
        if act == "prev":
            return ["left"]
        if act == "next":
            return ["right"]
        if act == "confirm":
            return ["confirm"]
        return []
