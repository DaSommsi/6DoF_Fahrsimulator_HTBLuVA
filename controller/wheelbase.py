"""Modular Wheelbase Force-Feedback controller abstraction (Moza Racing & generic)."""

from abc import ABC, abstractmethod
import ctypes
from ctypes import wintypes
import platform
from typing import Dict, Optional


PRESET_FFB_LEVELS: Dict[str, int] = {
    "Sanft / Besucher": 45,
    "Standard":         70,
    "Intensiv / Racer": 90,
    "Ferner Modus":     100,
    "Testing":          60,
}


class IWheelbaseController(ABC):
    """Interface for vendor-specific direct-drive wheelbase FFB profile switching."""

    @property
    @abstractmethod
    def adapterName(self) -> str:
        """Returns the human-readable name of the configured wheelbase adapter."""

    @abstractmethod
    def applyProfile(self, presetName: str) -> bool:
        """Switches the wheelbase force-feedback profile matching the active Experience Preset."""


class NoOpWheelbaseAdapter(IWheelbaseController):
    """Default safe fallback adapter when no hardware SDK or Pit House CLI hook is attached."""

    def __init__(self):
        self.lastPreset: str = "Standard"
        self.lastFfbPercent: int = PRESET_FFB_LEVELS["Standard"]

    @property
    def adapterName(self) -> str:
        """Returns adapter label for diagnostics."""
        return "Generic No-Op Wheelbase Hook"

    def applyProfile(self, presetName: str) -> bool:
        """Records the requested preset and FFB percentage without external OS calls."""
        self.lastPreset     = presetName
        self.lastFfbPercent = PRESET_FFB_LEVELS.get(presetName, 70)
        return True


class _DIGuid(ctypes.Structure):
    _fields_ = [
        ("Data1", wintypes.DWORD),
        ("Data2", wintypes.WORD),
        ("Data3", wintypes.WORD),
        ("Data4", ctypes.c_ubyte * 8),
    ]


class _DIDeviceInstanceW(ctypes.Structure):
    _fields_ = [
        ("dwSize", wintypes.DWORD),
        ("guidInstance", _DIGuid),
        ("guidProduct", _DIGuid),
        ("dwDevType", wintypes.DWORD),
        ("tszInstanceName", wintypes.WCHAR * 260),
        ("tszProductName", wintypes.WCHAR * 260),
        ("guidFFDriver", _DIGuid),
        ("wUsagePage", wintypes.WORD),
        ("wUsage", wintypes.WORD),
    ]


class _DIPropHeader(ctypes.Structure):
    _fields_ = [
        ("dwSize", wintypes.DWORD),
        ("dwHeaderSize", wintypes.DWORD),
        ("dwObj", wintypes.DWORD),
        ("dwHow", wintypes.DWORD),
    ]


class _DIPropDword(ctypes.Structure):
    _fields_ = [("diph", _DIPropHeader), ("dwData", wintypes.DWORD)]


def _setDirectInputFfbGain(ffbPercent: int) -> bool:
    """Sets Windows DirectInput global FFB Gain (DIPROP_FFGAIN = 7) on attached FFB wheels."""
    if platform.system() != "Windows":
        return False

    gainVal = max(0, min(10000, int(round(ffbPercent * 100))))
    try:
        k32 = ctypes.windll.kernel32
        k32.GetModuleHandleW.restype = ctypes.c_void_p
        dinput8 = ctypes.windll.dinput8
        dinput8.DirectInput8Create.argtypes = [
            ctypes.c_void_p,
            wintypes.DWORD,
            ctypes.POINTER(_DIGuid),
            ctypes.POINTER(ctypes.c_void_p),
            ctypes.c_void_p,
        ]
        iidDi8 = _DIGuid(
            0xBF798031,
            0x483A,
            0x4DA2,
            (ctypes.c_ubyte * 8)(0xAA, 0x99, 0x5D, 0x64, 0xED, 0x36, 0x97, 0x00),
        )
        di = ctypes.c_void_p()
        if dinput8.DirectInput8Create(k32.GetModuleHandleW(None), 0x0800, ctypes.byref(iidDi8), ctypes.byref(di), None) < 0 or not di.value:
            return False

        vtbl = ctypes.cast(ctypes.cast(di.value, ctypes.POINTER(ctypes.c_void_p)).contents, ctypes.POINTER(ctypes.c_void_p))
        releaseDi    = ctypes.WINFUNCTYPE(wintypes.ULONG, ctypes.c_void_p)(vtbl[2])
        createDevice = ctypes.WINFUNCTYPE(ctypes.c_long, ctypes.c_void_p, ctypes.POINTER(_DIGuid), ctypes.POINTER(ctypes.c_void_p), ctypes.c_void_p)(vtbl[3])
        enumCbType   = ctypes.WINFUNCTYPE(wintypes.BOOL, ctypes.POINTER(_DIDeviceInstanceW), ctypes.c_void_p)
        enumDevices  = ctypes.WINFUNCTYPE(ctypes.c_long, ctypes.c_void_p, wintypes.DWORD, enumCbType, ctypes.c_void_p, wintypes.DWORD)(vtbl[4])

        updatedAny = False

        def _onDevice(instPtr, _ref):
            nonlocal updatedAny
            dev = ctypes.c_void_p()
            if createDevice(di, ctypes.byref(instPtr.contents.guidInstance), ctypes.byref(dev), None) >= 0 and dev.value:
                dvtbl = ctypes.cast(ctypes.cast(dev.value, ctypes.POINTER(ctypes.c_void_p)).contents, ctypes.POINTER(ctypes.c_void_p))
                releaseDev  = ctypes.WINFUNCTYPE(wintypes.ULONG, ctypes.c_void_p)(dvtbl[2])
                setProperty = ctypes.WINFUNCTYPE(ctypes.c_long, ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(_DIPropHeader))(dvtbl[6])
                prop = _DIPropDword()
                prop.diph.dwSize       = ctypes.sizeof(_DIPropDword)
                prop.diph.dwHeaderSize = ctypes.sizeof(_DIPropHeader)
                prop.diph.dwObj        = 0
                prop.diph.dwHow        = 0
                prop.dwData            = gainVal
                if setProperty(dev, ctypes.c_void_p(7), ctypes.byref(prop.diph)) >= 0:
                    updatedAny = True
                releaseDev(dev)
            return True

        # DIEDFL_ATTACHEDONLY (0x0001) | DIEDFL_FORCEFEEDBACK (0x0100)
        enumDevices(di, 0, enumCbType(_onDevice), None, 0x0101)
        releaseDi(di)
        return updatedAny
    except Exception:
        return False


class MozaWheelbaseAdapter(IWheelbaseController):
    """
    Moza Racing DirectDrive adapter applying hardware FFB Gain via Windows DirectInput
    (DIPROP_FFGAIN) plus optional custom Pit House hook callbacks.
    """

    def __init__(self, onApplyHook=None, applyDirectInput: bool = True):
        self._onApplyHook      = onApplyHook
        self._applyDirectInput = bool(applyDirectInput)
        self.lastPreset: str   = "Standard"
        self.lastFfbPercent: int = PRESET_FFB_LEVELS["Standard"]
        self.lastHardwareApplied: bool = False

    @property
    def adapterName(self) -> str:
        """Returns Moza Racing adapter identifier."""
        return "MOZA Racing DirectDrive Adapter"

    def applyProfile(self, presetName: str) -> bool:
        """Applies target Moza FFB percentage via DirectInput DIPROP_FFGAIN and optional hook."""
        self.lastPreset     = presetName
        self.lastFfbPercent = PRESET_FFB_LEVELS.get(presetName, 70)
        if self._applyDirectInput:
            self.lastHardwareApplied = _setDirectInputFfbGain(self.lastFfbPercent)
        if self._onApplyHook is not None:
            try:
                self._onApplyHook(presetName, self.lastFfbPercent)
            except Exception:
                return False
        return True

    def applyFfbPercent(self, ffbPercent: int) -> bool:
        """Directly updates DirectInput FFB Gain percentage (0-100)."""
        self.lastFfbPercent = max(0, min(100, int(ffbPercent)))
        if self._applyDirectInput:
            self.lastHardwareApplied = _setDirectInputFfbGain(self.lastFfbPercent)
        return True


class WheelbaseManager:
    """Coordinates active wheelbase adapter selection and preset synchronization."""

    def __init__(self, adapter: Optional[IWheelbaseController] = None):
        self._adapter: IWheelbaseController = adapter or MozaWheelbaseAdapter()
        self.currentPreset: str = "Standard"
        self.currentFfbPercent: int = PRESET_FFB_LEVELS["Standard"]

    @property
    def adapterName(self) -> str:
        """Returns the active controller adapter display name."""
        return self._adapter.adapterName

    def applyPreset(self, presetName: str) -> int:
        """Applies preset FFB configuration via the active adapter and returns target FFB %."""
        self.currentPreset     = presetName
        self.currentFfbPercent = PRESET_FFB_LEVELS.get(presetName, 70)
        self._adapter.applyProfile(presetName)
        return self.currentFfbPercent

    def applyFfbPercent(self, ffbPercent: int) -> int:
        """Applies an explicit FFB percentage directly to the wheelbase adapter."""
        self.currentFfbPercent = max(0, min(100, int(ffbPercent)))
        if hasattr(self._adapter, "applyFfbPercent"):
            self._adapter.applyFfbPercent(self.currentFfbPercent)
        return self.currentFfbPercent
