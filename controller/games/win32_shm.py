"""Safe read-only Windows Shared Memory reader using ctypes kernel32 APIs."""

import ctypes
import platform
import threading
from ctypes import wintypes

FILE_MAP_READ = 0x0004
_TEAR_GUARD_ATTEMPTS = 3

_kernel32 = None
_kernel32Lock = threading.Lock()


class _MemoryBasicInformation(ctypes.Structure):
    """Win32 MEMORY_BASIC_INFORMATION layout for VirtualQuery region sizing."""

    _fields_ = [
        ("BaseAddress", ctypes.c_void_p),
        ("AllocationBase", ctypes.c_void_p),
        ("AllocationProtect", wintypes.DWORD),
        ("RegionSize", ctypes.c_size_t),
        ("State", wintypes.DWORD),
        ("Protect", wintypes.DWORD),
        ("Type", wintypes.DWORD),
    ]


def _getKernel32():
    """Returns a module-local kernel32 WinDLL with 64-bit-safe argtypes and restype."""
    global _kernel32
    with _kernel32Lock:
        if _kernel32 is None:
            k32 = ctypes.WinDLL("kernel32", use_last_error=True)
            k32.OpenFileMappingW.argtypes = [wintypes.DWORD, wintypes.BOOL, wintypes.LPCWSTR]
            k32.OpenFileMappingW.restype = wintypes.HANDLE

            k32.MapViewOfFile.argtypes = [
                wintypes.HANDLE,
                wintypes.DWORD,
                wintypes.DWORD,
                wintypes.DWORD,
                ctypes.c_size_t,
            ]
            k32.MapViewOfFile.restype = ctypes.c_void_p

            k32.VirtualQuery.argtypes = [
                ctypes.c_void_p,
                ctypes.POINTER(_MemoryBasicInformation),
                ctypes.c_size_t,
            ]
            k32.VirtualQuery.restype = ctypes.c_size_t

            k32.UnmapViewOfFile.argtypes = [ctypes.c_void_p]
            k32.UnmapViewOfFile.restype = wintypes.BOOL

            k32.CloseHandle.argtypes = [wintypes.HANDLE]
            k32.CloseHandle.restype = wintypes.BOOL

            _kernel32 = k32
        return _kernel32


def readWindowsSharedMemory(name: str, maxBytes: int = 8192) -> bytes | None:
    """
    Opens an existing Windows named shared-memory section read-only without creating it.

    Using OpenFileMappingW instead of CreateFileMappingW / mmap(-1, ...) avoids creating a
    premature mapping before the game launches (which breaks AC EVO shared memory).
    """
    if platform.system() != "Windows" or maxBytes <= 0 or not name:
        return None

    kernel32 = _getKernel32()
    hMap = kernel32.OpenFileMappingW(FILE_MAP_READ, False, name)
    if not hMap:
        return None

    viewPtr = None
    try:
        # dwNumberOfBytesToMap=0 maps the entire backing section so VirtualQuery sees its true size.
        viewPtr = kernel32.MapViewOfFile(hMap, FILE_MAP_READ, 0, 0, 0)
        if not viewPtr:
            return None

        mbi = _MemoryBasicInformation()
        queried = kernel32.VirtualQuery(viewPtr, ctypes.byref(mbi), ctypes.sizeof(mbi))
        if queried == 0 or mbi.RegionSize == 0:
            return None

        readSize = min(int(mbi.RegionSize), int(maxBytes))
        if readSize <= 0:
            return None

        # Double-read tear guard rejects frames torn mid-copy by 333 Hz physics writers.
        firstRead = ctypes.string_at(viewPtr, readSize)
        for _ in range(_TEAR_GUARD_ATTEMPTS):
            secondRead = ctypes.string_at(viewPtr, readSize)
            if secondRead == firstRead:
                return secondRead
            firstRead = secondRead
        return None
    finally:
        if viewPtr:
            kernel32.UnmapViewOfFile(viewPtr)
        kernel32.CloseHandle(hMap)
