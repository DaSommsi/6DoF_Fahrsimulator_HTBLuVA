"""Domain models, constants, and Pydantic schemas for the HEXADRIVE queue system."""

from enum import Enum
import re
from typing import Any, Dict, Optional
from pydantic import BaseModel, Field

SYSTEM_NAME     = "HEXADRIVE"
SYSTEM_SUBTITLE = "6DoF Stewart Motion System"
ORG_NAME        = "HTBLuVA Salzburg"

DEFAULT_TRACKS = [
    "Red Bull Ring – Spielberg",
    "Monza – Autodromo Nazionale",
    "Silverstone Circuit",
    "Spa-Francorchamps",
    "Circuit de Monaco",
    "Suzuka International",
]

EXPERIENCE_PRESETS = [
    "Sanft / Besucher",
    "Standard",
    "Intensiv / Racer",
    "Ferner Modus",
    "Testing",
]


class QueueStatus(str, Enum):
    """Lifecycle states for a visitor queue ticket."""

    WAITING   = "WAITING"
    CALLED    = "CALLED"
    ACTIVE    = "ACTIVE"
    COMPLETED = "COMPLETED"
    CANCELLED = "CANCELLED"
    NOSHOW    = "NOSHOW"


class OperatingMode(str, Enum):
    """Operational states of the simulator booth controlling check-in availability."""

    MESSE     = "MESSE"
    FREE_PLAY = "FREE_PLAY"
    WARTUNG   = "WARTUNG"
    TURNIER   = "TURNIER"


TOURNAMENT_FORMATS = {
    "QUALI_KO": "Qualifying + K.O.-Baum",
    "DIRECT_KO": "Direktes 1v1 K.O.-Turnier",
    "TIME_ATTACK": "Time-Attack Shootout",
    "TEAM_CUP": "Team / Klassen-Cup",
    "ELIMINATOR": "Eliminator (Ausscheidung)",
    "KING_OF_THE_HILL": "King of the Hill",
}


class TournamentCreateRequest(BaseModel):
    """Configuration payload to launch a standalone tournament event."""

    name: str = Field(default="HEXADRIVE Cup", min_length=2, max_length=60)
    format: str = Field(default="QUALI_KO")
    trackName: Optional[str] = None
    lockedPreset: str = "Standard"
    lapsPerRun: int = Field(default=2, ge=1, le=20)
    bracketSize: int = Field(default=8, ge=2, le=32)
    trackLimitRule: str = Field(default="PENALTY_2S")
    requireTeam: bool = False
    requireClass: bool = False
    activateMode: bool = True


class TournamentRegisterRequest(BaseModel):
    """Visitor registration request for active standalone tournament mode."""

    nickname: str = Field(default="", min_length=2, max_length=32)
    teamName: str = Field(default="", max_length=40)
    schoolClass: str = Field(default="", max_length=24)
    consentAccepted: bool = True


class TournamentResultSubmitRequest(BaseModel):
    """Result submission payload for active qualifying or bracket match heat."""

    participantId: Optional[int] = None
    matchId: Optional[int] = None
    lapTimeMs: Optional[int] = None
    lapTimeStr: Optional[str] = None
    isValid: bool = True


class CheckinRequest(BaseModel):
    """Visitor check-in payload submitted from mobile QR check-in page."""

    nickname: str = Field(default="", max_length=200)
    email: str = ""
    phone: str = ""
    experiencePreset: str = "Standard"
    consentAccepted: bool = False
    consentGdpr: bool = False
    consentSafetyHealth: bool = False
    consentHeightWeight: bool = False
    consentLiability: bool = False


class AdminLoginRequest(BaseModel):
    """Admin PIN authentication payload."""

    pin: str = Field(..., min_length=1, max_length=32)


class AdminPinChangeRequest(BaseModel):
    """Payload to update the stored admin PIN."""

    currentPin: str = Field(..., min_length=1, max_length=32)
    newPin: str = Field(..., min_length=4, max_length=32)


class CompleteSessionRequest(BaseModel):
    """Optional lap time and round telemetry when ending an active driver session."""

    bestLapMs: Optional[int] = None
    bestLapStr: Optional[str] = None
    lapCount: int = 0
    validLaps: int = 0
    isValidLap: bool = True


class VipInsertRequest(BaseModel):
    """Admin request to insert a VIP guest directly to the top of the waiting list."""

    nickname: str = Field(default="", max_length=200)
    experiencePreset: str = "Standard"
    phone: str = ""
    email: str = ""


class RegularQueueInsertRequest(BaseModel):
    """Admin request to add a walk-in visitor to the end of the waiting list."""

    nickname: str = Field(default="", max_length=200)
    experiencePreset: str = "Standard"
    phone: str = ""
    email: str = ""


class OverlaySelectRequest(BaseModel):
    """Selection payload from Cockpit Overlay or Web Admin to pick/confirm preset."""

    presetName: Optional[str] = None
    direction: Optional[str] = Field(default=None, pattern="^(prev|next)$")
    confirm: bool = False


class LiveMotionUpdateRequest(BaseModel):
    """Temporary live 6DoF motion adjustment sent from tablet/operator controls."""

    presetName: Optional[str] = None
    masterIntensity: Optional[float] = Field(default=None, ge=0.0, le=2.5)
    smoothingAlpha: Optional[float] = Field(default=None, ge=0.05, le=1.0)
    axisScale: Optional[float] = Field(default=None, ge=0.0, le=2.0)
    runningIntervalUs: Optional[int] = Field(default=None, ge=1000, le=10000)
    antiOscillationEnabled: Optional[bool] = None
    antiPogoEnabled: Optional[bool] = None
    washoutEnabled: Optional[bool] = None


class MoveEntryRequest(BaseModel):
    """Admin request to shift a ticket's priority inside the waiting list."""

    direction: str = Field(..., pattern="^(up|down|end|first)$")


class SettingsUpdateRequest(BaseModel):
    """Partial update payload for configurable booth and queue settings."""

    operatingMode: Optional[str] = None
    checkinEnabled: Optional[bool] = None
    slotDurationSec: Optional[int] = Field(default=None, ge=30, le=1800)
    changeoverSec: Optional[int] = Field(default=None, ge=0, le=600)
    callThreshold: Optional[int] = Field(default=None, ge=1, le=10)
    maxQueueSize: Optional[int] = Field(default=None, ge=1, le=200)
    snoozePositions: Optional[int] = Field(default=None, ge=1, le=20)
    maxSnoozeCount: Optional[int] = Field(default=None, ge=0, le=10)
    ipRateLimitEnabled: Optional[bool] = None
    ipCooldownSec: Optional[int] = Field(default=None, ge=5, le=3600)
    minHeightCm: Optional[int] = Field(default=None, ge=100, le=200)
    maxWeightKg: Optional[int] = Field(default=None, ge=50, le=200)
    activeTrack: Optional[str] = None
    targetLaps: Optional[int] = Field(default=None, ge=1, le=50)
    publicBaseUrl: Optional[str] = None
    autoEspStopOnComplete: Optional[bool] = None
    leaderboardScope: Optional[str] = Field(default=None, pattern="^(today|alltime)$")
    allowInvalidLapsInLeaderboard: Optional[bool] = None
    countOutLap: Optional[bool] = None
    lapGracePeriodSec: Optional[int] = Field(default=None, ge=0, le=120)
    overlayCountdownSec: Optional[int] = Field(default=None, ge=5, le=60)
    briefingDurationSec: Optional[int] = Field(default=None, ge=2, le=60)
    endScreenDurationSec: Optional[int] = Field(default=None, ge=3, le=60)
    autoStartAfterConfirm: Optional[bool] = None
    autoCycleEnabled: Optional[bool] = None
    autoTrackSync: Optional[bool] = None
    homingTimeoutSec: Optional[int] = Field(default=None, ge=2, le=30)
    activeGame: Optional[str] = None
    hudDeltaReference: Optional[str] = Field(default=None, pattern="^(session_best|daily_record)$")
    hudShowBestRecord: Optional[bool] = None
    hudShowCenterTiming: Optional[bool] = None
    hudShowHexaStatus: Optional[bool] = None
    hudShowLeftSectorsG: Optional[bool] = None
    hudShowRightTelemetry: Optional[bool] = None
    appTheme: Optional[str] = None
    webTheme: Optional[str] = None


class AppActionRequest(BaseModel):
    """Unified Desktop App command payload dispatching Hub and Motion Studio actions."""

    action: str = Field(..., min_length=1, max_length=64)
    payload: Dict[str, Any] = Field(default_factory=dict)


def parseLapTimeToMs(rawInput: Optional[str]) -> Optional[int]:
    """Parses lap time strings like '1:18.452', '78.452', or '78452' into milliseconds."""
    if rawInput is None:
        return None

    cleaned = rawInput.strip().replace(",", ".")
    if not cleaned:
        return None

    mmSsMsMatch = re.match(r"^(\d+):(\d{1,2})(?:\.(\d{1,3}))?$", cleaned)
    if mmSsMsMatch:
        minutes = int(mmSsMsMatch.group(1))
        seconds = int(mmSsMsMatch.group(2))
        fracStr = mmSsMsMatch.group(3) or "0"
        millis  = int(fracStr.ljust(3, "0"))
        if seconds >= 60:
            return None
        return (minutes * 60 + seconds) * 1000 + millis

    secMsMatch = re.match(r"^(\d+)(?:\.(\d{1,3}))?$", cleaned)
    if secMsMatch:
        whole = int(secMsMatch.group(1))
        frac  = secMsMatch.group(2)
        if frac is None and whole >= 1000:
            return whole
        millis = int((frac or "0").ljust(3, "0"))
        return whole * 1000 + millis

    return None


def formatMsToLapTime(lapMs: Optional[int]) -> str:
    """Formats lap duration in milliseconds as 'M:SS.mmm' for UI display."""
    if lapMs is None or lapMs <= 0:
        return "--:--.---"

    totalSec, millis = divmod(int(lapMs), 1000)
    minutes, seconds = divmod(totalSec, 60)
    return f"{minutes}:{seconds:02d}.{millis:03d}"
