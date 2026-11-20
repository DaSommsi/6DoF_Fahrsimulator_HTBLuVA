"""
SQLite WAL database manager for HEXADRIVE visitor check-in, virtual queue,
lap records, booth settings, and hardened PBKDF2 admin authentication.
"""

from datetime import datetime
import csv
import hashlib
import hmac
import io
import json
import os
import re
import secrets
import sqlite3
import threading
import time
from typing import Any, Dict, List, Optional, Tuple
import uuid

from controller.web.models import (
    DEFAULT_TRACKS,
    EXPERIENCE_PRESETS,
    OperatingMode,
    QueueStatus,
    formatMsToLapTime,
    parseLapTimeToMs,
)

DEFAULT_SETTINGS: Dict[str, Any] = {
    "operatingMode": OperatingMode.MESSE.value,
    "checkinEnabled": True,
    "slotDurationSec": 180,
    "changeoverSec": 45,
    "callThreshold": 3,
    "maxQueueSize": 30,
    "snoozePositions": 3,
    "maxSnoozeCount": 2,
    "ipRateLimitEnabled": False,
    "ipCooldownSec": 60,
    "minHeightCm": 100,
    "maxWeightKg": 120,
    "activeTrack": DEFAULT_TRACKS[0],
    "availableTracks": list(DEFAULT_TRACKS),
    "targetLaps": 3,
    "publicBaseUrl": "http://127.0.0.1:8000",
    "autoEspStopOnComplete": True,
    "leaderboardScope": "today",
    "allowInvalidLapsInLeaderboard": False,
    "countOutLap": False,
    "lapGracePeriodSec": 20,
    "overlayCountdownSec": 15,
    "briefingDurationSec": 8,
    "endScreenDurationSec": 15,
    "autoStartAfterConfirm": True,
    "autoCycleEnabled": True,
    "autoTrackSync": True,
    "homingTimeoutSec": 8,
    "activeGame": "F1 24",
    "hudDeltaReference": "session_best",
    "hudShowBestRecord": True,
    "hudShowCenterTiming": True,
    "hudShowHexaStatus": True,
    "hudShowLeftSectorsG": True,
    "hudShowRightTelemetry": True,
    "appTheme": "",
    "webTheme": "",
    "pauseActive": False,
    "pauseUntilTs": 0.0,
    "pauseReason": "Kurze Standpause — gleich geht es weiter!",
    "allowCheckinDuringPause": True,
    "operatorHotkeysEnabled": True,
}

_VALID_UI_THEMES = (
    "",
    "theme-oled",
    "theme-racing-red",
    "theme-nordic-ice",
    "theme-esport-neon",
    "theme-industrial",
    "theme-moza",
    "theme-light-auto",
)

_BLOCKED_NICKNAME_TERMS = (
    "hitler",
    "nazi",
    "hurensohn",
    "arschloch",
    "wichser",
    "fotze",
    "schlampe",
    "missgeburt",
    "fick",
    "fuck",
    "shit",
    "bitch",
    "nigger",
)

_PBKDF2_ITERATIONS = 120_000
_MAX_FAILED_ATTEMPTS = 5
_ATTEMPT_WINDOW_SEC  = 600.0
_LOCKOUT_DURATION_SEC = 900.0
_SESSION_TTL_SEC      = 43200.0


class QueueError(ValueError):
    """Domain validation error carrying an HTTP status hint for API handlers."""

    def __init__(self, message: str, statusCode: int = 400):
        super().__init__(message)
        self.statusCode = statusCode


class QueueDatabaseManager:
    """
    Thread-safe SQLite WAL persistence manager handling queue ordering,
    wait-time projections, lap rankings, GDPR cleanup, and admin PIN security.
    """

    def __init__(self, dbPath: str = "data/hexadrive_queue.db"):
        self._dbPath = dbPath
        self._lock   = threading.RLock()
        self._adminSessions: Dict[str, float] = {}
        self._recordCelebration: Optional[Dict[str, Any]] = None

        parentDir = os.path.dirname(dbPath)
        if parentDir:
            os.makedirs(parentDir, exist_ok=True)

        self._conn = sqlite3.connect(dbPath, check_same_thread=False)
        self._conn.row_factory = sqlite3.Row
        self._initSchema()
        self._ensureDefaultSettings()

    def close(self) -> None:
        """Closes the underlying SQLite connection safely."""
        with self._lock:
            self._conn.close()

    def _initSchema(self) -> None:
        """Creates tables and enables SQLite WAL concurrency mode."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("PRAGMA journal_mode=WAL;")
            cur.execute("PRAGMA synchronous=NORMAL;")
            cur.execute("PRAGMA foreign_keys=ON;")

            cur.execute(
                """
                CREATE TABLE IF NOT EXISTS queue_entries (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    ticketNumber INTEGER NOT NULL,
                    token TEXT NOT NULL UNIQUE,
                    nickname TEXT NOT NULL,
                    email TEXT NOT NULL DEFAULT '',
                    phone TEXT NOT NULL DEFAULT '',
                    status TEXT NOT NULL,
                    isVip INTEGER NOT NULL DEFAULT 0,
                    positionOrder INTEGER NOT NULL,
                    snoozeCount INTEGER NOT NULL DEFAULT 0,
                    experiencePreset TEXT NOT NULL DEFAULT 'Standard',
                    trackName TEXT NOT NULL,
                    bestLapMs INTEGER NULL,
                    lapCount INTEGER NOT NULL DEFAULT 0,
                    validLaps INTEGER NOT NULL DEFAULT 0,
                    consentGdpr INTEGER NOT NULL DEFAULT 1,
                    consentSafety INTEGER NOT NULL DEFAULT 1,
                    clientIp TEXT NOT NULL DEFAULT '',
                    arrivedAtStand INTEGER NOT NULL DEFAULT 0,
                    createdAt REAL NOT NULL,
                    calledAt REAL NULL,
                    startedAt REAL NULL,
                    completedAt REAL NULL
                );
                """
            )

            cur.execute(
                """
                CREATE TABLE IF NOT EXISTS lap_records (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    entryId INTEGER NOT NULL,
                    nickname TEXT NOT NULL,
                    trackName TEXT NOT NULL,
                    lapTimeMs INTEGER NOT NULL,
                    isValid INTEGER NOT NULL DEFAULT 1,
                    experiencePreset TEXT NOT NULL DEFAULT 'Standard',
                    sessionDate TEXT NOT NULL,
                    createdAt REAL NOT NULL,
                    FOREIGN KEY (entryId) REFERENCES queue_entries(id) ON DELETE CASCADE
                );
                """
            )

            cur.execute(
                """
                CREATE TABLE IF NOT EXISTS system_settings (
                    key TEXT PRIMARY KEY,
                    valueJson TEXT NOT NULL
                );
                """
            )

            cur.execute(
                """
                CREATE TABLE IF NOT EXISTS auth_audit_log (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    clientIp TEXT NOT NULL,
                    success INTEGER NOT NULL,
                    timestamp REAL NOT NULL
                );
                """
            )

            cur.execute(
                """
                CREATE TABLE IF NOT EXISTS track_layouts (
                    trackName TEXT PRIMARY KEY,
                    gameName TEXT NOT NULL DEFAULT 'F1 24',
                    trackLengthM REAL NOT NULL DEFAULT 4318.0,
                    isPointToPoint INTEGER NOT NULL DEFAULT 0,
                    rideCount INTEGER NOT NULL DEFAULT 0,
                    bucketsJson TEXT NOT NULL DEFAULT '{}',
                    updatedAt REAL NOT NULL
                );
                """
            )

            cur.execute(
                """
                CREATE TABLE IF NOT EXISTS track_ghosts (
                    trackName TEXT PRIMARY KEY,
                    nickname TEXT NOT NULL DEFAULT 'Rekord',
                    lapTimeMs INTEGER NOT NULL DEFAULT 0,
                    traceJson TEXT NOT NULL DEFAULT '{}',
                    updatedAt REAL NOT NULL
                );
                """
            )

            cur.execute(
                """
                CREATE TABLE IF NOT EXISTS tournaments (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    name TEXT NOT NULL,
                    format TEXT NOT NULL,
                    status TEXT NOT NULL DEFAULT 'REGISTRATION',
                    trackName TEXT NOT NULL,
                    lockedPreset TEXT NOT NULL DEFAULT 'Standard',
                    lapsPerRun INTEGER NOT NULL DEFAULT 2,
                    bracketSize INTEGER NOT NULL DEFAULT 8,
                    trackLimitRule TEXT NOT NULL DEFAULT 'PENALTY_2S',
                    requireTeam INTEGER NOT NULL DEFAULT 0,
                    requireClass INTEGER NOT NULL DEFAULT 0,
                    currentRound INTEGER NOT NULL DEFAULT 0,
                    kingParticipantId INTEGER NULL,
                    createdAt REAL NOT NULL,
                    startedAt REAL NULL,
                    finishedAt REAL NULL
                );
                """
            )

            cur.execute(
                """
                CREATE TABLE IF NOT EXISTS tournament_participants (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    tournamentId INTEGER NOT NULL,
                    token TEXT NOT NULL UNIQUE,
                    ticketNumber INTEGER NOT NULL DEFAULT 1,
                    nickname TEXT NOT NULL,
                    teamName TEXT NOT NULL DEFAULT '',
                    schoolClass TEXT NOT NULL DEFAULT '',
                    seedRank INTEGER NULL,
                    qualiLapMs INTEGER NULL,
                    bestTournamentLapMs INTEGER NULL,
                    streakWins INTEGER NOT NULL DEFAULT 0,
                    status TEXT NOT NULL DEFAULT 'REGISTERED',
                    eliminatedRound INTEGER NULL,
                    createdAt REAL NOT NULL,
                    FOREIGN KEY (tournamentId) REFERENCES tournaments(id) ON DELETE CASCADE
                );
                """
            )

            cur.execute(
                """
                CREATE TABLE IF NOT EXISTS tournament_matches (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    tournamentId INTEGER NOT NULL,
                    roundIdx INTEGER NOT NULL,
                    matchOrder INTEGER NOT NULL,
                    roundLabel TEXT NOT NULL,
                    playerAId INTEGER NULL,
                    playerBId INTEGER NULL,
                    playerALapMs INTEGER NULL,
                    playerBLapMs INTEGER NULL,
                    playerAGhostJson TEXT NOT NULL DEFAULT '{}',
                    winnerId INTEGER NULL,
                    status TEXT NOT NULL DEFAULT 'PENDING',
                    isGhostDuel INTEGER NOT NULL DEFAULT 0,
                    updatedAt REAL NOT NULL,
                    FOREIGN KEY (tournamentId) REFERENCES tournaments(id) ON DELETE CASCADE
                );
                """
            )

            cur.execute("CREATE INDEX IF NOT EXISTS idx_queue_status_order ON queue_entries(status, positionOrder, id);")
            cur.execute("CREATE INDEX IF NOT EXISTS idx_laps_track_date ON lap_records(trackName, sessionDate, lapTimeMs);")
            try:
                cur.execute("ALTER TABLE queue_entries ADD COLUMN arrivedAtStand INTEGER NOT NULL DEFAULT 0;")
            except sqlite3.OperationalError:
                pass
            self._conn.commit()

    def _ensureDefaultSettings(self) -> None:
        """Seeds missing settings keys and initializes the PBKDF2 admin PIN ('2026')."""
        with self._lock:
            cur = self._conn.cursor()
            for key, defaultVal in DEFAULT_SETTINGS.items():
                cur.execute(
                    "INSERT OR IGNORE INTO system_settings (key, valueJson) VALUES (?, ?)",
                    (key, json.dumps(defaultVal)),
                )

            cur.execute("SELECT valueJson FROM system_settings WHERE key = 'minHeightCm'")
            heightRow = cur.fetchone()
            if heightRow is not None and json.loads(heightRow["valueJson"]) == 140:
                cur.execute(
                    "UPDATE system_settings SET valueJson = ? WHERE key = 'minHeightCm'",
                    (json.dumps(100),),
                )

            cur.execute("SELECT valueJson FROM system_settings WHERE key = 'endScreenDurationSec'")
            endRow = cur.fetchone()
            if endRow is not None and float(json.loads(endRow["valueJson"]) or 0) < 15:
                cur.execute(
                    "UPDATE system_settings SET valueJson = ? WHERE key = 'endScreenDurationSec'",
                    (json.dumps(15),),
                )

            cur.execute("SELECT valueJson FROM system_settings WHERE key = 'adminPinHash'")
            if cur.fetchone() is None:
                salt, pinHash = self._hashPin("2026")
                cur.execute(
                    "INSERT INTO system_settings (key, valueJson) VALUES (?, ?)",
                    ("adminPinSalt", json.dumps(salt)),
                )
                cur.execute(
                    "INSERT INTO system_settings (key, valueJson) VALUES (?, ?)",
                    ("adminPinHash", json.dumps(pinHash)),
                )

            self._conn.commit()

    # =========================================================================
    # SETTINGS & TRACK CONFIGURATION
    # =========================================================================

    def getAllSettings(self) -> Dict[str, Any]:
        """Returns public and configurable system settings (excluding secret PIN hash/salt)."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT key, valueJson FROM system_settings")
            rawMap = {row["key"]: json.loads(row["valueJson"]) for row in cur.fetchall()}

        result = dict(DEFAULT_SETTINGS)
        for key in DEFAULT_SETTINGS:
            if key in rawMap:
                result[key] = rawMap[key]

        return result

    def updateSettings(self, updates: Dict[str, Any]) -> Dict[str, Any]:
        """Persists validated settings updates and returns the updated configuration dictionary."""
        with self._lock:
            current = self.getAllSettings()
            cur = self._conn.cursor()

            for key, val in updates.items():
                if val is None or key not in DEFAULT_SETTINGS:
                    continue

                if key == "publicBaseUrl":
                    val = str(val).strip().rstrip("/") or "http://127.0.0.1:8000"
                elif key == "operatingMode":
                    if val not in (m.value for m in OperatingMode):
                        raise QueueError(f"Ungueltiger Betriebsmodus: {val}", 400)
                elif key in ("appTheme", "webTheme"):
                    cleaned = str(val).strip()
                    val = cleaned if cleaned in _VALID_UI_THEMES else ""
                elif key == "activeTrack":
                    val = str(val).strip()
                    if not val:
                        continue
                    tracks = list(current.get("availableTracks", DEFAULT_TRACKS))
                    if val not in tracks:
                        tracks.append(val)
                        cur.execute(
                            "INSERT OR REPLACE INTO system_settings (key, valueJson) VALUES (?, ?)",
                            ("availableTracks", json.dumps(tracks)),
                        )

                cur.execute(
                    "INSERT OR REPLACE INTO system_settings (key, valueJson) VALUES (?, ?)",
                    (key, json.dumps(val)),
                )

            self._conn.commit()
            return self.getAllSettings()

    # =========================================================================
    # HARDENED ADMIN PIN AUTHENTICATION (PBKDF2 + BRUTE-FORCE LOCKOUT)
    # =========================================================================

    @staticmethod
    def _hashPin(pin: str, saltHex: Optional[str] = None) -> Tuple[str, str]:
        """Hashes an admin PIN using PBKDF2-HMAC-SHA256 with a random 16-byte salt."""
        if saltHex is None:
            saltBytes = secrets.token_bytes(16)
            saltHex   = saltBytes.hex()
        else:
            saltBytes = bytes.fromhex(saltHex)

        digest = hashlib.pbkdf2_hmac("sha256", pin.encode("utf-8"), saltBytes, _PBKDF2_ITERATIONS)
        return saltHex, digest.hex()

    def _getPinCredentials(self) -> Tuple[str, str]:
        """Loads stored PBKDF2 salt and hash from SQLite settings."""
        cur = self._conn.cursor()
        cur.execute("SELECT key, valueJson FROM system_settings WHERE key IN ('adminPinSalt', 'adminPinHash')")
        rows = {row["key"]: json.loads(row["valueJson"]) for row in cur.fetchall()}
        return rows.get("adminPinSalt", ""), rows.get("adminPinHash", "")

    def getLockoutRemainingSec(self, clientIp: str) -> int:
        """Returns remaining brute-force lockout seconds for an IP address (0 if not locked)."""
        with self._lock:
            now = time.time()
            cur = self._conn.cursor()
            cur.execute(
                """
                SELECT timestamp FROM auth_audit_log
                WHERE clientIp = ? AND success = 0 AND timestamp > ?
                ORDER BY timestamp DESC
                """,
                (clientIp, now - _LOCKOUT_DURATION_SEC),
            )
            recentFailures = [row["timestamp"] for row in cur.fetchall()]

            # Clear lock window check if an earlier successful login reset the streak
            cur.execute(
                """
                SELECT MAX(timestamp) AS lastOk FROM auth_audit_log
                WHERE clientIp = ? AND success = 1
                """,
                (clientIp,),
            )
            rowOk = cur.fetchone()
            lastSuccessTs = rowOk["lastOk"] if rowOk and rowOk["lastOk"] else 0.0

            streakFailures = [ts for ts in recentFailures if ts > lastSuccessTs and ts > (now - _ATTEMPT_WINDOW_SEC)]
            if len(streakFailures) >= _MAX_FAILED_ATTEMPTS:
                latestFail = streakFailures[0]
                remaining  = int((latestFail + _LOCKOUT_DURATION_SEC) - now)
                return max(0, remaining)

            recentFromLock = [ts for ts in recentFailures if ts > lastSuccessTs]
            if len(recentFromLock) >= _MAX_FAILED_ATTEMPTS:
                newest = recentFromLock[0]
                if (now - newest) < _LOCKOUT_DURATION_SEC:
                    return int(_LOCKOUT_DURATION_SEC - (now - newest))

            return 0

    def verifyAdminPin(self, pin: str, clientIp: str) -> str:
        """Verifies the admin PIN, enforces lockout on repeated failures, and issues a session token."""
        with self._lock:
            lockedSec = self.getLockoutRemainingSec(clientIp)
            if lockedSec > 0:
                raise QueueError(
                    f"Zu viele Fehlversuche. Zugriff fuer {lockedSec} Sekunden gesperrt.",
                    statusCode=429,
                )

            saltHex, storedHash = self._getPinCredentials()
            _, candidateHash    = self._hashPin(pin, saltHex)
            isValid             = hmac.compare_digest(candidateHash, storedHash)

            self._conn.execute(
                "INSERT INTO auth_audit_log (clientIp, success, timestamp) VALUES (?, ?, ?)",
                (clientIp, 1 if isValid else 0, time.time()),
            )
            self._conn.commit()

            if not isValid:
                lockedNow = self.getLockoutRemainingSec(clientIp)
                if lockedNow > 0:
                    raise QueueError(
                        f"Falscher PIN. IP fuer {lockedNow}s gesperrt.",
                        statusCode=429,
                    )
                raise QueueError("Falscher Admin-PIN.", statusCode=401)

            sessionToken = secrets.token_urlsafe(32)
            self._adminSessions[sessionToken] = time.time() + _SESSION_TTL_SEC
            return sessionToken

    def isAdminTokenValid(self, sessionToken: Optional[str]) -> bool:
        """Validates an active admin bearer token."""
        if not sessionToken:
            return False

        with self._lock:
            now = time.time()
            expired = [tok for tok, exp in self._adminSessions.items() if exp < now]
            for tok in expired:
                del self._adminSessions[tok]

            expTs = self._adminSessions.get(sessionToken)
            return expTs is not None and expTs >= now

    def changeAdminPin(self, currentPin: str, newPin: str, clientIp: str) -> None:
        """Updates the admin PIN after validating the current PIN."""
        cleanedNew = newPin.strip()
        if len(cleanedNew) < 4:
            raise QueueError("Der neue PIN muss mindestens 4 Zeichen lang sein.", 400)

        self.verifyAdminPin(currentPin, clientIp)

        with self._lock:
            saltHex, pinHash = self._hashPin(cleanedNew)
            cur = self._conn.cursor()
            cur.execute(
                "INSERT OR REPLACE INTO system_settings (key, valueJson) VALUES (?, ?)",
                ("adminPinSalt", json.dumps(saltHex)),
            )
            cur.execute(
                "INSERT OR REPLACE INTO system_settings (key, valueJson) VALUES (?, ?)",
                ("adminPinHash", json.dumps(pinHash)),
            )
            self._conn.commit()

    # =========================================================================
    # VISITOR CHECK-IN & QUEUE MANAGEMENT
    # =========================================================================

    @staticmethod
    def _sanitizeNickname(rawName: str) -> str:
        """Validates nickname length, strips HTML/script tags, and checks profanity rules."""
        withoutScripts = re.sub(r"(?is)<script.*?>.*?</script>", "", rawName or "")
        withoutTags = re.sub(r"<[^>]*>", "", withoutScripts)
        cleaned = re.sub(r"[<>\"'`\\;]", "", withoutTags)
        cleaned = " ".join(cleaned.strip().split())
        if len(cleaned) < 2 or len(cleaned) > 20:
            raise QueueError("Der Nickname muss zwischen 2 und 20 Zeichen lang sein.", 400)

        lowered = cleaned.lower()
        for blocked in _BLOCKED_NICKNAME_TERMS:
            if blocked in lowered:
                raise QueueError("Bitte waehle einen angemessenen Nickname.", 400)

        return cleaned

    def _makeUniqueActiveNickname(self, baseName: str) -> str:
        """Appends ' #2', ' #3' if the nickname is already active/waiting in today's queue."""
        cur = self._conn.cursor()
        cur.execute(
            "SELECT nickname FROM queue_entries WHERE status IN ('WAITING', 'CALLED', 'ACTIVE')"
        )
        existingNames = {row["nickname"].lower() for row in cur.fetchall()}

        if baseName.lower() not in existingNames:
            return baseName

        suffix = 2
        while f"{baseName} #{suffix}".lower() in existingNames:
            suffix += 1
        return f"{baseName} #{suffix}"[:24]

    def _getTodayDateStr(self) -> str:
        """Returns the current local calendar date as YYYY-MM-DD."""
        return datetime.now().strftime("%Y-%m-%d")

    def _getNextTicketNumber(self) -> int:
        """Returns sequential ticket number for the current day."""
        todayStart = datetime.now().replace(hour=0, minute=0, second=0, microsecond=0).timestamp()
        cur = self._conn.cursor()
        cur.execute(
            "SELECT COALESCE(MAX(ticketNumber), 0) AS maxNum FROM queue_entries WHERE createdAt >= ?",
            (todayStart,),
        )
        row = cur.fetchone()
        return int(row["maxNum"]) + 1

    def _compactWaitingPositions(self) -> None:
        """Normalizes positionOrder sequentially (1..N) across all WAITING entries."""
        cur = self._conn.cursor()
        cur.execute(
            """
            SELECT id FROM queue_entries
            WHERE status = 'WAITING'
            ORDER BY positionOrder ASC, id ASC
            """
        )
        rows = cur.fetchall()
        for idx, row in enumerate(rows, start=1):
            cur.execute("UPDATE queue_entries SET positionOrder = ? WHERE id = ?", (idx, row["id"]))

    def createCheckinEntry(
        self,
        nickname: str,
        email: str = "",
        phone: str = "",
        experiencePreset: str = "Standard",
        consentAccepted: bool = False,
        consentGdpr: bool = False,
        consentSafetyHealth: bool = False,
        consentHeightWeight: bool = False,
        consentLiability: bool = False,
        clientIp: str = "",
    ) -> Dict[str, Any]:
        """Registers a new visitor in the virtual queue after verifying consent and capacity."""
        legacyAllAccepted = bool(
            consentGdpr and consentSafetyHealth and consentHeightWeight and consentLiability
        )
        if not (consentAccepted or legacyAllAccepted):
            raise QueueError(
                "Bitte bestaetige die Datenschutzbestimmungen, den Haftungsausschluss und die Teilnahmebedingungen.",
                400,
            )

        baseNick = self._sanitizeNickname(nickname)
        preset   = experiencePreset if experiencePreset in EXPERIENCE_PRESETS else "Standard"

        with self._lock:
            settings = self.getAllSettings()
            if settings["operatingMode"] != OperatingMode.MESSE.value:
                raise QueueError(
                    f"Check-in aktuell geschlossen (Modus: {settings['operatingMode']}).",
                    403,
                )

            if not settings["checkinEnabled"]:
                raise QueueError("Der Self-Check-in ist aktuell pausiert.", 403)

            pauseInfo = self.getPauseStatus()
            if pauseInfo["active"] and not pauseInfo["allowCheckin"]:
                raise QueueError(f"Standpause aktiv: {pauseInfo['reason']}", 403)

            cur = self._conn.cursor()
            cur.execute("SELECT COUNT(*) AS cnt FROM queue_entries WHERE status IN ('WAITING', 'CALLED')")
            currentWaiting = int(cur.fetchone()["cnt"])
            if currentWaiting >= int(settings["maxQueueSize"]):
                raise QueueError(
                    "Die maximale Warteschlangen-Groesse ist derzeit erreicht. Bitte versuche es in wenigen Minuten erneut.",
                    409,
                )

            if settings["ipRateLimitEnabled"] and clientIp:
                cooldownCutoff = time.time() - int(settings["ipCooldownSec"])
                cur.execute(
                    """
                    SELECT COUNT(*) AS cnt FROM queue_entries
                    WHERE clientIp = ? AND createdAt > ? AND status IN ('WAITING', 'CALLED', 'ACTIVE')
                    """,
                    (clientIp, cooldownCutoff),
                )
                if int(cur.fetchone()["cnt"]) > 0:
                    raise QueueError(
                        "Von diesem Geraet existiert bereits ein aktives Ticket in der Warteschlange.",
                        429,
                    )

            uniqueNick   = self._makeUniqueActiveNickname(baseNick)
            ticketNumber = self._getNextTicketNumber()
            token        = uuid.uuid4().hex[:12]

            cur.execute("SELECT COALESCE(MAX(positionOrder), 0) AS maxPos FROM queue_entries WHERE status = 'WAITING'")
            nextPos = int(cur.fetchone()["maxPos"]) + 1

            now = time.time()
            cur.execute(
                """
                INSERT INTO queue_entries (
                    ticketNumber, token, nickname, email, phone, status, isVip,
                    positionOrder, snoozeCount, experiencePreset, trackName,
                    consentGdpr, consentSafety, clientIp, createdAt
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    ticketNumber,
                    token,
                    uniqueNick,
                    email.strip()[:120],
                    phone.strip()[:40],
                    QueueStatus.WAITING.value,
                    0,
                    nextPos,
                    0,
                    preset,
                    settings["activeTrack"],
                    1,
                    1,
                    clientIp,
                    now,
                ),
            )
            self._compactWaitingPositions()
            self._conn.commit()
            return self.getTicketStatusPayload(token)

    def insertVipEntry(
        self,
        nickname: str,
        experiencePreset: str = "Standard",
        phone: str = "",
        email: str = "",
    ) -> Dict[str, Any]:
        """Inserts a VIP/sponsor ticket directly at position #1 of the waiting queue."""
        baseNick = self._sanitizeNickname(nickname)
        preset   = experiencePreset if experiencePreset in EXPERIENCE_PRESETS else "Standard"

        with self._lock:
            settings     = self.getAllSettings()
            uniqueNick   = self._makeUniqueActiveNickname(baseNick)
            ticketNumber = self._getNextTicketNumber()
            token        = uuid.uuid4().hex[:12]

            cur = self._conn.cursor()
            cur.execute("UPDATE queue_entries SET positionOrder = positionOrder + 1 WHERE status = 'WAITING'")

            cur.execute(
                """
                INSERT INTO queue_entries (
                    ticketNumber, token, nickname, email, phone, status, isVip,
                    positionOrder, snoozeCount, experiencePreset, trackName,
                    consentGdpr, consentSafety, clientIp, createdAt
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    ticketNumber,
                    token,
                    uniqueNick,
                    email.strip()[:120],
                    phone.strip()[:40],
                    QueueStatus.WAITING.value,
                    1,
                    1,
                    0,
                    preset,
                    settings["activeTrack"],
                    1,
                    1,
                    "vip-admin",
                    time.time(),
                ),
            )
            self._compactWaitingPositions()
            self._conn.commit()
            return self.getTicketStatusPayload(token)

    def insertRegularEntry(
        self,
        nickname: str,
        experiencePreset: str = "Standard",
        phone: str = "",
        email: str = "",
    ) -> Dict[str, Any]:
        """Appends a walk-in visitor without a smartphone to the end of the waiting queue."""
        baseNick = self._sanitizeNickname(nickname)
        preset   = experiencePreset if experiencePreset in EXPERIENCE_PRESETS else "Standard"

        with self._lock:
            settings     = self.getAllSettings()
            uniqueNick   = self._makeUniqueActiveNickname(baseNick)
            ticketNumber = self._getNextTicketNumber()
            token        = uuid.uuid4().hex[:12]

            cur = self._conn.cursor()
            cur.execute("SELECT COALESCE(MAX(positionOrder), 0) AS maxPos FROM queue_entries WHERE status = 'WAITING'")
            nextPos = int(cur.fetchone()["maxPos"]) + 1

            cur.execute(
                """
                INSERT INTO queue_entries (
                    ticketNumber, token, nickname, email, phone, status, isVip,
                    positionOrder, snoozeCount, experiencePreset, trackName,
                    consentGdpr, consentSafety, clientIp, createdAt
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    ticketNumber,
                    token,
                    uniqueNick,
                    email.strip()[:120],
                    phone.strip()[:40],
                    QueueStatus.WAITING.value,
                    0,
                    nextPos,
                    0,
                    preset,
                    settings["activeTrack"],
                    1,
                    1,
                    "walkin-admin",
                    time.time(),
                ),
            )
            self._compactWaitingPositions()
            self._conn.commit()
            return self.getTicketStatusPayload(token)

    def requeueEntryToEnd(self, entryId: int) -> Dict[str, Any]:
        """Moves a delayed or CALLED/WAITING visitor back to the end of the waiting list."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT * FROM queue_entries WHERE id = ?", (entryId,))
            entry = cur.fetchone()
            if entry is None:
                raise QueueError("Eintrag nicht gefunden.", 404)

            if entry["status"] not in (QueueStatus.WAITING.value, QueueStatus.CALLED.value):
                raise QueueError("Nur wartende oder aufgerufene Gaeste koennen ans Ende geschoben werden.", 400)

            cur.execute("SELECT COALESCE(MAX(positionOrder), 0) AS maxPos FROM queue_entries WHERE status = 'WAITING'")
            nextPos = int(cur.fetchone()["maxPos"]) + 1
            cur.execute(
                "UPDATE queue_entries SET status = ?, calledAt = NULL, positionOrder = ? WHERE id = ?",
                (QueueStatus.WAITING.value, nextPos, entryId),
            )
            self._compactWaitingPositions()
            self._conn.commit()
            return self.getTicketStatusPayload(entry["token"])

    def updateEntryPreset(self, entryId: int, presetName: str) -> Dict[str, Any]:
        """Updates the selected Experience Preset for a waiting, called, or active entry."""
        if presetName not in EXPERIENCE_PRESETS:
            raise QueueError("Unbekanntes Fahr-Preset.", 400)

        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT token FROM queue_entries WHERE id = ?", (entryId,))
            row = cur.fetchone()
            if row is None:
                raise QueueError("Eintrag nicht gefunden.", 404)

            cur.execute("UPDATE queue_entries SET experiencePreset = ? WHERE id = ?", (presetName, entryId))
            self._conn.commit()
            return self.getTicketStatusPayload(row["token"])

    def updateDriverLive(
        self,
        entryId: int,
        nickname: Optional[str] = None,
        experiencePreset: Optional[str] = None,
    ) -> Dict[str, Any]:
        """Updates driver nickname and/or preset cleanly even during an active cockpit session."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT * FROM queue_entries WHERE id = ?", (int(entryId),))
            entry = cur.fetchone()
            if entry is None:
                raise QueueError("Fahrer-Eintrag nicht gefunden.", 404)

            newNick = entry["nickname"]
            if nickname is not None and nickname.strip():
                newNick = self._sanitizeNickname(nickname)
            newPreset = entry["experiencePreset"]
            if experiencePreset is not None and experiencePreset in EXPERIENCE_PRESETS:
                newPreset = experiencePreset

            cur.execute(
                "UPDATE queue_entries SET nickname = ?, experiencePreset = ? WHERE id = ?",
                (newNick, newPreset, int(entryId)),
            )
            self._conn.commit()
            return self.getTicketStatusPayload(entry["token"])

    def markTicketArrivedByToken(self, token: str) -> Dict[str, Any]:
        """Marks a visitor as physically arrived at the booth so operators see a green ready indicator."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("UPDATE queue_entries SET arrivedAtStand = 1 WHERE token = ?", (token,))
            if cur.rowcount == 0:
                raise QueueError("Ticket nicht gefunden.", 404)
            self._conn.commit()
            return self.getTicketStatusPayload(token)

    def skipAndLoadNextDriver(self, entryId: Optional[int] = None) -> Dict[str, Any]:
        """Requeues delayed CALLED/WAITING driver to the end and calls the next waiting driver in one click."""
        with self._lock:
            cur = self._conn.cursor()
            if entryId is None:
                cur.execute("SELECT id FROM queue_entries WHERE status = 'CALLED' ORDER BY calledAt ASC, id ASC LIMIT 1")
                row = cur.fetchone()
                targetId = int(row["id"]) if row else None
            else:
                targetId = int(entryId)

            if targetId is not None:
                self.requeueEntryToEnd(targetId)
            nextCalled = self.callDriverById(None)
            return nextCalled

    def setVariablePause(
        self,
        durationMinutes: float = 10.0,
        reason: Optional[str] = None,
        allowCheckin: Optional[bool] = None,
        active: bool = True,
    ) -> Dict[str, Any]:
        """Activates, configures, or ends a timed booth break with live MM:SS countdown."""
        mins = max(0.0, min(120.0, float(durationMinutes)))
        updates: Dict[str, Any] = {
            "pauseActive": bool(active and mins > 0.0),
            "pauseUntilTs": (time.time() + mins * 60.0) if (active and mins > 0.0) else 0.0,
        }
        if reason is not None:
            updates["pauseReason"] = str(reason).strip()[:100] or "Kurze Standpause — gleich geht es weiter!"
        if allowCheckin is not None:
            updates["allowCheckinDuringPause"] = bool(allowCheckin)
        self.updateSettings(updates)
        return self.getPauseStatus()

    def adjustPauseMinutes(self, deltaMinutes: float) -> Dict[str, Any]:
        """Extends or shortens an ongoing booth break dynamically."""
        curPause = self.getPauseStatus()
        curRemSec = curPause["remainingSec"] if curPause["active"] else 0.0
        newMins = max(0.0, min(120.0, (curRemSec / 60.0) + float(deltaMinutes)))
        if newMins <= 0.0:
            return self.setVariablePause(0.0, active=False)
        return self.setVariablePause(
            durationMinutes=newMins,
            reason=curPause["reason"],
            allowCheckin=curPause["allowCheckin"],
            active=True,
        )

    def getPauseStatus(self) -> Dict[str, Any]:
        """Returns live booth break countdown and automatically expires elapsed breaks."""
        settings = self.getAllSettings()
        active = bool(settings.get("pauseActive", False))
        untilTs = float(settings.get("pauseUntilTs", 0.0) or 0.0)
        remSec = max(0, int(round(untilTs - time.time()))) if active else 0
        if active and remSec <= 0:
            self.updateSettings({"pauseActive": False, "pauseUntilTs": 0.0})
            active = False
            remSec = 0
        mins, secs = divmod(remSec, 60)
        return {
            "active": active,
            "remainingSec": remSec,
            "countdownFormatted": f"{mins:02d}:{secs:02d}" if active else "00:00",
            "untilTs": untilTs,
            "reason": str(settings.get("pauseReason", "Kurze Standpause")),
            "allowCheckin": bool(settings.get("allowCheckinDuringPause", True)),
        }

    def getExpandedDailyStats(self) -> Dict[str, Any]:
        """Aggregates extended daily booth throughput, laps, estimated distance km, and preset shares."""
        todayStart = datetime.now().replace(hour=0, minute=0, second=0, microsecond=0).timestamp()
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                """
                SELECT experiencePreset, lapCount, validLaps, bestLapMs, startedAt, completedAt
                FROM queue_entries
                WHERE createdAt >= ? AND status = 'COMPLETED'
                """,
                (todayStart,),
            )
            rows = cur.fetchall()

        completedCount = len(rows)
        totalLaps = sum(max(1, int(r["lapCount"] or 0)) for r in rows) if completedCount else 0
        totalDistanceKm = round(totalLaps * 4.318, 2)
        durations = [
            max(10.0, float(r["completedAt"]) - float(r["startedAt"]))
            for r in rows
            if r["startedAt"] and r["completedAt"]
        ]
        avgDurSec = int(round(sum(durations) / len(durations))) if durations else 0
        validTimes = [int(r["bestLapMs"]) for r in rows if r["bestLapMs"] and int(r["bestLapMs"]) > 0]
        fastestMs = min(validTimes) if validTimes else None

        presetCounts: Dict[str, int] = {}
        for r in rows:
            pName = str(r["experiencePreset"] or "Standard")
            presetCounts[pName] = presetCounts.get(pName, 0) + 1

        spanHours = max(0.5, (time.time() - todayStart) / 3600.0)
        driversPerHour = round(completedCount / spanHours, 1) if completedCount else 0.0

        return {
            "completedDrivers": completedCount,
            "totalLaps": totalLaps,
            "totalDistanceKm": totalDistanceKm,
            "avgSessionDurationSec": avgDurSec,
            "driversPerHour": driversPerHour,
            "fastestLapMs": fastestMs,
            "fastestLapFormatted": formatMsToLapTime(fastestMs),
            "presetBreakdown": presetCounts,
        }

    def snoozeTicketByToken(self, token: str) -> Dict[str, Any]:
        """Pushes a waiting visitor back by configured snoozePositions up to maxSnoozeCount."""
        with self._lock:
            settings = self.getAllSettings()
            cur      = self._conn.cursor()
            cur.execute("SELECT * FROM queue_entries WHERE token = ?", (token,))
            entry = cur.fetchone()
            if entry is None:
                raise QueueError("Ticket nicht gefunden.", 404)

            if entry["status"] != QueueStatus.WAITING.value:
                raise QueueError("Nur wartende Tickets koennen nach hinten geschoben werden.", 400)

            maxSnooze = int(settings["maxSnoozeCount"])
            if int(entry["snoozeCount"]) >= maxSnooze:
                raise QueueError(
                    f"Maximale Anzahl an Verschiebungen ({maxSnooze}x) bereits erreicht.",
                    400,
                )

            self._compactWaitingPositions()
            cur.execute("SELECT id FROM queue_entries WHERE status = 'WAITING' ORDER BY positionOrder ASC, id ASC")
            waitingIds = [row["id"] for row in cur.fetchall()]
            if len(waitingIds) <= 1:
                raise QueueError("Du bist bereits der letzte Platz in der Warteschlange.", 400)

            entryId    = entry["id"]
            currentIdx = waitingIds.index(entryId)
            shift      = int(settings["snoozePositions"])
            targetIdx  = min(len(waitingIds) - 1, currentIdx + shift)
            if targetIdx == currentIdx:
                raise QueueError("Du bist bereits am Ende der Warteschlange.", 400)

            waitingIds.pop(currentIdx)
            waitingIds.insert(targetIdx, entryId)

            for pos, rowId in enumerate(waitingIds, start=1):
                cur.execute("UPDATE queue_entries SET positionOrder = ? WHERE id = ?", (pos, rowId))

            cur.execute(
                "UPDATE queue_entries SET snoozeCount = snoozeCount + 1 WHERE id = ?",
                (entryId,),
            )
            self._conn.commit()
            return self.getTicketStatusPayload(token)

    def cancelTicketByToken(self, token: str) -> Dict[str, Any]:
        """Allows a visitor to cancel their active or waiting ticket."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT * FROM queue_entries WHERE token = ?", (token,))
            entry = cur.fetchone()
            if entry is None:
                raise QueueError("Ticket nicht gefunden.", 404)

            if entry["status"] not in (QueueStatus.WAITING.value, QueueStatus.CALLED.value):
                raise QueueError("Dieses Ticket kann nicht mehr storniert werden.", 400)

            cur.execute(
                "UPDATE queue_entries SET status = ?, completedAt = ? WHERE id = ?",
                (QueueStatus.CANCELLED.value, time.time(), entry["id"]),
            )
            self._compactWaitingPositions()
            self._conn.commit()
            return self.getTicketStatusPayload(token)

    def moveEntryOrder(self, entryId: int, direction: str) -> None:
        """Allows admin to move a waiting entry up, down, to first, or to end."""
        with self._lock:
            self._compactWaitingPositions()
            cur = self._conn.cursor()
            cur.execute("SELECT id FROM queue_entries WHERE status = 'WAITING' ORDER BY positionOrder ASC, id ASC")
            waitingIds = [row["id"] for row in cur.fetchall()]
            if entryId not in waitingIds:
                raise QueueError("Eintrag befindet sich nicht in der Warteliste.", 400)

            idx = waitingIds.index(entryId)
            if direction == "up" and idx > 0:
                waitingIds[idx - 1], waitingIds[idx] = waitingIds[idx], waitingIds[idx - 1]
            elif direction == "down" and idx < len(waitingIds) - 1:
                waitingIds[idx + 1], waitingIds[idx] = waitingIds[idx], waitingIds[idx + 1]
            elif direction == "first":
                waitingIds.pop(idx)
                waitingIds.insert(0, entryId)
            elif direction == "end":
                waitingIds.pop(idx)
                waitingIds.append(entryId)

            for pos, rowId in enumerate(waitingIds, start=1):
                cur.execute("UPDATE queue_entries SET positionOrder = ? WHERE id = ?", (pos, rowId))
            self._conn.commit()

    def callDriverById(self, entryId: Optional[int] = None) -> Dict[str, Any]:
        """Transitions the specified waiting driver (or next #1) to CALLED status."""
        with self._lock:
            cur = self._conn.cursor()
            if entryId is None:
                cur.execute(
                    "SELECT * FROM queue_entries WHERE status = 'WAITING' ORDER BY positionOrder ASC, id ASC LIMIT 1"
                )
            else:
                cur.execute("SELECT * FROM queue_entries WHERE id = ?", (entryId,))
            row = cur.fetchone()
            if row is None:
                raise QueueError("Kein wartender Besucher zum Aufrufen vorhanden.", 404)

            cur.execute(
                "UPDATE queue_entries SET status = ?, calledAt = ? WHERE id = ?",
                (QueueStatus.CALLED.value, time.time(), row["id"]),
            )
            self._compactWaitingPositions()
            self._conn.commit()
            return self.getTicketStatusPayload(row["token"])

    def startDriverSession(self, entryId: Optional[int] = None) -> Dict[str, Any]:
        """
        Starts driving session for the specified CALLED/WAITING entry (or first CALLED/WAITING).
        Completes any lingering ACTIVE session first to guarantee single-driver exclusivity.
        """
        with self._lock:
            cur = self._conn.cursor()
            if entryId is None:
                cur.execute(
                    """
                    SELECT * FROM queue_entries
                    WHERE status IN ('CALLED', 'WAITING')
                    ORDER BY CASE WHEN status = 'CALLED' THEN 0 ELSE 1 END, positionOrder ASC, id ASC
                    LIMIT 1
                    """
                )
            else:
                cur.execute("SELECT * FROM queue_entries WHERE id = ?", (entryId,))
            target = cur.fetchone()
            if target is None:
                raise QueueError("Kein passender Fahrer zum Starten vorhanden.", 404)

            now = time.time()
            cur.execute("SELECT id FROM queue_entries WHERE status = 'ACTIVE'")
            for activeRow in cur.fetchall():
                if activeRow["id"] != target["id"]:
                    cur.execute(
                        "UPDATE queue_entries SET status = ?, completedAt = ? WHERE id = ?",
                        (QueueStatus.COMPLETED.value, now, activeRow["id"]),
                    )

            cur.execute(
                "UPDATE queue_entries SET status = ?, startedAt = ? WHERE id = ?",
                (QueueStatus.ACTIVE.value, now, target["id"]),
            )
            self._compactWaitingPositions()
            self._conn.commit()
            return self.getTicketStatusPayload(target["token"])

    def completeDriverSession(
        self,
        entryId: Optional[int] = None,
        bestLapMs: Optional[int] = None,
        bestLapStr: Optional[str] = None,
        lapCount: int = 0,
        validLaps: int = 0,
        isValidLap: bool = True,
    ) -> Dict[str, Any]:
        """Completes the active session and records valid (or configured invalid) lap times."""
        resolvedLapMs = bestLapMs
        if (resolvedLapMs is None or resolvedLapMs <= 0) and bestLapStr:
            resolvedLapMs = parseLapTimeToMs(bestLapStr)

        with self._lock:
            settings = self.getAllSettings()
            cur = self._conn.cursor()
            if entryId is None:
                cur.execute("SELECT * FROM queue_entries WHERE status = 'ACTIVE' ORDER BY id ASC LIMIT 1")
            else:
                cur.execute("SELECT * FROM queue_entries WHERE id = ?", (entryId,))
            entry = cur.fetchone()
            if entry is None:
                raise QueueError("Keine aktive Fahrt zum Beenden gefunden.", 404)

            allowInvalid = bool(settings.get("allowInvalidLapsInLeaderboard", False))
            hasTime      = resolvedLapMs is not None and resolvedLapMs > 0
            leaderboardOk = hasTime and (bool(isValidLap) or allowInvalid)
            storedValidLaps = (
                int(validLaps if validLaps > 0 else (1 if leaderboardOk else 0))
                if leaderboardOk
                else 0
            )

            now = time.time()
            cur.execute(
                """
                UPDATE queue_entries
                SET status = ?, bestLapMs = ?, lapCount = ?, validLaps = ?, completedAt = ?
                WHERE id = ?
                """,
                (
                    QueueStatus.COMPLETED.value,
                    resolvedLapMs,
                    int(lapCount),
                    storedValidLaps,
                    now,
                    entry["id"],
                ),
            )

            if leaderboardOk:
                cur.execute(
                    """
                    SELECT MIN(lapTimeMs) AS bestMs FROM lap_records
                    WHERE trackName = ? AND isValid = 1
                    """,
                    (entry["trackName"],),
                )
                prevRow = cur.fetchone()
                prevBest = int(prevRow["bestMs"]) if prevRow and prevRow["bestMs"] else None

                cur.execute(
                    """
                    INSERT INTO lap_records (
                        entryId, nickname, trackName, lapTimeMs, isValid,
                        experiencePreset, sessionDate, createdAt
                    ) VALUES (?, ?, ?, ?, 1, ?, ?, ?)
                    """,
                    (
                        entry["id"],
                        entry["nickname"],
                        entry["trackName"],
                        int(resolvedLapMs),
                        entry["experiencePreset"],
                        self._getTodayDateStr(),
                        now,
                    ),
                )
                if prevBest is None or int(resolvedLapMs) <= prevBest:
                    self._recordCelebration = {
                        "nickname": entry["nickname"],
                        "trackName": entry["trackName"],
                        "lapTimeMs": int(resolvedLapMs),
                        "lapTimeFormatted": formatMsToLapTime(resolvedLapMs),
                        "triggeredAt": now,
                    }

            self._compactWaitingPositions()
            self._conn.commit()
            return self.getTicketStatusPayload(entry["token"])

    def markNoShow(self, entryId: int) -> None:
        """Marks a waiting or called visitor as NOSHOW and compacts the remaining queue."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                "UPDATE queue_entries SET status = ?, completedAt = ? WHERE id = ?",
                (QueueStatus.NOSHOW.value, time.time(), entryId),
            )
            if cur.rowcount == 0:
                raise QueueError("Eintrag nicht gefunden.", 404)
            self._compactWaitingPositions()
            self._conn.commit()

    # =========================================================================
    # WAIT-TIME FORECAST, STATE PROJECTION & RANKINGS
    # =========================================================================

    def _computeWaitForecastMap(self, settings: Dict[str, Any]) -> Tuple[Optional[dict], List[dict], List[dict], int]:
        """Computes active driver, called drivers, waiting list with dynamic wait estimates, and remaining active sec."""
        cur = self._conn.cursor()
        cur.execute("SELECT * FROM queue_entries WHERE status = 'ACTIVE' ORDER BY id ASC LIMIT 1")
        activeRow = cur.fetchone()

        cur.execute("SELECT * FROM queue_entries WHERE status = 'CALLED' ORDER BY calledAt ASC, id ASC")
        calledRows = [dict(r) for r in cur.fetchall()]

        cur.execute("SELECT * FROM queue_entries WHERE status = 'WAITING' ORDER BY positionOrder ASC, id ASC")
        waitingRows = [dict(r) for r in cur.fetchall()]

        slotSec       = int(settings["slotDurationSec"])
        changeoverSec = int(settings["changeoverSec"])
        cycleSec      = slotSec + changeoverSec
        now           = time.time()

        remainingActiveSec = 0
        activeDict         = dict(activeRow) if activeRow else None
        if activeDict and activeDict.get("startedAt"):
            elapsed            = max(0, int(now - float(activeDict["startedAt"])))
            remainingActiveSec = max(15, slotSec - elapsed)
            activeDict["remainingSec"] = remainingActiveSec
            activeDict["elapsedSec"]   = elapsed

        for idx, cRow in enumerate(calledRows):
            cRow["queuePosition"]     = idx + 1
            cRow["estimatedWaitSec"]  = 0 if (activeDict is None and idx == 0) else (remainingActiveSec + idx * cycleSec)
            cRow["estimatedStartTs"]  = now + cRow["estimatedWaitSec"]

        calledCount = len(calledRows)
        for idx, wRow in enumerate(waitingRows):
            waitIndex = idx + 1
            if activeDict is not None:
                waitSec = remainingActiveSec + (calledCount + waitIndex - 1) * cycleSec
            else:
                waitSec = (calledCount + waitIndex - 1) * cycleSec

            wRow["queuePosition"]    = calledCount + waitIndex
            wRow["waitingPosition"]  = waitIndex
            wRow["estimatedWaitSec"] = waitSec
            wRow["estimatedStartTs"] = now + waitSec

        return activeDict, calledRows, waitingRows, remainingActiveSec

    def _computeRanksForEntry(self, entryDict: dict) -> Dict[str, Any]:
        """Computes today's rank and all-time track rank for a completed session."""
        bestLapMs = entryDict.get("bestLapMs")
        validLaps = int(entryDict.get("validLaps") or 0)
        if not bestLapMs or bestLapMs <= 0 or validLaps <= 0:
            return {
                "dailyRank": None,
                "dailyTotal": 0,
                "allTimeRank": None,
                "allTimeTotal": 0,
                "bestLapFormatted": formatMsToLapTime(bestLapMs),
            }

        trackName = entryDict["trackName"]
        todayStr  = datetime.fromtimestamp(entryDict["completedAt"] or time.time()).strftime("%Y-%m-%d")

        dailyBoard   = self.getLeaderboard(trackName=trackName, scope="today", limit=500)
        allTimeBoard = self.getLeaderboard(trackName=trackName, scope="alltime", limit=1000)

        dailyRank = next(
            (i + 1 for i, item in enumerate(dailyBoard) if item["entryId"] == entryDict["id"]),
            None,
        )
        allTimeRank = next(
            (i + 1 for i, item in enumerate(allTimeBoard) if item["entryId"] == entryDict["id"]),
            None,
        )

        # Fallback if a driver drove multiple times and a faster run ranked higher
        if dailyRank is None:
            fasterCount = sum(1 for item in dailyBoard if item["lapTimeMs"] < bestLapMs)
            dailyRank   = fasterCount + 1
        if allTimeRank is None:
            fasterAll   = sum(1 for item in allTimeBoard if item["lapTimeMs"] < bestLapMs)
            allTimeRank = fasterAll + 1

        return {
            "dailyRank": dailyRank,
            "dailyTotal": len(dailyBoard),
            "allTimeRank": allTimeRank,
            "allTimeTotal": len(allTimeBoard),
            "bestLapFormatted": formatMsToLapTime(bestLapMs),
            "sessionDate": todayStr,
        }

    def getTicketStatusPayload(self, token: str) -> Dict[str, Any]:
        """Builds the complete live-ticker / result payload for a single visitor token."""
        with self._lock:
            settings = self.getAllSettings()
            cur      = self._conn.cursor()
            cur.execute("SELECT * FROM queue_entries WHERE token = ?", (token,))
            row = cur.fetchone()
            if row is None:
                raise QueueError("Ticket nicht gefunden.", 404)

            entry = dict(row)
            activeDict, calledRows, waitingRows, _ = self._computeWaitForecastMap(settings)

            queuePos         = None
            estimatedWaitSec = 0
            estimatedStartTs = time.time()
            alertStage       = 0
            isPaused         = (settings["operatingMode"] != OperatingMode.MESSE.value)

            if entry["status"] == QueueStatus.CALLED.value:
                match            = next((c for c in calledRows if c["id"] == entry["id"]), None)
                queuePos         = match["queuePosition"] if match else 1
                estimatedWaitSec = 0
                alertStage       = 2
            elif entry["status"] == QueueStatus.WAITING.value:
                match = next((w for w in waitingRows if w["id"] == entry["id"]), None)
                if match:
                    queuePos         = match["queuePosition"]
                    estimatedWaitSec = match["estimatedWaitSec"]
                    estimatedStartTs = match["estimatedStartTs"]
                    if queuePos <= int(settings["callThreshold"]):
                        alertStage = 1

            ranks = (
                self._computeRanksForEntry(entry)
                if entry["status"] == QueueStatus.COMPLETED.value
                else {
                    "dailyRank": None,
                    "dailyTotal": 0,
                    "allTimeRank": None,
                    "allTimeTotal": 0,
                    "bestLapFormatted": formatMsToLapTime(entry.get("bestLapMs")),
                }
            )

            maxSnooze = int(settings["maxSnoozeCount"])
            snoozeUsed = int(entry["snoozeCount"])

            return {
                "id": entry["id"],
                "ticketNumber": entry["ticketNumber"],
                "token": entry["token"],
                "nickname": entry["nickname"],
                "status": entry["status"],
                "isVip": bool(entry["isVip"]),
                "arrivedAtStand": bool(entry["arrivedAtStand"]) if "arrivedAtStand" in entry.keys() else False,
                "experiencePreset": entry["experiencePreset"],
                "trackName": entry["trackName"],
                "queuePosition": queuePos,
                "totalWaiting": len(waitingRows) + len(calledRows),
                "estimatedWaitSec": estimatedWaitSec,
                "estimatedStartTs": estimatedStartTs,
                "alertStage": alertStage,
                "callThreshold": int(settings["callThreshold"]),
                "snoozeCount": snoozeUsed,
                "maxSnoozeCount": maxSnooze,
                "snoozesRemaining": max(0, maxSnooze - snoozeUsed),
                "snoozePositions": int(settings["snoozePositions"]),
                "operatingMode": settings["operatingMode"],
                "webTheme": settings.get("webTheme", ""),
                "isPaused": isPaused,
                "activeDriverNickname": activeDict["nickname"] if activeDict else None,
                "bestLapMs": entry["bestLapMs"],
                "bestLapFormatted": ranks["bestLapFormatted"],
                "dailyRank": ranks["dailyRank"],
                "dailyTotal": ranks["dailyTotal"],
                "allTimeRank": ranks["allTimeRank"],
                "allTimeTotal": ranks["allTimeTotal"],
                "createdAt": entry["createdAt"],
                "completedAt": entry["completedAt"],
            }

    def getLeaderboard(
        self,
        trackName: Optional[str] = None,
        scope: str = "today",
        limit: int = 10,
    ) -> List[Dict[str, Any]]:
        """Returns sorted top valid lap times for the requested track and scope."""
        with self._lock:
            settings    = self.getAllSettings()
            targetTrack = trackName or settings["activeTrack"]
            todayStr    = self._getTodayDateStr()
            cur         = self._conn.cursor()

            if scope == "today":
                cur.execute(
                    """
                    SELECT id, entryId, nickname, trackName, lapTimeMs, experiencePreset, sessionDate, createdAt
                    FROM lap_records
                    WHERE trackName = ? AND sessionDate = ? AND isValid = 1
                    ORDER BY lapTimeMs ASC, createdAt ASC
                    LIMIT ?
                    """,
                    (targetTrack, todayStr, int(limit)),
                )
            else:
                cur.execute(
                    """
                    SELECT id, entryId, nickname, trackName, lapTimeMs, experiencePreset, sessionDate, createdAt
                    FROM lap_records
                    WHERE trackName = ? AND isValid = 1
                    ORDER BY lapTimeMs ASC, createdAt ASC
                    LIMIT ?
                    """,
                    (targetTrack, int(limit)),
                )

            results = []
            for idx, row in enumerate(cur.fetchall(), start=1):
                item = dict(row)
                item["rank"]             = idx
                item["lapTimeFormatted"] = formatMsToLapTime(item["lapTimeMs"])
                results.append(item)
            return results

    @staticmethod
    def _stripSensitiveFields(rowDict: dict) -> dict:
        """Removes PII (email, phone, clientIp) for public Stand-TV and unauthenticated payloads."""
        return {
            "id": rowDict["id"],
            "ticketNumber": rowDict["ticketNumber"],
            "nickname": rowDict["nickname"],
            "status": rowDict["status"],
            "isVip": bool(rowDict["isVip"]),
            "experiencePreset": rowDict["experiencePreset"],
            "trackName": rowDict["trackName"],
            "queuePosition": rowDict.get("queuePosition"),
            "estimatedWaitSec": rowDict.get("estimatedWaitSec", 0),
            "estimatedStartTs": rowDict.get("estimatedStartTs", time.time()),
            "remainingSec": rowDict.get("remainingSec"),
            "elapsedSec": rowDict.get("elapsedSec"),
            "arrivedAtStand": bool(rowDict.get("arrivedAtStand", 0)),
        }

    def getPublicState(self, hardwareStatus: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        """Builds the PII-free broadcast payload for Stand-TV, check-in page, and overlay."""
        with self._lock:
            settings = self.getAllSettings()
            activeDict, calledRows, waitingRows, _ = self._computeWaitForecastMap(settings)

            slotSec       = int(settings["slotDurationSec"])
            changeoverSec = int(settings["changeoverSec"])
            cycleSec      = slotSec + changeoverSec

            waitingCount = len(waitingRows) + len(calledRows)
            if activeDict is not None:
                nextEstimateSec = int(activeDict.get("remainingSec", slotSec)) + waitingCount * cycleSec
            else:
                nextEstimateSec = waitingCount * cycleSec

            scope     = settings.get("leaderboardScope", "today")
            boardRows = self.getLeaderboard(trackName=settings["activeTrack"], scope=scope, limit=10)

            return {
                "serverTime": time.time(),
                "settings": {
                    "operatingMode": settings["operatingMode"],
                    "checkinEnabled": settings["checkinEnabled"],
                    "slotDurationSec": slotSec,
                    "changeoverSec": changeoverSec,
                    "callThreshold": settings["callThreshold"],
                    "maxQueueSize": settings["maxQueueSize"],
                    "snoozePositions": settings["snoozePositions"],
                    "maxSnoozeCount": settings["maxSnoozeCount"],
                    "minHeightCm": settings["minHeightCm"],
                    "maxWeightKg": settings["maxWeightKg"],
                    "activeTrack": settings["activeTrack"],
                    "availableTracks": settings["availableTracks"],
                    "targetLaps": settings["targetLaps"],
                    "publicBaseUrl": settings["publicBaseUrl"],
                    "leaderboardScope": scope,
                    "allowInvalidLapsInLeaderboard": settings["allowInvalidLapsInLeaderboard"],
                    "countOutLap": settings["countOutLap"],
                    "overlayCountdownSec": settings["overlayCountdownSec"],
                    "endScreenDurationSec": settings["endScreenDurationSec"],
                    "activeGame": settings["activeGame"],
                    "hudDeltaReference": settings["hudDeltaReference"],
                    "hudShowBestRecord": bool(settings["hudShowBestRecord"]),
                    "hudShowCenterTiming": bool(settings["hudShowCenterTiming"]),
                    "hudShowHexaStatus": bool(settings["hudShowHexaStatus"]),
                    "hudShowLeftSectorsG": bool(settings["hudShowLeftSectorsG"]),
                    "hudShowRightTelemetry": bool(settings["hudShowRightTelemetry"]),
                    "appTheme": settings.get("appTheme", ""),
                    "webTheme": settings.get("webTheme", ""),
                },
                "activeDriver": self._stripSensitiveFields(activeDict) if activeDict else None,
                "calledDrivers": [self._stripSensitiveFields(c) for c in calledRows],
                "waitingQueue": [self._stripSensitiveFields(w) for w in waitingRows],
                "queueCount": waitingCount,
                "nextCheckinWaitSec": nextEstimateSec,
                "leaderboard": boardRows,
                "recordCelebration": self.getActiveRecordCelebration(),
                "pause": self.getPauseStatus(),
                "dailyStats": self.getExpandedDailyStats(),
                "hardware": hardwareStatus or {
                    "connected": False,
                    "stateId": 0,
                    "stateName": "WARTET",
                    "eStopActive": False,
                },
            }

    def getAdminState(self, hardwareStatus: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        """Extends the public state with admin-only fields (contact phone/email & completed history)."""
        with self._lock:
            state    = self.getPublicState(hardwareStatus=hardwareStatus)
            settings = self.getAllSettings()
            activeDict, calledRows, waitingRows, _ = self._computeWaitForecastMap(settings)

            cur = self._conn.cursor()
            cur.execute(
                """
                SELECT id, ticketNumber, token, nickname, status, bestLapMs, completedAt, trackName
                FROM queue_entries
                WHERE status IN ('COMPLETED', 'NOSHOW', 'CANCELLED')
                ORDER BY completedAt DESC, id DESC
                LIMIT 15
                """
            )
            recentHistory = []
            for r in cur.fetchall():
                d = dict(r)
                d["bestLapFormatted"] = formatMsToLapTime(d["bestLapMs"])
                recentHistory.append(d)

            state["settings"]      = settings
            state["adminQueue"]    = {
                "activeDriver": activeDict,
                "calledDrivers": calledRows,
                "waitingQueue": waitingRows,
                "recentHistory": recentHistory,
            }
            return state

    # =========================================================================
    # GDPR CLEANUP, DAILY RESET & CSV EXPORT
    # =========================================================================

    def anonymizeContactData(self) -> int:
        """Removes personal contact info (email, phone, IP) while retaining anonymized lap records."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                """
                UPDATE queue_entries
                SET email = '', phone = '', clientIp = ''
                WHERE email != '' OR phone != '' OR clientIp != ''
                """
            )
            affected = cur.rowcount
            self._conn.commit()
            return affected

    def resetDailyQueue(self) -> int:
        """Cancels remaining open tickets for a clean start on the next exhibition day."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                """
                UPDATE queue_entries
                SET status = ?, completedAt = ?
                WHERE status IN ('WAITING', 'CALLED', 'ACTIVE')
                """,
                (QueueStatus.CANCELLED.value, time.time()),
            )
            affected = cur.rowcount
            self._conn.commit()
            return affected

    def exportCsvData(self) -> str:
        """Exports all queue entries and recorded lap times into a UTF-8 CSV string."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                """
                SELECT ticketNumber, nickname, status, isVip, experiencePreset, trackName,
                       bestLapMs, email, phone, createdAt, startedAt, completedAt
                FROM queue_entries
                ORDER BY id ASC
                """
            )
            rows = cur.fetchall()

        output = io.StringIO()
        writer = csv.writer(output, delimiter=";")
        writer.writerow([
            "TicketNr",
            "Nickname",
            "Status",
            "VIP",
            "Preset",
            "Strecke",
            "Bestzeit",
            "BestzeitMs",
            "Email",
            "Telefon",
            "Erstellt",
            "Gestartet",
            "Beendet",
        ])

        for r in rows:
            createdStr   = datetime.fromtimestamp(r["createdAt"]).strftime("%Y-%m-%d %H:%M:%S")
            startedStr   = datetime.fromtimestamp(r["startedAt"]).strftime("%Y-%m-%d %H:%M:%S") if r["startedAt"] else ""
            completedStr = datetime.fromtimestamp(r["completedAt"]).strftime("%Y-%m-%d %H:%M:%S") if r["completedAt"] else ""
            writer.writerow([
                r["ticketNumber"],
                r["nickname"],
                r["status"],
                "Ja" if r["isVip"] else "Nein",
                r["experiencePreset"],
                r["trackName"],
                formatMsToLapTime(r["bestLapMs"]),
                r["bestLapMs"] or "",
                r["email"],
                r["phone"],
                createdStr,
                startedStr,
                completedStr,
            ])

        return output.getvalue()

    # =========================================================================
    # TRACK LAYOUTS, RECORD GHOST & CELEBRATION BANNER
    # =========================================================================

    def getActiveRecordCelebration(self) -> Optional[Dict[str, Any]]:
        """Returns active new track record celebration banner for 8 seconds after trigger."""
        with self._lock:
            if not self._recordCelebration:
                return None
            if (time.time() - float(self._recordCelebration.get("triggeredAt", 0.0))) > 8.0:
                self._recordCelebration = None
                return None
            return dict(self._recordCelebration)

    def saveTrackLayout(
        self,
        trackName: str,
        trackLengthM: float,
        isPointToPoint: bool,
        rideCount: int,
        buckets: Dict[str, Any],
        gameName: str = "F1 24",
    ) -> None:
        """Persists averaged 2D world coordinate buckets for a circuit or rally stage."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                """
                INSERT INTO track_layouts (trackName, gameName, trackLengthM, isPointToPoint, rideCount, bucketsJson, updatedAt)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(trackName) DO UPDATE SET
                    gameName = excluded.gameName,
                    trackLengthM = excluded.trackLengthM,
                    isPointToPoint = excluded.isPointToPoint,
                    rideCount = excluded.rideCount,
                    bucketsJson = excluded.bucketsJson,
                    updatedAt = excluded.updatedAt
                """,
                (
                    trackName,
                    gameName,
                    float(trackLengthM),
                    1 if isPointToPoint else 0,
                    int(rideCount),
                    json.dumps(buckets),
                    time.time(),
                ),
            )
            self._conn.commit()

    def loadTrackLayout(self, trackName: str) -> Optional[Dict[str, Any]]:
        """Loads persisted multi-ride 2D coordinate buckets for trackName."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT * FROM track_layouts WHERE trackName = ?", (trackName,))
            row = cur.fetchone()
            if row is None:
                return None
            return {
                "trackName": row["trackName"],
                "gameName": row["gameName"],
                "trackLengthM": float(row["trackLengthM"]),
                "isPointToPoint": bool(row["isPointToPoint"]),
                "rideCount": int(row["rideCount"]),
                "buckets": json.loads(row["bucketsJson"] or "{}"),
            }

    def saveTrackGhost(self, trackName: str, nickname: str, lapTimeMs: int, trace: Dict[str, Any]) -> None:
        """Persists fastest valid distance-to-time ghost trace for trackName."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute(
                """
                INSERT INTO track_ghosts (trackName, nickname, lapTimeMs, traceJson, updatedAt)
                VALUES (?, ?, ?, ?, ?)
                ON CONFLICT(trackName) DO UPDATE SET
                    nickname = excluded.nickname,
                    lapTimeMs = excluded.lapTimeMs,
                    traceJson = excluded.traceJson,
                    updatedAt = excluded.updatedAt
                """,
                (trackName, nickname, int(lapTimeMs), json.dumps(trace), time.time()),
            )
            self._conn.commit()

    def loadTrackGhost(self, trackName: str) -> Optional[Dict[str, Any]]:
        """Loads persisted fastest valid ghost trace for trackName."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("SELECT * FROM track_ghosts WHERE trackName = ?", (trackName,))
            row = cur.fetchone()
            if row is None:
                return None
            return {
                "nickname": row["nickname"],
                "lapTimeMs": int(row["lapTimeMs"]),
                "trace": json.loads(row["traceJson"] or "{}"),
                "updatedAt": float(row["updatedAt"]),
            }

    def deleteTrackLayoutAndGhost(self, trackName: str) -> None:
        """Deletes persisted learned layout and record ghost so track map can re-learn."""
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("DELETE FROM track_layouts WHERE trackName = ?", (trackName,))
            cur.execute("DELETE FROM track_ghosts WHERE trackName = ?", (trackName,))
            self._conn.commit()
