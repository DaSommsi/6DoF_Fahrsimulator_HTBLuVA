"""Standalone Tournament Engine supporting 6 competition modes, Hot-Seat Ghost Duels, and SVG Bracket state."""

import json
import math
import random
import re
import time
import uuid
from typing import Any, Dict, List, Optional

from controller.web.database import QueueDatabaseManager, QueueError
from controller.web.models import TOURNAMENT_FORMATS, OperatingMode, formatMsToLapTime, parseLapTimeToMs


def _seedBracketOrder(size: int) -> List[int]:
    """Builds standard mirrored bracket seeding order (e.g. 8 -> [1,8, 4,5, 2,7, 3,6])."""
    seeds = [1, 2]
    while len(seeds) < size:
        nextSize = len(seeds) * 2
        expanded: List[int] = []
        for s in seeds:
            expanded.append(s)
            expanded.append(nextSize + 1 - s)
        seeds = expanded
    return seeds[:size]


class TournamentEngine:
    """
    Standalone competition engine for HEXADRIVE operating completely independently from MESSE mode.
    Supports:
      - QUALI_KO (Qualifying -> Top N K.O. Bracket with Byes)
      - DIRECT_KO (Immediate 1v1 Bracket)
      - TIME_ATTACK (Leaderboard Shootout)
      - TEAM_CUP (School Class / Team aggregate cup)
      - ELIMINATOR (Cut slowest participants per round)
      - KING_OF_THE_HILL (Reigning king defends throne vs challengers)
    """

    def __init__(self, dbManager: QueueDatabaseManager, trackMapBuilder=None):
        self.db = dbManager
        self.trackMapBuilder = trackMapBuilder
        self._activeHeat: Optional[Dict[str, Any]] = None

    @staticmethod
    def _cleanName(raw: str, maxLen: int = 32) -> str:
        clean = re.sub(r"[\r\n\t<>]+", " ", (raw or "")).strip()
        clean = re.sub(r"\s{2,}", " ", clean)
        if len(clean) < 2:
            raise QueueError("Bitte einen gültigen Turnier-Namen (min. 2 Zeichen) angeben.", 400)
        return clean[:maxLen]

    def _getActiveTournamentRow(self) -> Optional[dict]:
        with self.db._lock:
            cur = self.db._conn.cursor()
            cur.execute("SELECT * FROM tournaments ORDER BY id DESC LIMIT 1")
            row = cur.fetchone()
            return dict(row) if row else None

    def createTournament(
        self,
        name: str = "HEXADRIVE Cup",
        format: str = "QUALI_KO",
        trackName: Optional[str] = None,
        lockedPreset: str = "Standard",
        lapsPerRun: int = 2,
        bracketSize: int = 8,
        trackLimitRule: str = "PENALTY_2S",
        requireTeam: bool = False,
        requireClass: bool = False,
        activateMode: bool = True,
    ) -> Dict[str, Any]:
        """Creates a new standalone tournament and optionally activates TURNIER mode."""
        fmt = format if format in TOURNAMENT_FORMATS else "QUALI_KO"
        settings = self.db.getAllSettings()
        targetTrack = trackName or settings["activeTrack"]
        powerSize = 4 if bracketSize <= 4 else (8 if bracketSize <= 8 else 16)
        rule = "DISQUALIFY" if trackLimitRule == "DISQUALIFY" else "PENALTY_2S"

        with self.db._lock:
            cur = self.db._conn.cursor()
            now = time.time()
            cur.execute(
                """
                INSERT INTO tournaments (
                    name, format, status, trackName, lockedPreset, lapsPerRun,
                    bracketSize, trackLimitRule, requireTeam, requireClass, createdAt
                ) VALUES (?, ?, 'REGISTRATION', ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    self._cleanName(name, 60),
                    fmt,
                    targetTrack,
                    lockedPreset,
                    max(1, min(20, int(lapsPerRun))),
                    powerSize,
                    rule,
                    1 if requireTeam else 0,
                    1 if requireClass else 0,
                    now,
                ),
            )
            self.db._conn.commit()
            self._activeHeat = None

        if activateMode:
            self.db.updateSettings({"operatingMode": OperatingMode.TURNIER.value, "activeTrack": targetTrack})

        return self.getPublicTournamentState()

    def registerParticipant(
        self,
        nickname: str,
        teamName: str = "",
        schoolClass: str = "",
        tournamentId: Optional[int] = None,
    ) -> Dict[str, Any]:
        """Registers a driver (with optional team/class) into the active tournament."""
        nick = self._cleanName(nickname, 24)
        team = re.sub(r"[\r\n\t<>]+", " ", (teamName or "")).strip()[:40]
        cls = re.sub(r"[\r\n\t<>]+", " ", (schoolClass or "")).strip()[:24]

        with self.db._lock:
            trn = self._getActiveTournamentRow()
            if trn is None:
                self.createTournament(activateMode=False)
                trn = self._getActiveTournamentRow()
            tid = int(tournamentId or trn["id"])
            cur = self.db._conn.cursor()
            cur.execute("SELECT COUNT(*) AS cnt FROM tournament_participants WHERE tournamentId = ?", (tid,))
            ticketNum = int(cur.fetchone()["cnt"]) + 1
            tok = f"trn_{uuid.uuid4().hex[:10]}"
            cur.execute(
                """
                INSERT INTO tournament_participants (
                    tournamentId, token, ticketNumber, nickname, teamName, schoolClass, status, createdAt
                ) VALUES (?, ?, ?, ?, ?, ?, 'REGISTERED', ?)
                """,
                (tid, tok, ticketNum, nick, team, cls, time.time()),
            )
            pId = cur.lastrowid
            self.db._conn.commit()
            return self.getParticipantTicketPayload(tok) or {"id": pId, "token": tok, "nickname": nick}

    def generateBracketOrAdvance(self, tournamentId: Optional[int] = None, shuffleDirect: bool = False) -> Dict[str, Any]:
        """Builds K.O. Bracket tree (with Byes/Lucky Losers) or starts active Elimination/Shootout round."""
        with self.db._lock:
            trn = self._getActiveTournamentRow()
            if trn is None:
                raise QueueError("Kein aktives Turnier gefunden.", 404)
            tid = int(tournamentId or trn["id"])
            cur = self.db._conn.cursor()
            cur.execute("SELECT * FROM tournament_participants WHERE tournamentId = ? ORDER BY id ASC", (tid,))
            parts = [dict(r) for r in cur.fetchall()]
            if len(parts) < 2:
                raise QueueError("Mindestens 2 Turnier-Teilnehmer erforderlich.", 400)

            fmt = trn["format"]
            # Clear unstarted existing matches if regenerating
            cur.execute("DELETE FROM tournament_matches WHERE tournamentId = ?", (tid,))

            if fmt in ("TIME_ATTACK", "TEAM_CUP"):
                cur.execute(
                    "UPDATE tournaments SET status = 'QUALIFYING', startedAt = COALESCE(startedAt, ?), currentRound = 1 WHERE id = ?",
                    (time.time(), tid),
                )
                self.db._conn.commit()
                return self.getPublicTournamentState()

            if fmt == "KING_OF_THE_HILL":
                king = parts[0]
                cur.execute(
                    "UPDATE tournaments SET status = 'BRACKET', startedAt = ?, currentRound = 1, kingParticipantId = ? WHERE id = ?",
                    (time.time(), king["id"], tid),
                )
                for idx, challenger in enumerate(parts[1:], start=1):
                    cur.execute(
                        """
                        INSERT INTO tournament_matches (
                            tournamentId, roundIdx, matchOrder, roundLabel,
                            playerAId, playerBId, status, isGhostDuel, updatedAt
                        ) VALUES (?, 1, ?, ?, ?, ?, 'PENDING', 1, ?)
                        """,
                        (tid, idx, f"Thron-Duell #{idx}", king["id"], challenger["id"], time.time()),
                    )
                self.db._conn.commit()
                return self.getPublicTournamentState()

            if fmt == "ELIMINATOR":
                roundNum = max(1, int(trn["currentRound"] or 0) + 1)
                active = [p for p in parts if p["status"] != "ELIMINATED"]
                if len(active) <= 1:
                    if active:
                        cur.execute("UPDATE tournament_participants SET status = 'CHAMPION' WHERE id = ?", (active[0]["id"],))
                    cur.execute("UPDATE tournaments SET status = 'FINISHED', finishedAt = ? WHERE id = ?", (time.time(), tid))
                    self.db._conn.commit()
                    return self.getPublicTournamentState()
                cur.execute(
                    "UPDATE tournaments SET status = 'BRACKET', startedAt = COALESCE(startedAt, ?), currentRound = ? WHERE id = ?",
                    (time.time(), roundNum, tid),
                )
                for idx, p in enumerate(active, start=1):
                    cur.execute(
                        """
                        INSERT INTO tournament_matches (
                            tournamentId, roundIdx, matchOrder, roundLabel,
                            playerAId, playerBId, status, isGhostDuel, updatedAt
                        ) VALUES (?, ?, ?, ?, ?, NULL, 'PENDING', 0, ?)
                        """,
                        (tid, roundNum, idx, f"Eliminator Runde {roundNum}", p["id"], time.time()),
                    )
                self.db._conn.commit()
                return self.getPublicTournamentState()

            # QUALI_KO or DIRECT_KO
            sortedParts = list(parts)
            if fmt == "QUALI_KO":
                sortedParts.sort(key=lambda p: (p["qualiLapMs"] is None, p["qualiLapMs"] or 10**9, p["id"]))
            elif shuffleDirect:
                random.shuffle(sortedParts)

            for seedIdx, p in enumerate(sortedParts, start=1):
                cur.execute("UPDATE tournament_participants SET seedRank = ?, status = 'ACTIVE' WHERE id = ?", (seedIdx, p["id"]))

            targetSize = 2
            while targetSize < len(sortedParts) and targetSize < int(trn["bracketSize"]):
                targetSize *= 2
            capped = sortedParts[:targetSize]
            while len(capped) < targetSize:
                capped.append(None)  # Bye slot

            seedOrder = _seedBracketOrder(targetSize)
            paired = [capped[s - 1] for s in seedOrder]
            totalRounds = int(math.log2(targetSize))
            roundLabels = {1: "Finale", 2: "Halbfinale", 4: "Viertelfinale", 8: "Achtelfinale"}

            now = time.time()
            # Create Round 1 matches (with automatic BYE resolution) and empty placeholder slots for later rounds
            matchesInRound = targetSize // 2
            curRoundMatches: List[Dict[str, Any]] = []
            for rIdx in range(1, totalRounds + 1):
                lbl = roundLabels.get(matchesInRound, f"Runde {rIdx}")
                for mIdx in range(1, matchesInRound + 1):
                    pA = paired[(mIdx - 1) * 2] if rIdx == 1 else None
                    pB = paired[(mIdx - 1) * 2 + 1] if rIdx == 1 else None
                    winnerId = None
                    mStatus = "PENDING"
                    if rIdx == 1 and pA and pB is None:
                        winnerId = pA["id"]
                        mStatus = "BYE"
                    elif rIdx == 1 and pB and pA is None:
                        winnerId = pB["id"]
                        mStatus = "BYE"
                    cur.execute(
                        """
                        INSERT INTO tournament_matches (
                            tournamentId, roundIdx, matchOrder, roundLabel,
                            playerAId, playerBId, winnerId, status, isGhostDuel, updatedAt
                        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, 1, ?)
                        """,
                        (
                            tid,
                            rIdx,
                            mIdx,
                            lbl,
                            pA["id"] if pA else None,
                            pB["id"] if pB else None,
                            winnerId,
                            mStatus,
                            now,
                        ),
                    )
                    if rIdx == 1:
                        curRoundMatches.append({"matchOrder": mIdx, "winnerId": winnerId})
                matchesInRound //= 2

            # Propagate Round-1 Byes straight into Round 2 slots
            if totalRounds > 1:
                for rm in curRoundMatches:
                    if rm["winnerId"] is not None:
                        nextOrder = (rm["matchOrder"] + 1) // 2
                        colName = "playerAId" if (rm["matchOrder"] % 2 == 1) else "playerBId"
                        cur.execute(
                            f"UPDATE tournament_matches SET {colName} = ? WHERE tournamentId = ? AND roundIdx = 2 AND matchOrder = ?",
                            (rm["winnerId"], tid, nextOrder),
                        )

            cur.execute(
                "UPDATE tournaments SET status = 'BRACKET', startedAt = ?, currentRound = 1 WHERE id = ?",
                (now, tid),
            )
            self.db._conn.commit()
            return self.getPublicTournamentState()

    def startNextTournamentStep(self, tournamentId: Optional[int] = None) -> Dict[str, Any]:
        """DAU 1-click green CTA handler: activates the next Qualifying run or 1v1 Hot-Seat Ghost Duel slot."""
        with self.db._lock:
            trn = self._getActiveTournamentRow()
            if trn is None:
                raise QueueError("Kein Turnier vorhanden.", 404)
            tid = int(tournamentId or trn["id"])
            cur = self.db._conn.cursor()
            fmt = trn["format"]

            if trn["status"] == "REGISTRATION":
                if fmt in ("DIRECT_KO", "ELIMINATOR", "KING_OF_THE_HILL"):
                    self.generateBracketOrAdvance(tid)
                    trn = self._getActiveTournamentRow()
                else:
                    cur.execute("UPDATE tournaments SET status = 'QUALIFYING', startedAt = ? WHERE id = ?", (time.time(), tid))
                    self.db._conn.commit()
                    trn = self._getActiveTournamentRow()

            if trn["status"] == "QUALIFYING":
                cur.execute(
                    """
                    SELECT * FROM tournament_participants
                    WHERE tournamentId = ? AND qualiLapMs IS NULL AND status != 'ELIMINATED'
                    ORDER BY id ASC LIMIT 1
                    """,
                    (tid,),
                )
                row = cur.fetchone()
                if row is None:
                    if fmt == "QUALI_KO":
                        self.generateBracketOrAdvance(tid)
                        return self.startNextTournamentStep(tid)
                    self._finalizeNonBracketTournamentLocked(tid, fmt)
                    return {"action": "TOURNAMENT_FINISHED", "tournament": self.getPublicTournamentState()}

                pDict = dict(row)
                self._activeHeat = {
                    "type": "QUALI",
                    "tournamentId": tid,
                    "participant": pDict,
                    "lockedPreset": trn["lockedPreset"],
                    "lapsPerRun": int(trn["lapsPerRun"]),
                    "ghostTrace": None,
                }
                return {"action": "START_HEAT", "heat": self._activeHeat, "tournament": self.getPublicTournamentState()}

            # Bracket / Duel / Eliminator / King of the Hill
            cur.execute(
                """
                SELECT * FROM tournament_matches
                WHERE tournamentId = ? AND status IN ('PLAYER_A_ACTIVE', 'PLAYER_B_ACTIVE', 'PENDING')
                  AND playerAId IS NOT NULL
                ORDER BY roundIdx ASC, matchOrder ASC LIMIT 1
                """,
                (tid,),
            )
            mRow = cur.fetchone()
            if mRow is None:
                self._finalizeTournamentChampionLocked(tid)
                return {"action": "TOURNAMENT_FINISHED", "tournament": self.getPublicTournamentState()}

            match = dict(mRow)
            slot = "A" if match["playerALapMs"] is None else ("B" if match["playerBId"] is not None and match["playerBLapMs"] is None else None)
            if slot is None:
                self._resolveMatchWinnerLocked(tid, match)
                return self.startNextTournamentStep(tid)

            newStatus = "PLAYER_A_ACTIVE" if slot == "A" else "PLAYER_B_ACTIVE"
            cur.execute("UPDATE tournament_matches SET status = ?, updatedAt = ? WHERE id = ?", (newStatus, time.time(), match["id"]))
            self.db._conn.commit()

            targetPlayerId = match["playerAId"] if slot == "A" else match["playerBId"]
            cur.execute("SELECT * FROM tournament_participants WHERE id = ?", (targetPlayerId,))
            pDict = dict(cur.fetchone())

            ghostTrace = None
            if slot == "B" and match["playerAGhostJson"]:
                try:
                    rawTrace = json.loads(match["playerAGhostJson"])
                    if isinstance(rawTrace, dict) and rawTrace:
                        cur.execute("SELECT nickname FROM tournament_participants WHERE id = ?", (match["playerAId"],))
                        oppRow = cur.fetchone()
                        ghostTrace = {
                            "nickname": oppRow["nickname"] if oppRow else "Gegner A",
                            "lapTimeMs": int(match["playerALapMs"] or 0),
                            "trace": rawTrace,
                        }
                except Exception:
                    ghostTrace = None

            self._activeHeat = {
                "type": "MATCH",
                "tournamentId": tid,
                "matchId": match["id"],
                "roundLabel": match["roundLabel"],
                "activeSlot": slot,
                "participant": pDict,
                "lockedPreset": trn["lockedPreset"],
                "lapsPerRun": int(trn["lapsPerRun"]),
                "opponentGhost": ghostTrace,
            }
            return {"action": "START_HEAT", "heat": self._activeHeat, "tournament": self.getPublicTournamentState()}

    def submitActiveRunResult(
        self,
        lapTimeMs: Optional[int] = None,
        lapTimeStr: Optional[str] = None,
        isValid: bool = True,
        participantId: Optional[int] = None,
        matchId: Optional[int] = None,
        ghostTrace: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        """Stores qualifying/match heat time, applies track-limit penalties, advances winners, and freezes Ghost A."""
        resolvedMs = int(lapTimeMs) if (lapTimeMs and int(lapTimeMs) > 0) else parseLapTimeToMs(lapTimeStr)
        with self.db._lock:
            trn = self._getActiveTournamentRow()
            if trn is None:
                raise QueueError("Kein aktives Turnier.", 404)
            tid = int(trn["id"])
            cur = self.db._conn.cursor()

            effectiveMs = resolvedMs
            if not isValid:
                if trn["trackLimitRule"] == "DISQUALIFY":
                    effectiveMs = 9999999  # Disqualified slow sentinel
                elif resolvedMs and resolvedMs > 0:
                    effectiveMs = int(resolvedMs) + 2000  # +2.0s track-limit penalty

            if ghostTrace is None and self.trackMapBuilder is not None:
                ghostTrace = self.trackMapBuilder.exportActiveLapTrace()

            # Check active match or explicit matchId first
            targetMatchId = matchId or (self._activeHeat.get("matchId") if self._activeHeat else None)
            if trn["status"] == "BRACKET" or targetMatchId:
                if targetMatchId is not None:
                    cur.execute("SELECT * FROM tournament_matches WHERE id = ?", (int(targetMatchId),))
                else:
                    cur.execute(
                        """
                        SELECT * FROM tournament_matches
                        WHERE tournamentId = ? AND status IN ('PLAYER_A_ACTIVE', 'PLAYER_B_ACTIVE')
                        ORDER BY roundIdx ASC, matchOrder ASC LIMIT 1
                        """,
                        (tid,),
                    )
                mRow = cur.fetchone()
                if mRow is None:
                    raise QueueError("Kein laufendes Match gefunden.", 404)
                match = dict(mRow)
                finalMs = int(effectiveMs) if (effectiveMs and effectiveMs > 0) else 120000
                traceStr = json.dumps(ghostTrace or {})

                if match["status"] == "PLAYER_A_ACTIVE" or match["playerALapMs"] is None:
                    cur.execute(
                        "UPDATE tournament_matches SET playerALapMs = ?, playerAGhostJson = ?, updatedAt = ? WHERE id = ?",
                        (finalMs, traceStr, time.time(), match["id"]),
                    )
                    self._updateParticipantBestLocked(match["playerAId"], finalMs)
                    if match["playerBId"] is None:
                        match["playerALapMs"] = finalMs
                        self._resolveMatchWinnerLocked(tid, match)
                    else:
                        cur.execute("UPDATE tournament_matches SET status = 'PENDING' WHERE id = ?", (match["id"],))
                else:
                    cur.execute(
                        "UPDATE tournament_matches SET playerBLapMs = ?, updatedAt = ? WHERE id = ?",
                        (finalMs, time.time(), match["id"]),
                    )
                    self._updateParticipantBestLocked(match["playerBId"], finalMs)
                    match["playerBLapMs"] = finalMs
                    self._resolveMatchWinnerLocked(tid, match)

                self._activeHeat = None
                self.db._conn.commit()
                return self.getPublicTournamentState()

            # Qualifying / Shootout / Team Cup result
            targetPId = participantId or (self._activeHeat["participant"]["id"] if self._activeHeat else None)
            if targetPId is None:
                cur.execute(
                    "SELECT id FROM tournament_participants WHERE tournamentId = ? AND qualiLapMs IS NULL ORDER BY id ASC LIMIT 1",
                    (tid,),
                )
                firstRow = cur.fetchone()
                if firstRow is None:
                    raise QueueError("Kein offener Qualifying-Lauf gefunden.", 404)
                targetPId = int(firstRow["id"])

            finalMs = int(effectiveMs) if (effectiveMs and effectiveMs > 0) else 120000
            cur.execute(
                """
                UPDATE tournament_participants
                SET qualiLapMs = ?,
                    bestTournamentLapMs = CASE
                        WHEN bestTournamentLapMs IS NULL OR ? < bestTournamentLapMs THEN ?
                        ELSE bestTournamentLapMs
                    END,
                    status = 'ACTIVE'
                WHERE id = ?
                """,
                (finalMs, finalMs, finalMs, int(targetPId)),
            )
            self._activeHeat = None
            self.db._conn.commit()
            return self.getPublicTournamentState()

    def _updateParticipantBestLocked(self, participantId: Optional[int], lapMs: int) -> None:
        if not participantId or lapMs <= 0:
            return
        cur = self.db._conn.cursor()
        cur.execute(
            """
            UPDATE tournament_participants
            SET bestTournamentLapMs = CASE
                WHEN bestTournamentLapMs IS NULL OR ? < bestTournamentLapMs THEN ?
                ELSE bestTournamentLapMs
            END
            WHERE id = ?
            """,
            (int(lapMs), int(lapMs), int(participantId)),
        )

    def _resolveMatchWinnerLocked(self, tid: int, match: Dict[str, Any]) -> None:
        """Determines match winner, updates KING_OF_THE_HILL streaks, advances next round, or crowns Champion."""
        cur = self.db._conn.cursor()
        cur.execute("SELECT * FROM tournaments WHERE id = ?", (tid,))
        trn = dict(cur.fetchone())

        pAId = match["playerAId"]
        pBId = match["playerBId"]
        tA = int(match["playerALapMs"] or 10**9)
        tB = int(match["playerBLapMs"] or 10**9)

        winnerId = pAId if (pBId is None or tA <= tB) else pBId
        loserId = pBId if winnerId == pAId else pAId

        cur.execute(
            "UPDATE tournament_matches SET winnerId = ?, status = 'COMPLETED', updatedAt = ? WHERE id = ?",
            (winnerId, time.time(), match["id"]),
        )

        if trn["format"] == "KING_OF_THE_HILL":
            if winnerId == pAId:
                cur.execute("UPDATE tournament_participants SET streakWins = streakWins + 1 WHERE id = ?", (winnerId,))
                if loserId:
                    cur.execute("UPDATE tournament_participants SET status = 'ELIMINATED', eliminatedRound = ? WHERE id = ?", (match["roundIdx"], loserId))
            else:
                # Challenger dethroned the King -> becomes new King for remaining pending challenges
                cur.execute("UPDATE tournament_participants SET streakWins = 1 WHERE id = ?", (winnerId,))
                cur.execute("UPDATE tournament_participants SET status = 'ELIMINATED' WHERE id = ?", (pAId,))
                cur.execute("UPDATE tournaments SET kingParticipantId = ? WHERE id = ?", (winnerId, tid))
                cur.execute(
                    "UPDATE tournament_matches SET playerAId = ? WHERE tournamentId = ? AND status = 'PENDING' AND matchOrder > ?",
                    (winnerId, tid, match["matchOrder"]),
                )
        elif trn["format"] == "ELIMINATOR":
            cur.execute("UPDATE tournament_participants SET qualiLapMs = ? WHERE id = ?", (tA, pAId))
            cur.execute(
                "SELECT COUNT(*) AS rem FROM tournament_matches WHERE tournamentId = ? AND roundIdx = ? AND status != 'COMPLETED'",
                (tid, match["roundIdx"]),
            )
            if int(cur.fetchone()["rem"]) == 0:
                cur.execute(
                    "SELECT * FROM tournament_participants WHERE tournamentId = ? AND status != 'ELIMINATED' ORDER BY qualiLapMs ASC",
                    (tid,),
                )
                survivors = [dict(r) for r in cur.fetchall()]
                if len(survivors) <= 1:
                    if survivors:
                        cur.execute("UPDATE tournament_participants SET status = 'CHAMPION' WHERE id = ?", (survivors[0]["id"],))
                    cur.execute("UPDATE tournaments SET status = 'FINISHED', finishedAt = ? WHERE id = ?", (time.time(), tid))
                else:
                    cutCount = max(1, len(survivors) // 2) if len(survivors) > 2 else 1
                    for doomed in survivors[-cutCount:]:
                        cur.execute(
                            "UPDATE tournament_participants SET status = 'ELIMINATED', eliminatedRound = ? WHERE id = ?",
                            (match["roundIdx"], doomed["id"]),
                        )
                    if len(survivors) - cutCount == 1:
                        cur.execute("UPDATE tournament_participants SET status = 'CHAMPION' WHERE id = ?", (survivors[0]["id"],))
                        cur.execute("UPDATE tournaments SET status = 'FINISHED', finishedAt = ? WHERE id = ?", (time.time(), tid))
        else:
            if loserId:
                cur.execute(
                    "UPDATE tournament_participants SET status = 'ELIMINATED', eliminatedRound = ? WHERE id = ?",
                    (match["roundIdx"], loserId),
                )
            nextRound = int(match["roundIdx"]) + 1
            nextOrder = (int(match["matchOrder"]) + 1) // 2
            col = "playerAId" if (int(match["matchOrder"]) % 2 == 1) else "playerBId"
            cur.execute(
                f"UPDATE tournament_matches SET {col} = ? WHERE tournamentId = ? AND roundIdx = ? AND matchOrder = ?",
                (winnerId, tid, nextRound, nextOrder),
            )
            if cur.rowcount == 0:
                cur.execute("UPDATE tournament_participants SET status = 'CHAMPION' WHERE id = ?", (winnerId,))
                cur.execute("UPDATE tournaments SET status = 'FINISHED', finishedAt = ? WHERE id = ?", (time.time(), tid))

        cur.execute(
            "SELECT COUNT(*) AS openCnt FROM tournament_matches WHERE tournamentId = ? AND status != 'COMPLETED' AND status != 'BYE'",
            (tid,),
        )
        if int(cur.fetchone()["openCnt"]) == 0 and trn["format"] in ("KING_OF_THE_HILL", "QUALI_KO", "DIRECT_KO"):
            cur.execute("UPDATE tournament_participants SET status = 'CHAMPION' WHERE id = ?", (winnerId,))
            cur.execute("UPDATE tournaments SET status = 'FINISHED', finishedAt = ? WHERE id = ?", (time.time(), tid))

    def _finalizeNonBracketTournamentLocked(self, tid: int, fmt: str) -> None:
        cur = self.db._conn.cursor()
        cur.execute(
            "SELECT * FROM tournament_participants WHERE tournamentId = ? ORDER BY COALESCE(bestTournamentLapMs, 9999999) ASC LIMIT 1",
            (tid,),
        )
        top = cur.fetchone()
        if top:
            cur.execute("UPDATE tournament_participants SET status = 'CHAMPION' WHERE id = ?", (top["id"],))
        cur.execute("UPDATE tournaments SET status = 'FINISHED', finishedAt = ? WHERE id = ?", (time.time(), tid))
        self.db._conn.commit()

    def _finalizeTournamentChampionLocked(self, tid: int) -> None:
        cur = self.db._conn.cursor()
        cur.execute(
            "SELECT * FROM tournament_participants WHERE tournamentId = ? ORDER BY COALESCE(bestTournamentLapMs, 9999999) ASC LIMIT 1",
            (tid,),
        )
        top = cur.fetchone()
        if top:
            cur.execute("UPDATE tournament_participants SET status = 'CHAMPION' WHERE id = ?", (top["id"],))
        cur.execute("UPDATE tournaments SET status = 'FINISHED', finishedAt = ? WHERE id = ?", (time.time(), tid))
        self.db._conn.commit()

    def rerunMatch(self, matchId: int) -> Dict[str, Any]:
        """Resets one match to PENDING so players get a clean rematch on crash or hardware glitch."""
        with self.db._lock:
            cur = self.db._conn.cursor()
            cur.execute(
                """
                UPDATE tournament_matches
                SET playerALapMs = NULL, playerBLapMs = NULL, playerAGhostJson = '{}', winnerId = NULL, status = 'PENDING', updatedAt = ?
                WHERE id = ?
                """,
                (time.time(), int(matchId)),
            )
            if cur.rowcount == 0:
                raise QueueError("Match zum Wiederholen nicht gefunden.", 404)
            self._activeHeat = None
            self.db._conn.commit()
            return self.getPublicTournamentState()

    def getActiveOpponentGhost(self) -> Optional[Dict[str, Any]]:
        """Returns Player A's recorded ghost trace when Player B is actively driving a 1v1 Hot-Seat duel."""
        if self._activeHeat and self._activeHeat.get("opponentGhost"):
            return self._activeHeat["opponentGhost"]
        return None

    def getParticipantTicketPayload(self, token: str) -> Optional[Dict[str, Any]]:
        """Returns mobile live-ticket payload if token belongs to a tournament registration."""
        with self.db._lock:
            cur = self.db._conn.cursor()
            cur.execute("SELECT * FROM tournament_participants WHERE token = ?", (token,))
            row = cur.fetchone()
            if row is None:
                return None
            p = dict(row)
            cur.execute("SELECT * FROM tournaments WHERE id = ?", (p["tournamentId"],))
            trn = dict(cur.fetchone())

            # Find next upcoming match or active opponent
            cur.execute(
                """
                SELECT * FROM tournament_matches
                WHERE tournamentId = ? AND (playerAId = ? OR playerBId = ?) AND status != 'COMPLETED' AND status != 'BYE'
                ORDER BY roundIdx ASC LIMIT 1
                """,
                (p["tournamentId"], p["id"], p["id"]),
            )
            nextM = cur.fetchone()
            opponentNick = None
            nextRoundLabel = None
            if nextM is not None:
                nextRoundLabel = nextM["roundLabel"]
                oppId = nextM["playerBId"] if nextM["playerAId"] == p["id"] else nextM["playerAId"]
                if oppId:
                    cur.execute("SELECT nickname FROM tournament_participants WHERE id = ?", (oppId,))
                    oppRow = cur.fetchone()
                    if oppRow:
                        opponentNick = oppRow["nickname"]

            placement = self._computePlacementLocked(p["tournamentId"], p["id"])
            bestMs = p["bestTournamentLapMs"] or p["qualiLapMs"]
            return {
                "isTournament": True,
                "tournamentName": trn["name"],
                "tournamentFormat": TOURNAMENT_FORMATS.get(trn["format"], trn["format"]),
                "tournamentStatus": trn["status"],
                "tournamentPlacement": placement,
                "stageLabel": nextRoundLabel or p["status"],
                "opponentNickname": opponentNick,
                "token": p["token"],
                "ticketNumber": p["ticketNumber"],
                "nickname": p["nickname"],
                "teamName": p["teamName"],
                "schoolClass": p["schoolClass"],
                "status": "COMPLETED" if trn["status"] == "FINISHED" else ("ACTIVE" if (self._activeHeat and self._activeHeat["participant"]["id"] == p["id"]) else "WAITING"),
                "participantStatus": p["status"],
                "seedRank": p["seedRank"],
                "experiencePreset": trn["lockedPreset"],
                "trackName": trn["trackName"],
                "bestLapMs": bestMs,
                "bestLapFormatted": formatMsToLapTime(bestMs),
                "dailyRank": placement,
                "operatingMode": OperatingMode.TURNIER.value,
                "webTheme": self.db.getAllSettings().get("webTheme", ""),
                "createdAt": p["createdAt"],
                "completedAt": trn["finishedAt"],
            }

    def _computePlacementLocked(self, tid: int, participantId: int) -> Optional[int]:
        cur = self.db._conn.cursor()
        cur.execute(
            """
            SELECT id FROM tournament_participants
            WHERE tournamentId = ?
            ORDER BY
                (status = 'CHAMPION') DESC,
                (status != 'ELIMINATED') DESC,
                COALESCE(eliminatedRound, 99) DESC,
                COALESCE(bestTournamentLapMs, 9999999) ASC
            """,
            (tid,),
        )
        rows = cur.fetchall()
        for idx, r in enumerate(rows, start=1):
            if r["id"] == participantId:
                return idx
        return None

    def getPublicTournamentState(self) -> Dict[str, Any]:
        """Builds full tournament bracket tree, team cup standings, active 1v1 duel & CTA hint."""
        with self.db._lock:
            trn = self._getActiveTournamentRow()
            if trn is None:
                return {
                    "active": False,
                    "formats": TOURNAMENT_FORMATS,
                    "participants": [],
                    "rounds": [],
                    "teamStandings": [],
                    "podium": [],
                    "activeMatch": None,
                    "ctaLabel": "Turnier anlegen & starten",
                }

            tid = int(trn["id"])
            cur = self.db._conn.cursor()
            cur.execute(
                """
                SELECT * FROM tournament_participants
                WHERE tournamentId = ?
                ORDER BY
                    (status = 'CHAMPION') DESC,
                    COALESCE(seedRank, 999) ASC,
                    COALESCE(bestTournamentLapMs, 9999999) ASC,
                    id ASC
                """,
                (tid,),
            )
            parts = [dict(r) for r in cur.fetchall()]
            partById = {p["id"]: p for p in parts}
            for p in parts:
                p["qualiFormatted"] = formatMsToLapTime(p["qualiLapMs"])
                p["bestFormatted"] = formatMsToLapTime(p["bestTournamentLapMs"])

            cur.execute("SELECT * FROM tournament_matches WHERE tournamentId = ? ORDER BY roundIdx ASC, matchOrder ASC", (tid,))
            matches = [dict(r) for r in cur.fetchall()]

            roundsMap: Dict[int, Dict[str, Any]] = {}
            activeMatchView = None
            nextPendingLabel = None

            for m in matches:
                pA = partById.get(m["playerAId"])
                pB = partById.get(m["playerBId"])
                mView = {
                    "id": m["id"],
                    "roundIdx": m["roundIdx"],
                    "matchOrder": m["matchOrder"],
                    "roundLabel": m["roundLabel"],
                    "status": m["status"],
                    "playerA": {"id": pA["id"], "nickname": pA["nickname"], "seed": pA["seedRank"], "lapFormatted": formatMsToLapTime(m["playerALapMs"])} if pA else None,
                    "playerB": {"id": pB["id"], "nickname": pB["nickname"], "seed": pB["seedRank"], "lapFormatted": formatMsToLapTime(m["playerBLapMs"])} if pB else None,
                    "winnerId": m["winnerId"],
                    "isGhostDuel": bool(m["isGhostDuel"]),
                }
                if m["playerBId"] is None and m["status"] == "BYE":
                    mView["playerB"] = {"id": None, "nickname": "Freilos (BYE)", "seed": None, "lapFormatted": "--"}
                roundsMap.setdefault(int(m["roundIdx"]), {"roundIdx": int(m["roundIdx"]), "label": m["roundLabel"], "matches": []})["matches"].append(mView)

                if m["status"] in ("PLAYER_A_ACTIVE", "PLAYER_B_ACTIVE"):
                    activeMatchView = mView
                elif nextPendingLabel is None and m["status"] == "PENDING" and pA is not None:
                    slotWho = pA["nickname"] if m["playerALapMs"] is None else (pB["nickname"] if pB else pA["nickname"])
                    nextPendingLabel = f"Nächsten Lauf starten: {slotWho} ({m['roundLabel']})"

            # Team / Schulklassen Standings
            teamBuckets: Dict[str, List[int]] = {}
            for p in parts:
                label = p["schoolClass"] or p["teamName"]
                if label and p["bestTournamentLapMs"]:
                    teamBuckets.setdefault(label, []).append(int(p["bestTournamentLapMs"]))
            teamStandings = sorted(
                [
                    {
                        "teamName": k,
                        "driverCount": len(v),
                        "avgLapMs": int(sum(v) / len(v)),
                        "avgLapFormatted": formatMsToLapTime(int(sum(v) / len(v))),
                        "bestLapFormatted": formatMsToLapTime(min(v)),
                    }
                    for k, v in teamBuckets.items()
                ],
                key=lambda x: x["avgLapMs"],
            )

            # Podium Top-3
            podiumSorted = sorted(
                parts,
                key=lambda p: (
                    0 if p["status"] == "CHAMPION" else (1 if p["status"] != "ELIMINATED" else 2),
                    -(int(p["eliminatedRound"] or 0)),
                    int(p["bestTournamentLapMs"] or 9999999),
                ),
            )
            podium = [
                {
                    "place": idx,
                    "nickname": p["nickname"],
                    "team": p["schoolClass"] or p["teamName"],
                    "bestLapFormatted": p["bestFormatted"],
                }
                for idx, p in enumerate(podiumSorted[:3], start=1)
            ]

            ctaLabel = nextPendingLabel or (
                "Turnier abgeschlossen — Podium feiern!" if trn["status"] == "FINISHED"
                else ("Qualifying / Nächsten Lauf starten" if parts else "Warte auf Teilnehmer...")
            )

            return {
                "active": True,
                "id": tid,
                "name": trn["name"],
                "format": trn["format"],
                "formatLabel": TOURNAMENT_FORMATS.get(trn["format"], trn["format"]),
                "status": trn["status"],
                "trackName": trn["trackName"],
                "lockedPreset": trn["lockedPreset"],
                "lapsPerRun": int(trn["lapsPerRun"]),
                "bracketSize": int(trn["bracketSize"]),
                "trackLimitRule": trn["trackLimitRule"],
                "requireTeam": bool(trn["requireTeam"]),
                "requireClass": bool(trn["requireClass"]),
                "formats": TOURNAMENT_FORMATS,
                "participants": parts,
                "rounds": [roundsMap[k] for k in sorted(roundsMap.keys())],
                "teamStandings": teamStandings,
                "podium": podium,
                "activeMatch": activeMatchView,
                "activeHeat": self._activeHeat,
                "ctaLabel": ctaLabel,
            }
