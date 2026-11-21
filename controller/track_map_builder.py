"""Multi-ride 2D track-map builder, outlier filter, and live ghost-comparison engine."""

import json
import math
import time
from typing import Any, Dict, List, Optional, Tuple

from controller.web.models import formatMsToLapTime

BUCKET_METERS = 10.0
OUTLIER_DIST_M = 25.0


def _generateLoopSeed(trackName: str) -> Tuple[float, bool, List[Tuple[float, float]]]:
    """Generates clean procedural 2D coordinates for default circuits & rally stages before first ride."""
    lower = (trackName or "").lower()
    isP2P = any(tok in lower for tok in ("rally", "etappe", "wrc", "stage", "monte carlo"))

    if isP2P:
        # Point-to-point serpentine rally stage
        pts: List[Tuple[float, float]] = []
        for idx in range(90):
            u = idx / 89.0
            x = -380.0 + u * 760.0 + 42.0 * math.sin(u * 5.0 * math.pi)
            z = 190.0 * math.sin(u * 3.2 * math.pi) + 55.0 * math.cos(u * 7.5 * math.pi)
            pts.append((x, z))
        return 6500.0, True, pts

    # Circuit-specific realistic silhouette Fourier profiles (meters)
    if "monza" in lower:
        lengthM = 5793.0
        shape = lambda t: (
            480.0 * math.cos(t) + 95.0 * math.cos(2 * t) - 45.0 * math.sin(3 * t),
            195.0 * math.sin(t) - 65.0 * math.sin(2 * t) + 28.0 * math.cos(4 * t),
        )
    elif "spa" in lower:
        lengthM = 7004.0
        shape = lambda t: (
            520.0 * math.cos(t) - 110.0 * math.sin(2 * t) + 65.0 * math.cos(3 * t),
            290.0 * math.sin(t) + 90.0 * math.cos(2 * t) - 40.0 * math.sin(4 * t),
        )
    elif "monaco" in lower:
        lengthM = 3337.0
        shape = lambda t: (
            310.0 * math.cos(t) + 75.0 * math.cos(3 * t) + 30.0 * math.sin(4 * t),
            190.0 * math.sin(t) - 70.0 * math.sin(2 * t) + 35.0 * math.cos(5 * t),
        )
    elif "silverstone" in lower:
        lengthM = 5891.0
        shape = lambda t: (
            420.0 * math.cos(t) + 85.0 * math.sin(2 * t) - 50.0 * math.cos(3 * t),
            280.0 * math.sin(t) - 75.0 * math.cos(2 * t) + 45.0 * math.sin(5 * t),
        )
    elif "rbr" in lower or "red bull" in lower or "spielberg" in lower:
        lengthM = 4318.0
        shape = lambda t: (
            390.0 * math.cos(t) + 115.0 * math.cos(2 * t) - 38.0 * math.sin(3 * t),
            230.0 * math.sin(t) + 60.0 * math.sin(2 * t) + 22.0 * math.cos(4 * t),
        )
    else:
        lengthM = 4650.0
        shape = lambda t: (
            380.0 * math.cos(t) + 70.0 * math.cos(2 * t),
            240.0 * math.sin(t) + 55.0 * math.sin(3 * t),
        )

    pts = [shape((idx / 120.0) * 2.0 * math.pi) for idx in range(120)]
    return lengthM, False, pts


def _normalizePoints(rawPts: List[Tuple[float, float]]) -> Tuple[List[List[float]], float, float, float, float, float]:
    """Normalizes 2D world coordinates into [0.08..0.92] canvas box preserving aspect ratio."""
    if not rawPts:
        return [], 0.0, 1.0, 0.0, 1.0, 1.0

    xs = [p[0] for p in rawPts]
    zs = [p[1] for p in rawPts]
    minX, maxX = min(xs), max(xs)
    minZ, maxZ = min(zs), max(zs)
    spanX = max(10.0, maxX - minX)
    spanZ = max(10.0, maxZ - minZ)
    maxSpan = max(spanX, spanZ)

    padX = (maxSpan - spanX) * 0.5
    padZ = (maxSpan - spanZ) * 0.5
    usable = 0.84
    margin = 0.08

    normPts: List[List[float]] = []
    for x, z in rawPts:
        nx = margin + ((x - minX + padX) / maxSpan) * usable
        nz = margin + ((z - minZ + padZ) / maxSpan) * usable
        normPts.append([round(nx, 4), round(nz, 4)])

    return normPts, minX, maxX, minZ, maxZ, maxSpan


class TrackMapBuilder:
    """
    Aggregates real worldX/worldZ telemetry across multiple drivers into a clean
    2D circuit/stage polyline and computes live 2-dot comparisons (Driver vs #1 Ghost).
    """

    def __init__(self, dbManager=None):
        self._db = dbManager
        self._activeTrack: str = "Red Bull Ring (Spielberg)"
        self._bucketsByTrack: Dict[str, Dict[int, List[float]]] = {}
        self._metaByTrack: Dict[str, Dict[str, Any]] = {}
        self._ghostByTrack: Dict[str, Dict[str, Any]] = {}
        self._activeLapTrace: Dict[int, Dict[str, float]] = {}
        self._lastNormPtsCache: Dict[str, Tuple[List[List[float]], Dict[str, float]]] = {}
        self._lastSnapshot: Optional[Dict[str, Any]] = None
        self._overallBestSectors: Dict[str, List[int]] = {}
        self._prevLapNum: int = 0
        self._prevLapDist: float = 0.0
        self._activeLapInvalid: bool = False
        self._activeLapMaxTimeMs: int = 0
        self._activeLapTrack: str = ""
        self._activeLapDriver: str = "Fahrer"
        self._activeLapCommitted: bool = False
        self._lastCompletedLapTrace: Dict[int, Dict[str, float]] = {}
        self._unsavedBucketUpdates: int = 0
        self._lastAutoCommitTs: float = 0.0

    def _saveBucketsToDb(self, trackName: str) -> None:
        """Persists current consensus track buckets and metadata to SQLite."""
        key = (trackName or self._activeTrack).strip()
        if key not in self._metaByTrack or key not in self._bucketsByTrack:
            return
        meta = self._metaByTrack[key]
        buckets = self._bucketsByTrack[key]
        if self._db is not None and hasattr(self._db, "saveTrackLayout") and buckets:
            self._db.saveTrackLayout(
                trackName=key,
                trackLengthM=meta["trackLengthM"],
                isPointToPoint=bool(meta["isPointToPoint"]),
                rideCount=int(meta["rideCount"]),
                buckets={str(k): v for k, v in buckets.items()},
            )
        self._unsavedBucketUpdates = 0

    def _handleLapLifecycle(
        self,
        trackName: str,
        snap: Any,
        isConn: bool,
        curLapNum: int,
        lapDist: float,
        curLapMs: int,
        lapInvalid: bool,
        driverNickname: str,
    ) -> None:
        """Handles track switches and automatic lap completion commits (e.g. in Free-Play)."""
        if self._activeLapTrack and trackName != self._activeLapTrack:
            if self._unsavedBucketUpdates > 0:
                self._saveBucketsToDb(self._activeLapTrack)
            self._activeLapTrace.clear()
            self._prevLapNum = curLapNum
            self._prevLapDist = lapDist
            self._activeLapInvalid = False
            self._activeLapMaxTimeMs = 0
            self._activeLapCommitted = False

        self._activeLapTrack = trackName

        lapChanged = curLapNum != self._prevLapNum and curLapNum > 0 and self._prevLapNum > 0
        distWrapped = (
            isConn
            and self._prevLapDist > 1000.0
            and lapDist < 300.0
            and (self._prevLapDist - lapDist) > 800.0
            and curLapNum == self._prevLapNum
        )

        if lapChanged or distWrapped:
            if not self._activeLapCommitted and len(self._activeLapTrace) >= 5:
                doneLapMs = (
                    int(getattr(snap, "lastLapTimeMs", 0) or 0)
                    or int(getattr(snap, "bestSessionLapMs", 0) or 0)
                    or int(self._activeLapMaxTimeMs)
                )
                wasValid = not self._activeLapInvalid
                self.commitCompletedLap(
                    trackName=trackName,
                    nickname=driverNickname or self._activeLapDriver or "Free-Play",
                    lapTimeMs=doneLapMs if doneLapMs > 0 else None,
                    isValid=wasValid,
                )
                self._lastAutoCommitTs = time.time()

            self._lastCompletedLapTrace = dict(self._activeLapTrace)
            self._activeLapTrace.clear()
            self._activeLapCommitted = False
            self._activeLapInvalid = lapInvalid
            self._activeLapMaxTimeMs = curLapMs
            self._prevLapNum = curLapNum
            self._prevLapDist = lapDist
        elif curLapNum != self._prevLapNum and curLapNum > 0:
            self._prevLapNum = curLapNum

        if isConn:
            if lapInvalid:
                self._activeLapInvalid = True
            if curLapMs > self._activeLapMaxTimeMs:
                self._activeLapMaxTimeMs = curLapMs
            self._prevLapDist = lapDist
            self._activeLapDriver = driverNickname or "Fahrer"

    def _ensureTrackLoaded(self, trackName: str) -> None:
        """Loads persisted layout & record ghost or seeds deterministic fallback curve."""
        key = (trackName or "Red Bull Ring (Spielberg)").strip()
        if key in self._metaByTrack:
            return

        lengthM, isP2P, seedPts = _generateLoopSeed(key)
        buckets: Dict[int, List[float]] = {}
        rideCount = 0

        if self._db is not None and hasattr(self._db, "loadTrackLayout"):
            saved = self._db.loadTrackLayout(key)
            if saved:
                lengthM = float(saved.get("trackLengthM", lengthM) or lengthM)
                isP2P = bool(saved.get("isPointToPoint", isP2P))
                rideCount = int(saved.get("rideCount", 0))
                rawBuckets = saved.get("buckets", {})
                for bKey, vals in rawBuckets.items():
                    if isinstance(vals, list) and len(vals) >= 3:
                        buckets[int(bKey)] = [float(vals[0]), float(vals[1]), float(vals[2])]

        self._bucketsByTrack[key] = buckets
        self._metaByTrack[key] = {
            "trackLengthM": lengthM,
            "isPointToPoint": isP2P,
            "rideCount": rideCount,
            "seedPts": seedPts,
        }

        if self._db is not None and hasattr(self._db, "loadTrackGhost"):
            savedGhost = self._db.loadTrackGhost(key)
            if savedGhost:
                self._ghostByTrack[key] = savedGhost

        self._rebuildPolylineCache(key)

    def _rebuildPolylineCache(self, trackName: str) -> None:
        """Recomputes smoothed normalized polyline points from learned buckets or seed."""
        meta = self._metaByTrack[trackName]
        buckets = self._bucketsByTrack[trackName]
        lengthM = max(300.0, float(meta["trackLengthM"]))

        if len(buckets) >= 20:
            ordered = [buckets[idx] for idx in sorted(buckets.keys())]
            smoothed: List[Tuple[float, float]] = []
            n = len(ordered)
            isP2P = bool(meta["isPointToPoint"])
            for i in range(n):
                if isP2P and (i == 0 or i == n - 1):
                    smoothed.append((ordered[i][0], ordered[i][1]))
                else:
                    p0 = ordered[(i - 1) % n]
                    p1 = ordered[i]
                    p2 = ordered[(i + 1) % n]
                    smoothed.append((0.25 * p0[0] + 0.5 * p1[0] + 0.25 * p2[0], 0.25 * p0[1] + 0.5 * p1[1] + 0.25 * p2[1]))
            rawPts = smoothed
        else:
            rawPts = meta["seedPts"]

        normPts, minX, maxX, minZ, maxZ, maxSpan = _normalizePoints(rawPts)
        self._lastNormPtsCache[trackName] = (
            normPts,
            {
                "minX": minX,
                "maxX": maxX,
                "minZ": minZ,
                "maxZ": maxZ,
                "maxSpan": maxSpan,
                "padX": (maxSpan - max(10.0, maxX - minX)) * 0.5,
                "padZ": (maxSpan - max(10.0, maxZ - minZ)) * 0.5,
                "lengthM": lengthM,
            },
        )

    def _projectWorldToNorm(self, trackName: str, worldX: float, worldZ: float, progressRatio: float) -> Tuple[float, float]:
        """Projects world coordinates into track polyline norm space, falling back to progress interpolation."""
        normPts, bounds = self._lastNormPtsCache[trackName]
        buckets = self._bucketsByTrack[trackName]
        if len(buckets) >= 20 and (abs(worldX) > 0.1 or abs(worldZ) > 0.1):
            nx = 0.08 + ((worldX - bounds["minX"] + bounds["padX"]) / bounds["maxSpan"]) * 0.84
            nz = 0.08 + ((worldZ - bounds["minZ"] + bounds["padZ"]) / bounds["maxSpan"]) * 0.84
            return max(0.02, min(0.98, round(nx, 4))), max(0.02, min(0.98, round(nz, 4)))

        return self._interpolateOnPolyline(normPts, progressRatio, bool(self._metaByTrack[trackName]["isPointToPoint"]))

    @staticmethod
    def _interpolateOnPolyline(normPts: List[List[float]], progressRatio: float, isPointToPoint: bool) -> Tuple[float, float]:
        """Interpolates normalized (x, z) along the normalized track outline at progressRatio [0..1]."""
        if not normPts:
            return 0.5, 0.5
        clamped = max(0.0, min(0.9999, float(progressRatio)))
        n = len(normPts)
        fIdx = clamped * (n - 1 if isPointToPoint else n)
        idx0 = int(fIdx) % n
        idx1 = min(n - 1, idx0 + 1) if isPointToPoint else (idx0 + 1) % n
        frac = fIdx - math.floor(fIdx)
        x = normPts[idx0][0] + frac * (normPts[idx1][0] - normPts[idx0][0])
        z = normPts[idx0][1] + frac * (normPts[idx1][1] - normPts[idx0][1])
        return round(x, 4), round(z, 4)

    def ingestTelemetry(
        self,
        snap: Any,
        activeTrack: str,
        driverNickname: str = "Fahrer",
        deltaMs: int = 0,
        externalGhost: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        """Updates multi-ride track buckets & returns 2-dot comparison + Dynamic Battle-Zoom state."""
        trackName = (getattr(snap, "trackName", "") or activeTrack or self._activeTrack).strip()
        self._activeTrack = trackName
        self._ensureTrackLoaded(trackName)

        meta = self._metaByTrack[trackName]
        buckets = self._bucketsByTrack[trackName]

        isConn = bool(getattr(snap, "isConnected", False) if snap is not None else False)
        lapDist = max(0.0, float(getattr(snap, "lapDistance", 0.0) if snap is not None else 0.0))
        trackLen = max(300.0, float(getattr(snap, "trackLengthMeters", 0.0) or meta["trackLengthM"]))
        if snap is not None and getattr(snap, "isPointToPointStage", False):
            meta["isPointToPoint"] = True
        if trackLen > 400.0 and abs(trackLen - meta["trackLengthM"]) > 5.0:
            meta["trackLengthM"] = trackLen

        curLapNum = int(getattr(snap, "currentLapNum", 0) if snap is not None else 0)
        curLapMs = int(getattr(snap, "currentLapTimeMs", 0) if snap is not None else 0)
        wx = float(getattr(snap, "worldX", 0.0) if snap is not None else 0.0)
        wz = float(getattr(snap, "worldZ", 0.0) if snap is not None else 0.0)
        lapInvalid = bool(getattr(snap, "currentLapInvalid", False) if snap is not None else False)

        self._handleLapLifecycle(
            trackName=trackName,
            snap=snap,
            isConn=isConn,
            curLapNum=curLapNum,
            lapDist=lapDist,
            curLapMs=curLapMs,
            lapInvalid=lapInvalid,
            driverNickname=driverNickname,
        )

        # Learn track bucket coordinates across rides with 25m off-track outlier rejection (all modes incl. Free-Play)
        recordingActive = bool(isConn and not lapInvalid and (abs(wx) > 0.1 or abs(wz) > 0.1) and lapDist >= 0.0)
        if recordingActive:
            bIdx = int(lapDist // BUCKET_METERS)
            isNewBucket = bIdx not in buckets
            if not isNewBucket:
                cx, cz, cnt = buckets[bIdx]
                distFromCentroid = math.hypot(wx - cx, wz - cz)
                if meta["rideCount"] < 2 or distFromCentroid <= OUTLIER_DIST_M:
                    newCnt = min(50.0, cnt + 1.0)
                    buckets[bIdx] = [cx + (wx - cx) / newCnt, cz + (wz - cz) / newCnt, newCnt]
            else:
                buckets[bIdx] = [wx, wz, 1.0]

            self._unsavedBucketUpdates += 1
            self._activeLapCommitted = False

            if isNewBucket or len(self._activeLapTrace) == 0 or (self._unsavedBucketUpdates % 10 == 0):
                self._rebuildPolylineCache(trackName)

            self._activeLapTrace[bIdx] = {
                "ms": float(curLapMs),
                "wx": wx,
                "wz": wz,
            }

            if len(buckets) >= 20 and self._unsavedBucketUpdates >= 15:
                self._saveBucketsToDb(trackName)

        normPts, _ = self._lastNormPtsCache[trackName]
        progressRatio = max(0.0, min(0.9999, lapDist / max(300.0, meta["trackLengthM"])))
        actX, actZ = (
            self._projectWorldToNorm(trackName, wx, wz, progressRatio)
            if isConn
            else self._interpolateOnPolyline(normPts, 0.0, bool(meta["isPointToPoint"]))
        )

        # Ghost dot position lookup (1v1 opponent ghost OR persisted #1 track record ghost)
        ghost = externalGhost or self._ghostByTrack.get(trackName)
        ghostLapMs = int(ghost.get("lapTimeMs", 0)) if ghost else 0
        ghostLabel = str(ghost.get("nickname", "#1 Rekord")) if ghost else "Referenz-Ghost"
        ghostProgress = progressRatio

        if ghost and isinstance(ghost.get("trace"), dict) and curLapMs > 0:
            trace = ghost["trace"]
            # Find bucket whose elapsed timestamp matches current elapsed lap time
            bestDist = lapDist
            minDiff = 10**9
            for bKeyStr, sample in trace.items():
                diff = abs(float(sample.get("ms", 0.0)) - float(curLapMs))
                if diff < minDiff:
                    minDiff = diff
                    bestDist = int(bKeyStr) * BUCKET_METERS
            ghostProgress = max(0.0, min(0.9999, bestDist / max(300.0, meta["trackLengthM"])))
        elif ghostLapMs > 0 and curLapMs > 0:
            ghostProgress = max(0.0, min(0.9999, (curLapMs / float(ghostLapMs)) % 1.0))
        elif isConn:
            # Slight delta projection around active progress
            ghostProgress = max(0.0, min(0.9999, progressRatio - (deltaMs / max(30000.0, float(ghostLapMs or 75000)))))

        ghostX, ghostZ = self._interpolateOnPolyline(normPts, ghostProgress, bool(meta["isPointToPoint"]))
        gapMeters = (progressRatio - ghostProgress) * meta["trackLengthM"]

        # Sector split colors (Purple = Overall best, Green = Personal best, Amber = Slower)
        s1Ms = int(getattr(snap, "sector1Ms", 0) if snap is not None else 0)
        s2Ms = int(getattr(snap, "sector2Ms", 0) if snap is not None else 0)
        s3Ms = int(getattr(snap, "sector3Ms", 0) if snap is not None else 0)
        bestS1 = int(getattr(snap, "bestSector1Ms", 0) if snap is not None else 0)
        bestS2 = int(getattr(snap, "bestSector2Ms", 0) if snap is not None else 0)
        bestS3 = int(getattr(snap, "bestSector3Ms", 0) if snap is not None else 0)

        overall = self._overallBestSectors.setdefault(trackName, [0, 0, 0])
        secColors: List[str] = []
        for idx, (curS, persBest) in enumerate(((s1Ms, bestS1), (s2Ms, bestS2), (s3Ms, bestS3))):
            if curS <= 0:
                secColors.append("idle")
            else:
                if overall[idx] == 0 or curS <= overall[idx]:
                    overall[idx] = curS
                    secColors.append("purple")
                elif persBest > 0 and curS <= persBest:
                    secColors.append("green")
                else:
                    secColors.append("amber")

        deltaSec = deltaMs / 1000.0
        deltaText = f"{'+' if deltaSec > 0 else ''}{deltaSec:.2f}s" if isConn else "--.--s"
        battleZoomActive = bool(isConn and (abs(deltaMs) <= 650 or abs(gapMeters) <= 45.0))

        payload = {
            "trackName": trackName,
            "isPointToPoint": bool(meta["isPointToPoint"]),
            "rideCount": int(meta["rideCount"]),
            "trackLengthMeters": round(float(meta["trackLengthM"]), 1),
            "points": normPts,
            "s1Idx": max(1, len(normPts) // 3),
            "s2Idx": max(2, (2 * len(normPts)) // 3),
            "isConnected": isConn,
            "activeDot": {
                "x": actX,
                "z": actZ,
                "lapDistance": round(lapDist, 1),
                "progress": round(progressRatio, 4),
                "label": driverNickname or "Fahrer",
            },
            "ghostDot": {
                "x": ghostX,
                "z": ghostZ,
                "progress": round(ghostProgress, 4),
                "label": ghostLabel,
                "lapTimeFormatted": formatMsToLapTime(ghostLapMs) if ghostLapMs > 0 else "--:--.---",
            },
            "deltaMs": int(deltaMs),
            "deltaFormatted": deltaText,
            "gapMeters": round(gapMeters, 1),
            "battleZoomActive": battleZoomActive,
            "zoomWindow": {
                "centerX": actX,
                "centerZ": actZ,
                "spanMeters": 120.0,
            },
            "sectors": {
                "s1Ms": s1Ms,
                "s2Ms": s2Ms,
                "s3Ms": s3Ms,
                "s1Color": secColors[0],
                "s2Color": secColors[1],
                "s3Color": secColors[2],
            },
            "cockpit": {
                "speedKmh": int(getattr(snap, "speedKmh", 0) if snap is not None else 0),
                "gear": int(getattr(snap, "gear", 0) if snap is not None else 0),
                "engineRpm": int(getattr(snap, "engineRpm", 0) if snap is not None else 0),
                "revLightsPct": int(getattr(snap, "revLightsPercent", 0) if snap is not None else 0),
                "throttlePct": int(round(float(getattr(snap, "throttle", 0.0) if snap is not None else 0.0) * 100)),
                "brakePct": int(round(float(getattr(snap, "brake", 0.0) if snap is not None else 0.0) * 100)),
                "gLong": round(float(getattr(snap, "gLong", 0.0) if snap is not None else 0.0), 2),
                "gLat": round(float(getattr(snap, "gLat", 0.0) if snap is not None else 0.0), 2),
                "lapFormatted": formatMsToLapTime(curLapMs),
                "lapInvalid": lapInvalid,
            },
            "learnedBuckets": len(buckets),
            "recordingActive": recordingActive,
        }
        self._lastSnapshot = payload
        return payload

    def getSnapshot(self, activeTrack: str, driverNickname: str = "Bereit") -> Dict[str, Any]:
        """Returns latest cached track-map state or builds clean preview for activeTrack."""
        if self._lastSnapshot is not None and self._lastSnapshot.get("trackName") == activeTrack:
            return self._lastSnapshot
        return self.ingestTelemetry(None, activeTrack=activeTrack, driverNickname=driverNickname)

    def commitCompletedLap(
        self,
        trackName: str,
        nickname: str,
        lapTimeMs: Optional[int],
        isValid: bool = True,
    ) -> None:
        """Persists consensus track buckets and promotes faster valid lap traces to record ghost."""
        key = (trackName or self._activeTrack).strip()
        self._ensureTrackLoaded(key)
        meta = self._metaByTrack[key]
        alreadyAutoCommitted = self._activeLapCommitted or (
            len(self._activeLapTrace) < 3
            and self._lastAutoCommitTs > 0.0
            and (time.time() - self._lastAutoCommitTs) < 2.5
        )
        if not alreadyAutoCommitted:
            meta["rideCount"] = int(meta["rideCount"]) + 1
        self._activeLapCommitted = True
        if self._activeLapTrace:
            self._lastCompletedLapTrace = dict(self._activeLapTrace)

        self._rebuildPolylineCache(key)
        self._saveBucketsToDb(key)

        traceSource = self._activeLapTrace if self._activeLapTrace else self._lastCompletedLapTrace
        if isValid and lapTimeMs and lapTimeMs > 0 and traceSource:
            curGhost = self._ghostByTrack.get(key)
            curBest = int(curGhost.get("lapTimeMs", 0)) if curGhost else 0
            if curBest == 0 or int(lapTimeMs) < curBest:
                ghostData = {
                    "nickname": nickname,
                    "lapTimeMs": int(lapTimeMs),
                    "trace": {str(k): dict(v) for k, v in traceSource.items()},
                    "updatedAt": time.time(),
                }
                self._ghostByTrack[key] = ghostData
                if self._db is not None and hasattr(self._db, "saveTrackGhost"):
                    self._db.saveTrackGhost(key, nickname, int(lapTimeMs), ghostData["trace"])

    def exportActiveLapTrace(self) -> Dict[str, Dict[str, float]]:
        """Returns a copy of the currently buffered distance trace (used for 1v1 Hot-Seat Ghost Duel)."""
        source = self._activeLapTrace if self._activeLapTrace else self._lastCompletedLapTrace
        return {str(k): dict(v) for k, v in source.items()}

    def resetTrackLayout(self, trackName: str) -> None:
        """Clears learned multi-ride track coordinates and ghost trace for trackName."""
        key = (trackName or self._activeTrack).strip()
        self._bucketsByTrack.pop(key, None)
        self._metaByTrack.pop(key, None)
        self._ghostByTrack.pop(key, None)
        self._lastNormPtsCache.pop(key, None)
        self._activeLapTrace.clear()
        self._lastCompletedLapTrace.clear()
        self._activeLapCommitted = False
        self._unsavedBucketUpdates = 0
        self._prevLapNum = 0
        self._prevLapDist = 0.0
        self._lastSnapshot = None
        if self._db is not None and hasattr(self._db, "deleteTrackLayoutAndGhost"):
            self._db.deleteTrackLayoutAndGhost(key)
        self._ensureTrackLoaded(key)
