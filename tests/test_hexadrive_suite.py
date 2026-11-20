"""Automated test suite covering HEXADRIVE check-in, queue math, self-service, security, and GDPR."""

from tests.conftest import DEFAULT_TEST_PIN


def _createVisitorTicket(client, nickname: str, **extraFields) -> dict:
    """Helper to submit a visitor check-in request with mandatory consent enabled."""
    payload = {"nickname": nickname, "consentAccepted": True}
    payload.update(extraFields)
    response = client.post("/api/checkin", json=payload)
    assert response.status_code == 200, response.text
    return response.json()


# =============================================================================
# 1. CHECK-IN VALIDATION, DUPLICATE NAMES & LEGAL PAGES
# =============================================================================


def test_checkinMinimalValidWithoutOptionalFields(client):
    """Accepts check-in containing only a nickname and the single consent checkbox."""
    data = _createVisitorTicket(client, "Max")

    assert data["nickname"] == "Max"
    assert data["experiencePreset"] == "Standard"
    assert data["status"] == "WAITING"
    assert data["queuePosition"] == 1
    assert data["ticketNumber"] >= 1
    assert isinstance(data["token"], str) and len(data["token"]) > 0


def test_checkinRejectsInvalidNicknamesAndMissingConsent(client):
    """Rejects empty, short, >20-char, profane nicknames and missing mandatory consent."""
    invalidPayloads = [
        {"nickname": "", "consentAccepted": True},
        {"nickname": "A", "consentAccepted": True},
        {"nickname": "A" * 21, "consentAccepted": True},
        {"nickname": "hitler", "consentAccepted": True},
        {"nickname": "fuck", "consentAccepted": True},
        {"nickname": "Arschloch", "consentAccepted": True},
        {"nickname": "Max", "consentAccepted": False},
    ]

    for payload in invalidPayloads:
        res = client.post("/api/checkin", json=payload)
        assert res.status_code == 400, f"Expected 400 for {payload}, got {res.status_code}"


def test_checkinDuplicateNicknameDisambiguation(client):
    """Appends #2, #3 suffixes automatically when identical active nicknames check in."""
    first = _createVisitorTicket(client, "Max")
    second = _createVisitorTicket(client, "Max")
    third = _createVisitorTicket(client, "Max")

    assert first["nickname"] == "Max"
    assert second["nickname"] == "Max #2"
    assert third["nickname"] == "Max #3"


def test_legalPagesAndApiEndpointsReachable(client):
    """Verifies all three legal notice pages and the structured JSON legal API."""
    expectedPages = {
        "/legal/dsgvo": "Datenschutzbestimmungen",
        "/legal/haftung": "Haftungsausschluss",
        "/legal/teilnahme": "Teilnahmebedingungen",
    }

    for path, expectedTitle in expectedPages.items():
        res = client.get(path)
        assert res.status_code == 200
        assert expectedTitle in res.text

    notFoundRes = client.get("/legal/unbekannt")
    assert notFoundRes.status_code == 404

    apiRes = client.get("/api/legal")
    assert apiRes.status_code == 200
    docs = apiRes.json()
    assert set(docs.keys()) == {"teilnahme", "haftung", "dsgvo"}


# =============================================================================
# 2. QUEUE LOGIC, DYNAMIC WAIT TIME & VISITOR SELF-SERVICE
# =============================================================================


def test_queueDynamicWaitTimeAndLifecycle(client, adminHeaders):
    """Tracks wait times across check-in, call-next, active drive, completion, and leaderboard."""
    settingsRes = client.put(
        "/api/admin/settings",
        json={"slotDurationSec": 180, "changeoverSec": 60},
        headers=adminHeaders,
    )
    assert settingsRes.status_code == 200

    d1 = _createVisitorTicket(client, "Driver1")
    d2 = _createVisitorTicket(client, "Driver2")
    d3 = _createVisitorTicket(client, "Driver3")

    assert d1["queuePosition"] == 1
    assert d1["estimatedWaitSec"] == 0
    assert d2["queuePosition"] == 2
    assert d2["estimatedWaitSec"] == 240
    assert d3["queuePosition"] == 3
    assert d3["estimatedWaitSec"] == 480

    pubBefore = client.get("/api/state").json()
    assert pubBefore["queueCount"] == 3
    assert pubBefore["nextCheckinWaitSec"] == 720

    callRes = client.post("/api/admin/queue/call-next", headers=adminHeaders)
    assert callRes.status_code == 200
    assert callRes.json()["status"] == "CALLED"
    assert client.get(f"/api/ticket/{d1['token']}").json()["alertStage"] == 2
    assert client.get(f"/api/ticket/{d2['token']}").json()["estimatedWaitSec"] == 240

    startRes = client.post("/api/admin/queue/start-next", headers=adminHeaders)
    assert startRes.status_code == 200
    assert startRes.json()["status"] == "ACTIVE"

    d2WhileActive = client.get(f"/api/ticket/{d2['token']}").json()
    assert d2WhileActive["queuePosition"] == 1
    assert 15 <= d2WhileActive["estimatedWaitSec"] <= 180

    completeRes = client.post(
        "/api/admin/queue/complete",
        json={"bestLapStr": "1:18.452", "lapCount": 3, "validLaps": 3},
        headers=adminHeaders,
    )
    assert completeRes.status_code == 200
    assert completeRes.json()["status"] == "COMPLETED"
    assert completeRes.json()["bestLapMs"] == 78452

    d2After = client.get(f"/api/ticket/{d2['token']}").json()
    assert d2After["queuePosition"] == 1
    assert d2After["estimatedWaitSec"] == 0

    pubAfter = client.get("/api/state").json()
    assert pubAfter["leaderboard"][0]["nickname"] == "Driver1"
    assert pubAfter["leaderboard"][0]["lapTimeMs"] == 78452


def test_queueVipInsertMovesDirectlyToFirstPlace(client, adminHeaders):
    """Places VIP entries directly at position #1 ahead of waiting visitors."""
    _createVisitorTicket(client, "GuestOne")
    _createVisitorTicket(client, "GuestTwo")

    vipRes = client.post(
        "/api/admin/queue/vip",
        json={"nickname": "VIPGuest", "experiencePreset": "Intensiv / Racer"},
        headers=adminHeaders,
    )
    assert vipRes.status_code == 200
    vipData = vipRes.json()
    assert vipData["isVip"] is True
    assert vipData["queuePosition"] == 1

    waitingNames = [item["nickname"] for item in client.get("/api/state").json()["waitingQueue"]]
    assert waitingNames == ["VIPGuest", "GuestOne", "GuestTwo"]


def test_queuePausedModesAndDisabledCheckinBlockNewEntries(client, adminHeaders):
    """Marks waiting tickets as paused and blocks check-ins during FREE_PLAY, WARTUNG, or pause."""
    ticket = _createVisitorTicket(client, "WaitingGuest")

    for mode in ("FREE_PLAY", "WARTUNG"):
        assert client.put(
            "/api/admin/settings",
            json={"operatingMode": mode},
            headers=adminHeaders,
        ).status_code == 200

        statusData = client.get(f"/api/ticket/{ticket['token']}").json()
        assert statusData["isPaused"] is True
        assert statusData["operatingMode"] == mode

        blockedRes = client.post("/api/checkin", json={"nickname": "LateGuest", "consentAccepted": True})
        assert blockedRes.status_code == 403

    assert client.put(
        "/api/admin/settings",
        json={"operatingMode": "MESSE", "checkinEnabled": False},
        headers=adminHeaders,
    ).status_code == 200

    pausedCheckin = client.post("/api/checkin", json={"nickname": "LateGuest", "consentAccepted": True})
    assert pausedCheckin.status_code == 403


def test_selfServiceCancelFreesSlotImmediately(client):
    """Cancels a visitor ticket and shifts subsequent waiting guests forward immediately."""
    _createVisitorTicket(client, "Alpha")
    beta = _createVisitorTicket(client, "Beta")
    gamma = _createVisitorTicket(client, "Gamma")

    assert client.get(f"/api/ticket/{gamma['token']}").json()["queuePosition"] == 3

    cancelRes = client.post(f"/api/ticket/{beta['token']}/cancel")
    assert cancelRes.status_code == 200
    assert cancelRes.json()["status"] == "CANCELLED"

    gammaAfter = client.get(f"/api/ticket/{gamma['token']}").json()
    assert gammaAfter["queuePosition"] == 2
    waitingNames = [item["nickname"] for item in client.get("/api/state").json()["waitingQueue"]]
    assert waitingNames == ["Alpha", "Gamma"]


def test_selfServiceSnoozeShiftsBackAndBlocksAfterMaximum(client, adminHeaders):
    """Pushes a waiting visitor back by configured positions and rejects after 2 snoozes."""
    assert client.put(
        "/api/admin/settings",
        json={"snoozePositions": 2, "maxSnoozeCount": 2},
        headers=adminHeaders,
    ).status_code == 200

    first = _createVisitorTicket(client, "First")
    _createVisitorTicket(client, "Second")
    _createVisitorTicket(client, "Third")
    _createVisitorTicket(client, "Fourth")

    snoozeOne = client.post(f"/api/ticket/{first['token']}/snooze")
    assert snoozeOne.status_code == 200
    assert snoozeOne.json()["queuePosition"] == 3
    assert snoozeOne.json()["snoozeCount"] == 1
    assert snoozeOne.json()["snoozesRemaining"] == 1

    # Return visitor to position #1 so a second snooze has room to shift back cleanly
    assert client.post(
        f"/api/admin/queue/{first['id']}/move",
        json={"direction": "first"},
        headers=adminHeaders,
    ).status_code == 200

    snoozeTwo = client.post(f"/api/ticket/{first['token']}/snooze")
    assert snoozeTwo.status_code == 200
    assert snoozeTwo.json()["queuePosition"] == 3
    assert snoozeTwo.json()["snoozeCount"] == 2
    assert snoozeTwo.json()["snoozesRemaining"] == 0

    assert client.post(
        f"/api/admin/queue/{first['id']}/move",
        json={"direction": "first"},
        headers=adminHeaders,
    ).status_code == 200

    snoozeThree = client.post(f"/api/ticket/{first['token']}/snooze")
    assert snoozeThree.status_code == 400


# =============================================================================
# 3. SECURITY HARDENING: ADMIN AUTH, BRUTE-FORCE LOCKOUT, XSS & GDPR
# =============================================================================


def test_adminEndpointsBlockUnauthenticatedRequests(client):
    """Blocks access to protected admin endpoints when no valid session cookie/token is supplied."""
    protectedCalls = [
        ("GET", "/api/admin/state", None),
        ("PUT", "/api/admin/settings", {"operatingMode": "WARTUNG"}),
        ("POST", "/api/admin/queue/call-next", None),
        ("POST", "/api/admin/gdpr/anonymize", None),
    ]

    for method, url, payload in protectedCalls:
        res = client.request(method, url, json=payload)
        assert res.status_code == 401, f"{method} {url} should require auth"

    badBearer = client.get("/api/admin/state", headers={"Authorization": "Bearer invalid-token"})
    assert badBearer.status_code == 401


def test_adminPinBruteForceTriggersTemporaryLockout(client):
    """Locks out repeated admin login attempts with HTTP 429 after 5 wrong PIN failures."""
    for attempt in range(4):
        res = client.post("/api/admin/login", json={"pin": "0000"})
        assert res.status_code == 401, f"Attempt {attempt + 1} should return 401"

    fifthAttempt = client.post("/api/admin/login", json={"pin": "0000"})
    assert fifthAttempt.status_code == 429

    blockedValidAttempt = client.post("/api/admin/login", json={"pin": DEFAULT_TEST_PIN})
    assert blockedValidAttempt.status_code == 429


def test_xssAndSqlInjectionPayloadsAreSanitizedOrRejected(client, adminHeaders):
    """Strips or rejects script/HTML payloads and neutralizes SQL injection syntax safely."""
    pureScript = client.post(
        "/api/checkin",
        json={"nickname": "<script>alert(1)</script>", "consentAccepted": True},
    )
    assert pureScript.status_code == 400

    pureImg = client.post(
        "/api/checkin",
        json={"nickname": "<img src=x onerror=alert(1)>", "consentAccepted": True},
    )
    assert pureImg.status_code == 400

    tagged = _createVisitorTicket(client, "<b>Max</b>")
    assert tagged["nickname"] == "Max"

    ticketHtml = client.get(f"/ticket/{tagged['token']}").text
    assert "<b>Max</b>" not in ticketHtml
    assert "<script>alert" not in ticketHtml

    sqlLike = _createVisitorTicket(client, "Max'; DROP TABLE--")
    assert ";" not in sqlLike["nickname"]
    assert "'" not in sqlLike["nickname"]
    assert client.get("/api/admin/state", headers=adminHeaders).status_code == 200


def test_gdprAnonymizationWipesContactDataWhileKeepingLapLeaderboard(client, adminHeaders, tempDb):
    """Clears email, phone, and IP while preserving nicknames and leaderboard lap times."""
    racer = _createVisitorTicket(
        client,
        "PrivacyRacer",
        email="racer@example.com",
        phone="+43 660 123456",
    )

    publicState = client.get("/api/state").json()
    for waitingEntry in publicState["waitingQueue"]:
        assert "email" not in waitingEntry
        assert "phone" not in waitingEntry

    ticketState = client.get(f"/api/ticket/{racer['token']}").json()
    assert "email" not in ticketState
    assert "phone" not in ticketState

    assert client.post("/api/admin/queue/start-next", headers=adminHeaders).status_code == 200
    assert client.post(
        "/api/admin/queue/complete",
        json={"bestLapStr": "1:19.123", "lapCount": 2, "validLaps": 2},
        headers=adminHeaders,
    ).status_code == 200

    anonRes = client.post("/api/admin/gdpr/anonymize", headers=adminHeaders)
    assert anonRes.status_code == 200
    assert anonRes.json()["anonymizedRows"] >= 1

    row = tempDb._conn.execute(
        "SELECT nickname, email, phone, clientIp, bestLapMs FROM queue_entries WHERE id = ?",
        (racer["id"],),
    ).fetchone()
    assert row["nickname"] == "PrivacyRacer"
    assert row["email"] == ""
    assert row["phone"] == ""
    assert row["clientIp"] == ""
    assert row["bestLapMs"] == 79123

    leaderboard = client.get("/api/state").json()["leaderboard"]
    assert len(leaderboard) == 1
    assert leaderboard[0]["nickname"] == "PrivacyRacer"
    assert leaderboard[0]["lapTimeMs"] == 79123


# =============================================================================
# 4. CONTROL HUB HOOKS, HARDWARE BRIDGE & PNG ARTIFACTS
# =============================================================================


def test_controlHubSyncTriggersSyncPresetAndAutoStop(client, webServer, tempProfileMgr, mockDriver):
    """Verifies Control Hub sync methods drive ProfileManager presets and ESP soft-stop."""
    _createVisitorTicket(client, "HubDriver", experiencePreset="Intensiv / Racer")

    called = webServer.triggerCallNext()
    assert called["status"] == "CALLED"

    active = webServer.triggerStartNext()
    assert active["status"] == "ACTIVE"
    assert tempProfileMgr.activePreset == "Intensiv / Racer"

    completed = webServer.triggerCompleteActive(bestLapStr="1:15.000", lapCount=3, validLaps=3)
    assert completed["status"] == "COMPLETED"
    assert completed["bestLapMs"] == 75000
    assert mockDriver.stopCalls == 1


def test_qrAndShareCardPngEndpointsReturnValidImages(client):
    """Ensures offline QR generation and themed 1080x1920 share cards emit valid PNGs."""
    import io
    from PIL import Image
    from controller.web.share_card import ShareCardGenerator

    racer = _createVisitorTicket(client, "PngRacer")

    qrRes = client.get("/api/qr.png")
    assert qrRes.status_code == 200
    assert qrRes.headers["content-type"] == "image/png"
    assert qrRes.content.startswith(b"\x89PNG\r\n\x1a\n")

    cardRes = client.get(f"/api/ticket/{racer['token']}/share-card.png")
    assert cardRes.status_code == 200
    assert cardRes.headers["content-type"] == "image/png"
    assert cardRes.content.startswith(b"\x89PNG\r\n\x1a\n")

    cardImg = Image.open(io.BytesIO(cardRes.content))
    assert cardImg.size == (1080, 1920)

    themedSamples = {}
    for themeKey in ("", "theme-oled", "theme-racing-red", "theme-light-auto"):
        raw = ShareCardGenerator.renderShareCardPng(racer, "http://127.0.0.1:8000", webTheme=themeKey)
        img = Image.open(io.BytesIO(raw))
        assert img.size == (1080, 1920)
        themedSamples[themeKey] = raw
    assert len(set(themedSamples.values())) == 4
