"""Shared pytest fixtures for isolated HEXADRIVE backend and API testing."""

import pytest
from fastapi.testclient import TestClient

from controller.profile_manager import ProfileManager
from controller.web.database import QueueDatabaseManager
from controller.web.server import HexaDriveWebServer


DEFAULT_TEST_PIN = "2026"


class MockHardwareStatus:
    """Minimal hardware status stub matching EspSerialClient snapshots."""

    def __init__(self):
        self.stateId = 3
        self.stateName = "BEREIT"
        self.isHomed = True
        self.eStopActive = False


class MockEspSerialClient:
    """Mock serial hardware bridge recording remote start and stop commands."""

    def __init__(self):
        self.port = "COM_MOCK"
        self.isConnected = True
        self.hardwareStatus = MockHardwareStatus()
        self.startCalls = 0
        self.stopCalls = 0

    def sendRemoteStart(self) -> None:
        """Records a remote start trigger without touching physical COM ports."""
        self.startCalls += 1

    def sendRemoteStop(self) -> None:
        """Records a remote soft-stop trigger when a session finishes."""
        self.stopCalls += 1


@pytest.fixture
def tempDb(tmp_path):
    """Creates an isolated SQLite WAL database in a temporary test directory."""
    dbPath = str(tmp_path / "test_hexadrive.db")
    db = QueueDatabaseManager(dbPath)
    yield db
    db.close()


@pytest.fixture
def tempProfileMgr(tmp_path):
    """Creates an isolated ProfileManager pointing to a temporary JSON file."""
    cfgPath = str(tmp_path / "test_sim_config.json")
    return ProfileManager(configPath=cfgPath)


@pytest.fixture
def mockDriver():
    """Provides a mock ESP32 serial client for Control Hub hardware hooks."""
    return MockEspSerialClient()


@pytest.fixture
def webServer(tempDb, tempProfileMgr, mockDriver):
    """Instantiates HexaDriveWebServer backed by isolated test dependencies."""
    return HexaDriveWebServer(
        dbManager=tempDb,
        profileManager=tempProfileMgr,
        serialClient=mockDriver,
        host="127.0.0.1",
        port=0,
    )


@pytest.fixture
def client(webServer):
    """Yields a FastAPI TestClient running against the isolated test app."""
    with TestClient(webServer.app) as testClient:
        yield testClient


@pytest.fixture
def adminHeaders(client):
    """Authenticates with the default admin PIN and returns Bearer headers."""
    response = client.post("/api/admin/login", json={"pin": DEFAULT_TEST_PIN})
    assert response.status_code == 200
    token = response.json()["token"]
    return {"Authorization": f"Bearer {token}"}
