"""
Real-time WebSocket connection hub for broadcasting queue, ticket, and hardware updates
to Stand-TVs, visitor smartphones, and admin consoles.
"""

import asyncio
from typing import Any, Dict, Optional
from fastapi import WebSocket

from controller.web.database import QueueDatabaseManager, QueueError


class WebSocketHub:
    """Manages active WebSocket clients segmented by public, admin, and ticket roles."""

    def __init__(self):
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._publicClients: set[WebSocket] = set()
        self._adminClients: set[WebSocket]  = set()
        self._ticketClients: Dict[WebSocket, str] = {}

    def setEventLoop(self, loop: asyncio.AbstractEventLoop) -> None:
        """Captures the FastAPI asyncio event loop for cross-thread broadcasts."""
        self._loop = loop

    async def connect(self, websocket: WebSocket, role: str = "public", token: str = "") -> None:
        """Accepts and registers a WebSocket connection under its target feed."""
        await websocket.accept()
        self._loop = asyncio.get_running_loop()

        if role == "admin":
            self._adminClients.add(websocket)
        elif role == "ticket" and token:
            self._ticketClients[websocket] = token
        else:
            self._publicClients.add(websocket)

    def disconnect(self, websocket: WebSocket) -> None:
        """Removes a closed WebSocket connection from all subscription pools."""
        self._publicClients.discard(websocket)
        self._adminClients.discard(websocket)
        self._ticketClients.pop(websocket, None)

    async def broadcastAll(
        self,
        dbManager: QueueDatabaseManager,
        hardwareStatus: Dict[str, Any],
    ) -> None:
        """Serializes and pushes updated snapshots to all subscribed WebSocket clients."""
        if self._publicClients:
            publicState = dbManager.getPublicState(hardwareStatus=hardwareStatus)
            await self._sendToSet(self._publicClients, {"type": "state", "data": publicState})

        if self._adminClients:
            adminState = dbManager.getAdminState(hardwareStatus=hardwareStatus)
            await self._sendToSet(self._adminClients, {"type": "admin_state", "data": adminState})

        if self._ticketClients:
            uniqueTokens = set(self._ticketClients.values())
            payloadCache: Dict[str, Dict[str, Any]] = {}
            for tok in uniqueTokens:
                try:
                    payloadCache[tok] = dbManager.getTicketStatusPayload(tok)
                except QueueError:
                    continue

            deadSockets = []
            for ws, tok in list(self._ticketClients.items()):
                payload = payloadCache.get(tok)
                if payload is None:
                    continue
                try:
                    await ws.send_json({"type": "ticket", "data": payload})
                except Exception:
                    deadSockets.append(ws)

            for ws in deadSockets:
                self.disconnect(ws)

    def scheduleBroadcast(
        self,
        dbManager: QueueDatabaseManager,
        hardwareStatus: Dict[str, Any],
    ) -> None:
        """Triggers a WebSocket broadcast safely from synchronous background threads (e.g. Tkinter)."""
        if self._loop is not None and not self._loop.is_closed():
            asyncio.run_coroutine_threadsafe(
                self.broadcastAll(dbManager, hardwareStatus),
                self._loop,
            )

    async def _sendToSet(self, clients: set[WebSocket], message: Dict[str, Any]) -> None:
        """Sends JSON message to every client in a set, pruning disconnected sockets."""
        dead = []
        for ws in list(clients):
            try:
                await ws.send_json(message)
            except Exception:
                dead.append(ws)

        for ws in dead:
            self.disconnect(ws)
