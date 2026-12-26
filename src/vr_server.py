"""Standalone VR WebXR controller server with 3D visualization and robot hooks.

Author: boxjod

Features:
- Serves the local HTTPS WebXR page and 3D headset/controller monitor (no CDN).
- Auto-generates a local self-signed TLS certificate in ``.runtime/``.
- Receives WebXR controller poses/buttons over WebSocket (``/ws``).
- Publishes ``vr_data <JSON>`` frames over ZeroMQ for external robot processes.
- Exposes optional in-process callbacks (``on_pose`` / ``on_session_state``) so
  a robot arm controller can plug in directly without changing this server.

Runs without any robot arm, MuJoCo, IK solver, or ``rebot-joycon`` dependency.
"""
from __future__ import annotations

import argparse
import asyncio
from collections import deque
from contextlib import suppress
from datetime import datetime, timedelta, timezone
import errno
import ipaddress
import json
import logging
import math
from pathlib import Path
import socket
import ssl
import time
from typing import Callable, Optional
import urllib.error
import urllib.request

from aiohttp import WSMsgType, web
from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from cryptography.x509.oid import NameOID
import zmq

ROOT = Path(__file__).resolve().parents[1]
WEB_UI = ROOT / "web-ui"
LOG = logging.getLogger("vr_server")
STATE = web.AppKey("reader", object)

PoseCallback = Callable[[dict], None]
SessionCallback = Callable[[str], None]


def local_addresses() -> list[str]:
    addresses = {"127.0.0.1"}
    with suppress(OSError):
        addresses.update(socket.gethostbyname_ex(socket.gethostname())[2])
    return sorted(addresses)


def tls_context(directory: Path, addresses: list[str]) -> ssl.SSLContext:
    directory.mkdir(parents=True, exist_ok=True)
    cert_path, key_path = directory / "cert.pem", directory / "key.pem"
    regenerate = True
    if cert_path.exists() and key_path.exists():
        with suppress(ValueError, x509.ExtensionNotFound):
            cert = x509.load_pem_x509_certificate(cert_path.read_bytes())
            names = cert.extensions.get_extension_for_class(x509.SubjectAlternativeName).value
            covered = {str(ip) for ip in names.get_values_for_type(x509.IPAddress)}
            regenerate = (
                not set(addresses).issubset(covered)
                or cert.not_valid_after_utc < datetime.now(timezone.utc) + timedelta(days=1)
            )
    if regenerate:
        key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
        subject = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "Quest-Pose local reader")])
        now = datetime.now(timezone.utc)
        cert = (
            x509.CertificateBuilder()
            .subject_name(subject)
            .issuer_name(subject)
            .public_key(key.public_key())
            .serial_number(x509.random_serial_number())
            .not_valid_before(now - timedelta(minutes=5))
            .not_valid_after(now + timedelta(days=365))
            .add_extension(
                x509.SubjectAlternativeName(
                    [
                        x509.DNSName("localhost"),
                        *[x509.IPAddress(ipaddress.ip_address(ip)) for ip in addresses],
                    ]
                ),
                critical=False,
            )
            .sign(key, hashes.SHA256())
        )
        key_path.write_bytes(
            key.private_bytes(
                serialization.Encoding.PEM,
                serialization.PrivateFormat.PKCS8,
                serialization.NoEncryption(),
            )
        )
        cert_path.write_bytes(cert.public_bytes(serialization.Encoding.PEM))
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(cert_path, key_path)
    return context


def valid_pose_packet(data: object) -> bool:
    if not isinstance(data, dict) or any(
        k not in data for k in ("timestamp", "head", "leftController", "rightController")
    ):
        return False
    timestamp = data["timestamp"]
    if not isinstance(timestamp, (int, float)) or not math.isfinite(timestamp):
        return False
    for key in ("head", "leftController", "rightController"):
        item = data[key]
        if not isinstance(item, dict):
            return False
        for field, components in (("position", "xyz"), ("quaternion", "xyzw")):
            value = item.get(field)
            if value is None:  # Tracking may legitimately be unavailable.
                continue
            if not isinstance(value, dict):
                return False
            if any(
                not isinstance(value.get(c), (int, float)) or not math.isfinite(value[c])
                for c in components
            ):
                return False
    return True


class Reader:
    """Holds latest VR state, publishes ZMQ frames, and invokes robot callbacks."""

    def __init__(
        self,
        zmq_endpoint: Optional[str] = "tcp://127.0.0.1:5567",
        on_pose: Optional[PoseCallback] = None,
        on_session_state: Optional[SessionCallback] = None,
    ) -> None:
        self.endpoint = zmq_endpoint
        self.on_pose = on_pose
        self.on_session_state = on_session_state
        self.context: Optional[zmq.Context] = None
        self.publisher: Optional[zmq.Socket] = None
        self.producer: Optional[web.WebSocketResponse] = None
        self.monitors: set[web.WebSocketResponse] = set()
        self.peer: Optional[str] = None
        self.latest: Optional[dict] = None
        self.received_at: Optional[float] = None
        self.frames = 0
        self.times: deque[float] = deque(maxlen=2000)
        self._last_monitor_push = 0.0

    def notify_monitors(self, force: bool = False) -> None:
        if not self.monitors:
            return
        now = time.monotonic()
        # Push up to ~60 Hz to desktop monitor tabs without blocking the ingest loop.
        if not force and now - self._last_monitor_push < 1 / 60:
            return
        self._last_monitor_push = now
        payload = json.dumps(self.status(), allow_nan=False)
        stale = []
        for client in self.monitors:
            if client.closed:
                stale.append(client)
                continue
            asyncio.create_task(self._send_monitor(client, payload))
        for client in stale:
            self.monitors.discard(client)

    async def _send_monitor(self, client: web.WebSocketResponse, payload: str) -> None:
        with suppress(Exception):
            await client.send_str(payload)

    def publish(self, data: dict) -> None:
        if self.publisher is not None:
            self.publisher.send_string("vr_data " + json.dumps(data, allow_nan=False), flags=zmq.NOBLOCK)

    def handle_pose(self, data: dict) -> None:
        self.publish(data)
        self.latest = data
        self.received_at = time.monotonic()
        self.times.append(self.received_at)
        self.frames += 1
        self.notify_monitors()
        if self.on_pose is not None:
            try:
                self.on_pose(data)
            except Exception:
                LOG.exception("on_pose callback raised an exception")

    def invalidate(self, reason: str) -> None:
        self.latest = None
        self.received_at = None
        self.times.clear()
        self.publish(
            {
                "type": "session_state",
                "active": False,
                "reason": reason,
                "timestamp": int(time.time() * 1000),
            }
        )
        self.notify_monitors(force=True)
        if self.on_session_state is not None:
            try:
                self.on_session_state(reason)
            except Exception:
                LOG.exception("on_session_state callback raised an exception")

    def status(self) -> dict:
        now = time.monotonic()
        while self.times and self.times[0] < now - 2:
            self.times.popleft()
        age = None if self.received_at is None else now - self.received_at
        connected = self.producer is not None and not self.producer.closed
        fresh = connected and age is not None and age < 1
        hz = (
            (len(self.times) - 1) / (self.times[-1] - self.times[0])
            if fresh and len(self.times) > 1
            else 0
        )
        return {
            "service": "quest-pose",
            "connected": connected,
            "streaming": fresh,
            "peer": self.peer,
            "frames": self.frames,
            "hz": round(hz, 1),
            "age_ms": None if age is None else round(age * 1000),
            "latest": self.latest,
            "zmq_endpoint": self.endpoint,
        }


async def websocket(request: web.Request) -> web.WebSocketResponse:
    reader: Reader = request.app[STATE]
    if reader.producer is not None and not reader.producer.closed:
        raise web.HTTPConflict(text="Another headset tab is connected. Close it before connecting this tab.")
    ws = web.WebSocketResponse(heartbeat=10, max_msg_size=65536)
    reader.producer = ws
    reader.peer = request.remote
    try:
        await ws.prepare(request)
        LOG.info("Headset connected: %s", reader.peer)
        async for msg in ws:
            if msg.type != WSMsgType.TEXT:
                continue
            try:
                data = json.loads(msg.data)
                if isinstance(data, dict) and data.get("type") == "session_state" and data.get("active") is False:
                    reader.invalidate("XR session ended")
                elif valid_pose_packet(data):
                    reader.handle_pose(data)
                else:
                    await ws.send_json({"error": "Invalid pose packet"})
            except (ValueError, TypeError, OverflowError):
                await ws.send_json({"error": "Invalid JSON or non-finite number"})
    finally:
        if reader.producer is ws:
            reader.producer = None
            reader.peer = None
            reader.invalidate("WebSocket disconnected")
            LOG.info("Headset disconnected")
    return ws


async def monitor_websocket(request: web.Request) -> web.WebSocketResponse:
    reader: Reader = request.app[STATE]
    ws = web.WebSocketResponse(heartbeat=15, max_msg_size=65536)
    await ws.prepare(request)
    reader.monitors.add(ws)
    with suppress(Exception):
        await ws.send_json(reader.status())
    try:
        async for _ in ws:
            pass
    finally:
        reader.monitors.discard(ws)
    return ws


async def status(request: web.Request) -> web.Response:
    return web.json_response(request.app[STATE].status(), headers={"Cache-Control": "no-store"})


async def index(request: web.Request) -> web.FileResponse:
    return web.FileResponse(WEB_UI / "index.html")


async def console_status(reader: Reader) -> None:
    previous = -1
    while True:
        await asyncio.sleep(1)
        state = reader.status()
        if state["frames"] == previous or state["latest"] is None:
            continue
        previous = state["frames"]
        parts = []
        for key in ("leftController", "rightController"):
            hand = state["latest"][key]
            pos = hand.get("position")
            xyz = "untracked" if pos is None else " ".join(f"{pos[c]:+.3f}" for c in "xyz")
            parts.append(f"{key}: [{xyz}] trigger={hand.get('trigger', 0)} grip={hand.get('gripActive', False)}")
        LOG.info("%.1f Hz | %s", state["hz"], " | ".join(parts))


async def lifecycle(app: web.Application):
    reader: Reader = app[STATE]
    task = None
    if reader.endpoint is not None:
        reader.context = zmq.Context()
        reader.publisher = reader.context.socket(zmq.PUB)
        reader.publisher.setsockopt(zmq.SNDHWM, 2)
        reader.publisher.setsockopt(zmq.LINGER, 0)
        reader.publisher.bind(reader.endpoint)
        if reader.endpoint.endswith(":*"):
            reader.endpoint = reader.publisher.getsockopt_string(zmq.LAST_ENDPOINT)
    try:
        task = asyncio.create_task(console_status(reader))
        yield
    finally:
        if task:
            task.cancel()
            with suppress(asyncio.CancelledError):
                await task
        if reader.publisher is not None:
            reader.publisher.close(0)
            reader.publisher = None
        if reader.context is not None:
            reader.context.term()
            reader.context = None


async def shutdown(app: web.Application) -> None:
    reader: Reader = app[STATE]
    if reader.producer is not None:
        await reader.producer.close(code=1001, message=b"Server stopping")
    for client in list(reader.monitors):
        with suppress(Exception):
            await client.close(code=1001, message=b"Server stopping")
    reader.monitors.clear()


async def fresh_web_assets(request: web.Request, response: web.StreamResponse) -> None:
    if request.path == "/" or request.path.startswith("/assets/"):
        response.headers["Cache-Control"] = "no-store, max-age=0"
        if request.path == "/" or request.path.endswith(".html"):
            response.headers["Content-Type"] = "text/html; charset=utf-8"
        elif request.path.endswith(".css"):
            response.headers["Content-Type"] = "text/css; charset=utf-8"
        elif request.path.endswith((".js", ".mjs")):
            response.headers["Content-Type"] = "application/javascript; charset=utf-8"


def create_app(
    zmq_endpoint: Optional[str] = "tcp://127.0.0.1:5567",
    on_pose: Optional[PoseCallback] = None,
    on_session_state: Optional[SessionCallback] = None,
) -> web.Application:
    """Create the aiohttp application with optional in-process robot callbacks."""
    app = web.Application(client_max_size=65536)
    app[STATE] = Reader(zmq_endpoint=zmq_endpoint, on_pose=on_pose, on_session_state=on_session_state)
    app.router.add_get("/api/status", status)
    app.router.add_get("/ws", websocket)
    app.router.add_get("/ws/monitor", monitor_websocket)
    app.router.add_get("/", index)
    app.router.add_static("/assets/", WEB_UI)
    app.cleanup_ctx.append(lifecycle)
    app.on_shutdown.append(shutdown)
    app.on_response_prepare.append(fresh_web_assets)
    return app


def existing_reader(host: str, port: int) -> Optional[dict]:
    probe_host = {"0.0.0.0": "127.0.0.1", "::": "::1"}.get(host, host)
    if ":" in probe_host:
        probe_host = f"[{probe_host}]"
    opener = urllib.request.build_opener(
        urllib.request.ProxyHandler({}),
        urllib.request.HTTPSHandler(context=ssl._create_unverified_context()),
    )
    try:
        with opener.open(f"https://{probe_host}:{port}/api/status", timeout=1) as response:
            data = json.loads(response.read(131072))
        if isinstance(data, dict) and data.get("service") == "quest-pose":
            return data
    except (OSError, ValueError, urllib.error.URLError):
        pass
    return None


def print_addresses(host: str, port: int) -> None:
    addresses = local_addresses() if host in ("0.0.0.0", "::") else [host]
    for address in addresses:
        if ":" in address:
            address = f"[{address}]"
        print(f"  https://{address}:{port}", flush=True)


def run_server(
    host: str = "0.0.0.0",
    https_port: int = 8443,
    zmq_endpoint: Optional[str] = "tcp://127.0.0.1:5567",
    on_pose: Optional[PoseCallback] = None,
    on_session_state: Optional[SessionCallback] = None,
) -> int:
    """Start the HTTPS WebXR server with optional robot callbacks."""
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s", datefmt="%H:%M:%S")
    existing = existing_reader(host, https_port)
    if existing is not None:
        print(f"\nVR server is already running on port {https_port}.", flush=True)
        print_addresses(host, https_port)
        print(f"ZMQ: {existing.get('zmq_endpoint')}", flush=True)
        return 0

    addresses = local_addresses()
    context = tls_context(ROOT / ".runtime", addresses)
    print("\nQuest-Pose server (HTTPS + WebXR + 3D Monitor)", flush=True)
    print_addresses(host, https_port)
    if zmq_endpoint is None:
        print("ZMQ: disabled (in-process callback mode)", flush=True)
    else:
        print(f"ZMQ: {zmq_endpoint}  topic: vr_data", flush=True)
    print("Ctrl+C to stop.\n", flush=True)

    app = create_app(zmq_endpoint=zmq_endpoint, on_pose=on_pose, on_session_state=on_session_state)
    try:
        web.run_app(app, host=host, port=https_port, ssl_context=context, access_log=None)
    except zmq.ZMQError as exc:
        if exc.errno != zmq.EADDRINUSE:
            raise
        print(f"\nCannot start: ZMQ address {zmq_endpoint} is already in use.", flush=True)
        return 1
    except OSError as exc:
        if exc.errno not in (errno.EADDRINUSE, 10048) and getattr(exc, "winerror", None) != 10048:
            raise
        print(f"\nCannot start: HTTPS address {host}:{https_port} is already in use.", flush=True)
        return 1
    return 0


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--https-port", type=int, default=8443)
    parser.add_argument("--zmq-endpoint", default="tcp://127.0.0.1:5567")
    parser.add_argument("--no-zmq", action="store_true", help="disable ZMQ publishing")
    args = parser.parse_args(argv)
    return run_server(
        host=args.host,
        https_port=args.https_port,
        zmq_endpoint=None if args.no_zmq else args.zmq_endpoint,
    )


if __name__ == "__main__":
    raise SystemExit(main())
