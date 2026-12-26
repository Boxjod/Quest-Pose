"""Generic VR end-effector (6-DoF TCP + gripper) teleoperation module.

Author: boxjod

Consumes Quest-Pose WebXR controller packets over ZeroMQ (``vr_data <JSON>``) and
computes relative 4x4 target end-effector poses plus normalized gripper openings.

This module is intentionally decoupled from any specific robot, SDK, IK solver,
or simulator (no ``rebot-joycon``, MuJoCo, or hardware dependencies).

Dependencies:
    numpy, scipy, pyzmq

Minimal integration example::

    import time
    import numpy as np
    from vr_ee_teleop import PoseSubscriber, VREETeleop

    teleop = VREETeleop(
        hand="right",
        scale=2 / 3,
        timeout=0.3,
        workspace=np.array([[0.0, -0.45, 0.0], [0.45, 0.45, 0.68]]),
    )
    subscriber = PoseSubscriber("tcp://127.0.0.1:5567")
    current_tcp = np.eye(4)

    try:
        while True:
            now = time.monotonic()
            subscriber.receive_into(teleop, now)
            cmd = teleop.target(now, current_tcp)
            if cmd is not None:
                target_tcp, gripper_opening = cmd
                # Send target_tcp (4x4 SE(3)) and gripper_opening (0=closed, 1=open)
                # to your robot IK / controller here.
                current_tcp = target_tcp
            time.sleep(1 / 60)
    finally:
        subscriber.close()

Safety contract:
    - Hold the grip button to clutch; release grip to pause and re-anchor.
    - Tracking loss, session changes, reference/pose space switches, timeouts,
      hand-tracking fallback, or invalid packets immediately stop output and
      require releasing grip once before resuming.
    - Uses local monotonic time (never headset wall-clock time) for timeouts.
"""
from __future__ import annotations

import argparse
import json
import re
import time
from typing import Optional, Tuple

import numpy as np
from scipy.spatial.transform import Rotation
import zmq

# Default mapping from WebXR local-floor (X right, Y up, -Z forward)
# to standard robot base frame (X forward, Y left, Z up). Units: metres.
DEFAULT_XR_TO_ROBOT = np.array([
    [0.0, 0.0, -1.0],
    [-1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
], dtype=float)

DEFAULT_ZMQ_ENDPOINT = "tcp://127.0.0.1:5567"


class VREETeleop:
    """Relative 6-DoF end-effector teleoperation controller for Quest-Pose VR data."""

    def __init__(
        self,
        hand: str = "right",
        scale: float = 2 / 3,
        timeout: float = 0.3,
        xr_to_robot: Optional[np.ndarray] = None,
        workspace: Optional[np.ndarray] = None,
        grip_threshold: float = 0.5,
    ) -> None:
        if hand not in ("left", "right"):
            raise ValueError("hand must be 'left' or 'right'")
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError("scale must be a finite positive number")
        if not np.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be a finite positive number")
        if not 0.0 < grip_threshold < 1.0:
            raise ValueError("grip_threshold must be between 0 and 1")

        self.hand = hand
        self.key = hand + "Controller"
        self.scale = float(scale)
        self.timeout = float(timeout)
        self.grip_threshold = float(grip_threshold)

        mapping = DEFAULT_XR_TO_ROBOT if xr_to_robot is None else np.asarray(xr_to_robot, dtype=float)
        if mapping.shape != (3, 3) or not np.isfinite(mapping).all():
            raise ValueError("xr_to_robot must be a finite 3x3 rotation matrix")
        self.xr_to_robot = mapping.copy()

        if workspace is None:
            self.workspace = None
        else:
            bounds = np.asarray(workspace, dtype=float)
            if bounds.shape != (2, 3) or not np.isfinite(bounds).all():
                raise ValueError("workspace must have shape (2, 3) as [[xmin,ymin,zmin],[xmax,ymax,zmax]]")
            if np.any(bounds[0] > bounds[1]):
                raise ValueError("workspace lower bounds must be <= upper bounds")
            self.workspace = bounds.copy()

        self.last_received: Optional[float] = None
        self.sample: Optional[Tuple[np.ndarray, np.ndarray, float, float]] = None
        self.anchor: Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]] = None
        self.ready = False
        self.space: Optional[Tuple[object, object]] = None
        self.state = "waiting for controller data"
        self.received_packets = 0
        self.valid_packets = 0
        self.last_packet: Optional[float] = None
        self.input_info: dict = {}

    def stop(self, reason: str) -> None:
        """Clear active clutch/sample and require releasing grip to resume."""
        self.sample = self.anchor = None
        self.last_received = None
        self.ready = False
        self.state = reason

    def receive(self, packet: object, now: float) -> None:
        """Validate every received packet, including release/session barriers."""
        self.received_packets += 1
        self.last_packet = now
        if self.last_received is not None and now - self.last_received > self.timeout:
            self.stop("data timeout; release grip to resume")
        try:
            if not isinstance(packet, dict):
                raise ValueError("expected object")
            if packet.get("type") == "session_state":
                self.stop("VR session changed; release grip to resume")
                return
            hand = packet[self.key]
            space = (packet.get("referenceSpace"), hand.get("poseSpace", packet.get("poseSpace")))
            if self.space is not None and space != self.space:
                self.stop("reference space changed; release grip to resume")
            self.space = space
            profiles = hand.get("profiles", [])
            self.input_info = {
                key: hand.get(key)
                for key in (
                    "profiles",
                    "inputKind",
                    "tracked",
                    "gripValue",
                    "triggerValue",
                    "position",
                    "poseSpace",
                    "trackingReason",
                    "tracking",
                )
            }
            self.input_info["clientVersion"] = packet.get("clientVersion", "old-page")

            # Reject emulated hand-tracking sources without physical grip buttons.
            if (
                hand.get("inputKind") == "hand-tracking"
                or any(re.search(r"(^|-)hand(-|$)", p) for p in profiles)
            ):
                self.stop("hand tracking detected; switch to physical controllers")
                return
            if hand.get("tracked") is not True:
                if not packet.get("clientVersion"):
                    self.stop("controller pose missing; refresh Quest-Pose page and re-enter VR")
                elif hand.get("trackingReason") == "session-not-visible":
                    self.stop("VR session not visible; close system menu and return to VR")
                else:
                    self.stop("controller pose unavailable; release grip once recovered")
                return
            if hand.get("gamepadMapping", "xr-standard") != "xr-standard":
                self.stop("unsupported button layout; expected xr-standard")
                return

            position = np.array([hand["position"][k] for k in "xyz"], dtype=float)
            quaternion = np.array([hand["quaternion"][k] for k in "xyzw"], dtype=float)
            grip = float(hand["gripValue"])
            trigger = float(hand["triggerValue"])
            if (
                not np.isfinite(np.r_[position, quaternion, grip, trigger]).all()
                or np.linalg.norm(quaternion) < 1e-8
                or not 0.0 <= grip <= 1.0
                or not 0.0 <= trigger <= 1.0
            ):
                raise ValueError("invalid pose or buttons")
            rotation = Rotation.from_quat(quaternion).as_matrix()
        except (KeyError, TypeError, ValueError, AttributeError, OverflowError):
            self.stop("invalid controller data; release grip to resume")
            return

        self.last_received = now
        self.valid_packets += 1
        self.sample = (position, rotation, grip, trigger)
        if grip < self.grip_threshold:
            self.anchor = None
            self.ready = True
            self.state = "ready; hold grip to move"

    def target(
        self,
        now: float,
        current_tcp: np.ndarray,
    ) -> Optional[Tuple[np.ndarray, float]]:
        """Compute ``(target_tcp_4x4, gripper_opening)`` or ``None`` when clutched off."""
        if self.last_received is None:
            return None
        if now - self.last_received > self.timeout:
            self.stop("data timeout; release grip to resume")
        if self.sample is None:
            return None

        position, rotation, grip, trigger = self.sample
        if grip < self.grip_threshold:
            return None
        if not self.ready:
            self.state = "release grip to enable control"
            return None

        tcp = np.asarray(current_tcp, dtype=float)
        if tcp.shape != (4, 4) or not np.isfinite(tcp).all():
            self.stop("invalid current TCP matrix; release grip to resume")
            return None

        if self.anchor is None:
            self.anchor = (position.copy(), rotation.copy(), tcp.copy())
        p0, r0, tcp0 = self.anchor

        target = tcp0.copy()
        delta_pos = self.scale * (self.xr_to_robot @ (position - p0))
        target_pos = tcp0[:3, 3] + delta_pos
        if self.workspace is not None:
            target_pos = np.clip(target_pos, self.workspace[0], self.workspace[1])
        target[:3, 3] = target_pos

        delta_rot = self.xr_to_robot @ rotation @ r0.T @ self.xr_to_robot.T
        target[:3, :3] = delta_rot @ tcp0[:3, :3]
        self.state = "controlling"
        return target, 1.0 - trigger  # Normalized opening: 0=closed, 1=open.

    def diagnostics(self, now: float) -> dict:
        """Return packet counters, age, and latest input metadata."""
        return {
            "state": self.state,
            "packets": self.received_packets,
            "valid_packets": self.valid_packets,
            "packet_age_ms": None if self.last_packet is None else round((now - self.last_packet) * 1000),
            "input": self.input_info.copy(),
        }


class PoseSubscriber:
    """Non-blocking ZeroMQ subscriber for Quest-Pose ``vr_data`` packets."""

    def __init__(self, endpoint: str = DEFAULT_ZMQ_ENDPOINT, topic: str = "vr_data ", rcvhwm: int = 16) -> None:
        self.endpoint = endpoint
        self.topic = topic
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.SUB)
        self.socket.setsockopt(zmq.RCVHWM, rcvhwm)
        self.socket.setsockopt_string(zmq.SUBSCRIBE, topic)
        self.socket.connect(endpoint)

    def receive_into(self, controller: VREETeleop, now: float, max_packets: int = 64) -> None:
        """Preserve release/loss packets while draining to the newest pose."""
        for _ in range(max_packets):
            try:
                raw = self.socket.recv(flags=zmq.NOBLOCK)
            except zmq.Again:
                return
            try:
                packet = json.loads(raw.split(b" ", 1)[1])
            except (ValueError, IndexError, UnicodeError):
                controller.stop("invalid Quest-Pose JSON; release grip to resume")
            else:
                controller.receive(packet, now)
        controller.stop("input backlog; release grip to resume")

    def close(self) -> None:
        self.socket.close(0)
        self.context.term()

    def __enter__(self) -> "PoseSubscriber":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


def _positive(value: str) -> float:
    result = float(value)
    if not np.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError("must be a finite positive number")
    return result


def main(argv: Optional[list[str]] = None) -> None:
    """Run a standalone monitor printing computed end-effector targets."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--endpoint", default=DEFAULT_ZMQ_ENDPOINT)
    parser.add_argument("--hand", choices=("left", "right"), default="right")
    parser.add_argument("--scale", type=_positive, default=2 / 3)
    parser.add_argument("--timeout", type=_positive, default=0.3)
    parser.add_argument("--rate", type=_positive, default=60.0, help="loop rate in Hz")
    parser.add_argument("--duration", type=_positive, help="exit after this many seconds")
    args = parser.parse_args(argv)

    teleop = VREETeleop(hand=args.hand, scale=args.scale, timeout=args.timeout)
    current_tcp = np.eye(4)
    started = last = time.monotonic()
    report_at = started
    previous_state = None
    period = 1.0 / args.rate

    with PoseSubscriber(args.endpoint) as subscriber:
        print(f"VR EE Teleop | hand={args.hand} | endpoint={args.endpoint}", flush=True)
        try:
            while True:
                now = time.monotonic()
                if args.duration is not None and now - started >= args.duration:
                    break
                if now - last > args.timeout:
                    teleop.stop("consumer paused; release grip to resume")
                subscriber.receive_into(teleop, now)
                command = teleop.target(now, current_tcp)
                if command is not None:
                    current_tcp, opening = command
                else:
                    opening = None
                last = now

                if teleop.state != previous_state:
                    print(f"[state] {teleop.state}", flush=True)
                    previous_state = teleop.state
                if now >= report_at:
                    pos = np.round(current_tcp[:3, 3], 4).tolist()
                    rpy = np.round(Rotation.from_matrix(current_tcp[:3, :3]).as_euler("xyz"), 4).tolist()
                    print(
                        f"pos={pos} rpy={rpy} gripper={opening} "
                        f"valid={teleop.valid_packets}/{teleop.received_packets}",
                        flush=True,
                    )
                    report_at = now + 0.5
                time.sleep(max(0.0, period - (time.monotonic() - now)))
        except KeyboardInterrupt:
            print("Stopped.", flush=True)


if __name__ == "__main__":
    main()
