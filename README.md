# Quest-Pose

Minimal WebXR toolkit to stream and visualize Meta Quest headset, controller, and hand poses.

| Controller | Hand Tracking |
| :---: | :---: |
| ![Controller preview](assets/demo.gif) | ![Hand-tracking preview](assets/hand_demo.gif) |

## Quick Start

```bash
pip install -r requirements.txt
python src/vr_server.py
```

1. Open `https://<PC_LAN_IP>:8443/` on your PC (3D monitor) and Quest browser (accept self-signed cert).
2. Select **Controller** or **Hand** mode and click **Enter AR / VR**.

> Use your LAN IP (not a VPN IP) and allow inbound **TCP 8443**.

## Signal Flow

```mermaid
flowchart TD
    A["Quest (Head / Controller / Hand)"] -->|"HTTPS / WSS :8443"| B["LAN Web (AR/VR Overlay)"]
    B -->|"JSON + 25 joints"| C["PC Server (src/vr_server.py)"]
    C --> D["3D Web Monitor"]
    C -->|"ZMQ vr_data :5567"| E["EE Teleop (src/vr_ee_teleop.py)"]
    E -->|"target_tcp (4x4), gripper"| F["Robot Arm"]
```

## Robot Interface

```python
import time
import numpy as np
from src.vr_ee_teleop import PoseSubscriber, VREETeleop

teleop = VREETeleop(hand="right", scale=2 / 3)
tcp = np.eye(4)

with PoseSubscriber("tcp://127.0.0.1:5567") as sub:
    while True:
        # Event-driven poll follows the headset's full 72–120 Hz rate.
        sub.socket.poll(16)
        now = time.monotonic()
        sub.receive_into(teleop, now)
        cmd = teleop.target(now, tcp)
        if cmd is not None:
            target_tcp, gripper = cmd  # 4x4 SE(3) in meters, 0=closed..1=open
            tcp = target_tcp           # send to your robot / IK here
```

Adapters for `lerobot-kinematics`, `reBot`, `ARX X5`, `UR`, `Franka Panda`, callbacks, and 25 `XRHand` joints: [docs/ROBOT_ADAPTERS.md](docs/ROBOT_ADAPTERS.md).

## CLI

```bash
python src/vr_server.py --https-port 9443 --zmq-endpoint tcp://127.0.0.1:5568
python src/vr_server.py --no-zmq
python src/vr_ee_teleop.py --hand right --scale 0.67
```

## Notes

- Supports Windows, Linux, and macOS (Python 3.11+).
- Prefers `immersive-ar` passthrough overlay and falls back to `immersive-vr`.
- `VREETeleop` ignores hand-tracking by default; read `joints` / `pinchDistance` via callback or ZMQ.
- Auto-generated TLS files in `.runtime/` are ignored by `.gitignore`.
