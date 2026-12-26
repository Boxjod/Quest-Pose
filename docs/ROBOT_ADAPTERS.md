# Robot Adapters

Minimal examples showing how to connect `Quest-Pose` to different robots and IK libraries.

> **Units & conventions**: `target_tcp` is a `4x4` SE(3) matrix in meters (`target_tcp[:3, 3]` position, `target_tcp[:3, :3]` rotation). `gripper` is normalized (`0.0` = closed, `1.0` = open).
>
> Only the **reBot** example calls verified APIs from this workspace; the other adapters are minimal stubs to plug into your installed SDK.

## Helpers

```python
import numpy as np
from scipy.spatial.transform import Rotation

def to_xyz_rpy(T: np.ndarray) -> np.ndarray:
    return np.r_[T[:3, 3], Rotation.from_matrix(T[:3, :3]).as_euler("xyz")]

def to_xyz_quat(T: np.ndarray) -> np.ndarray:
    return np.r_[T[:3, 3], Rotation.from_matrix(T[:3, :3]).as_quat()]  # x, y, z, w
```

## `lerobot-kinematics`

```python
def send_lerobot_ik(target_tcp: np.ndarray, gripper: float, q_current: np.ndarray, solver):
    pose = to_xyz_rpy(target_tcp)
    q_target = solver.ik(pose, q_current)  # replace with your solver API
    return q_target, gripper
```

## `reBot` (`rebot-joycon`)

```python
from ReBot_Kinematics import get_robot, rebot_IK

robot = get_robot("rebot_b601_dm")

def send_rebot(target_tcp: np.ndarray, gripper: float, q_current: np.ndarray):
    pose = to_xyz_rpy(target_tcp)
    q_next, ok = rebot_IK(q_current.copy(), pose, robot=robot, quiet=True)
    if ok:
        return q_next, gripper  # pass to MuJoCo sim or ReBot SDK
    return q_current, gripper
```

## `ARX X5`

```python
def send_arx_x5(target_tcp: np.ndarray, gripper: float, arm):
    # Map meters + xyz/rpy to your ARX X5 SDK EE command
    arm.set_ee_pose(to_xyz_rpy(target_tcp), gripper)
```

## `UR`

```python
def send_ur(target_tcp: np.ndarray, gripper: float, rtde_c):
    rotvec = Rotation.from_matrix(target_tcp[:3, :3]).as_rotvec()
    pose = np.r_[target_tcp[:3, 3], rotvec].tolist()
    rtde_c.servoL(pose, 0.5, 0.5, 1 / 60, 0.1, 300)
```

## `Franka Panda`

```python
def send_franka_panda(target_tcp: np.ndarray, gripper: float, panda):
    # Pass 4x4 SE(3) or xyz + quaternion to your Franka controller
    panda.set_ee_pose(to_xyz_quat(target_tcp), gripper)
```

## In-Process Callback (No ZMQ)

```python
from src.vr_server import run_server

def on_pose(packet: dict) -> None:
    right = packet["rightController"]
    if right.get("tracked"):
        print(right["position"], right["quaternion"], right["triggerValue"])

run_server(on_pose=on_pose, zmq_endpoint=None)
```

## Hand-Tracking Mode (25 `XRHand` Joints & Pinch)

In **Hand** mode (`packet["inputMode"] == "hand"`), each hand packet includes:

- `position` / `quaternion`: wrist pose (`poseSpace == "wrist"`, or fallback `grip` / `target-ray`).
- `joints`: dict of up to 25 WebXR `XRHand` joints (`{x, y, z, radius, q?}`, where `q` is compact `[x, y, z, w]` joint orientation for roll/twist).
- `fingerLengths`: real physical finger lengths in meters (`{thumb, index, middle, ring, pinky}`) summed along tracked joint chains.
- `fingerRoll`: per-finger axial roll in degrees relative to the wrist orientation (`{thumb, index, middle, ring, pinky}`).
- `pinchDistance`: thumb-tip to index-tip distance in meters.
- `triggerValue` / `trigger`: normalized pinch closure (`0.0` open .. `1.0` closed).

```python
from src.vr_server import run_server

def on_pose(packet: dict) -> None:
    if packet.get("inputMode") != "hand":
        return
    right = packet["rightController"]
    if right.get("tracked"):
        print("wrist:", right["position"])
        print("pinch_cm:", None if right["pinchDistance"] is None else round(right["pinchDistance"] * 100, 1))
        print("joints:", len(right.get("joints", {})))

run_server(on_pose=on_pose, zmq_endpoint=None)
```
