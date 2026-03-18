# data_collection_relay

Standalone ZMQ subscriber that records FACTR teleoperation episodes from the
**TeleopFrame relay** published by `factr_teleop_franka_real` on port **5560**.

This subproject has **minimal dependencies** (numpy, pyzmq, protobuf) and can
run on any machine that has network access to the relay socket — no Dynamixel,
MuJoCo, pinocchio, or libfranka required.

---

## Data model

Each `TeleopFrame` is assembled inside `update_communication()` at ~500 Hz and
contains one **time-aligned snapshot** of the full system state:

| Field | Shape | Description |
|-------|-------|-------------|
| `q_cmd` | (N, 7) | Joint position command sent to Franka [rad] |
| `q_leader` | (N, 7) | Leader arm measured positions [rad] |
| `dq_leader` | (N, 7) | Leader arm measured velocities [rad/s] |
| `tau_leader` | (N, 7) | Leader arm applied torques [N·m] |
| `q_follower` | (N, 7) | Franka measured positions [rad] |
| `dq_follower` | (N, 7) | Franka measured velocities [rad/s] |
| `tau_ext` | (N, 7) | Franka external torque estimate [N·m] |
| `ee_pose` | (N, 4, 4) | O\_T\_EE end-effector pose (row-major) |
| `gripper_action` | (N,) int8 | 0=none, 1=OPEN fired, 2=CLOSE fired |
| `timestamp_us` | (N,) int64 | Wall-clock timestamp [µs] |

---

## Quick start (via pixi workspace)

```bash
# 1. Generate proto bindings (once, or after proto changes)
pixi run gen-proto-relay

# 2. Record 5 episodes of 20 s each → saved to ./runs/
pixi run collect-data -- -n 5 -d 20 -o ./runs
```

---

## Standalone setup (outside pixi)

```bash
cd data_collection_relay

# Generate proto bindings
pip install grpcio-tools
python src/data_collection_relay/generate_proto.py

# Install the package
pip install -e .

# Record episodes
collect-data --relay-ip 127.0.0.1 -n 5 -d 20 -o ./runs
```

---

## Python API

```python
from data_collection_relay import FrankaDataCollector

collector = FrankaDataCollector(relay_ip="127.0.0.1", relay_port=5560)
ok = collector.connect(timeout=5.0)   # waits for first TeleopFrame

collector.start_episode()
import time; time.sleep(10)
episode = collector.stop_episode()    # → EpisodeData

FrankaDataCollector.save_episode(episode, "runs/ep_000.npz")
data = FrankaDataCollector.load_episode("runs/ep_000.npz")
# data["q_cmd"].shape  →  (N, 7)

collector.disconnect()
```

---

## Project structure

```
data_collection_relay/
  pyproject.toml               ← independent deps (numpy, pyzmq, protobuf)
  README.md
  proto/
    teleop.proto               ← proto source (keep in sync with franka_server/proto/)
  src/
    data_collection_relay/
      __init__.py
      collector.py             ← FrankaDataCollector, EpisodeData
      generate_proto.py        ← dev helper: regenerates proto/teleop_pb2.py
      main.py                  ← CLI entry point (collect-data script)
      proto/
        __init__.py
        teleop_pb2.py          ← generated — do not edit (run gen-proto-relay)
```

---

## Keeping proto in sync

`proto/teleop.proto` is a **copy** of `franka_server/proto/teleop.proto`.
After any proto changes in the main workspace, run:

```bash
pixi run gen-proto-relay
```

to regenerate both `factr_teleoperator` and `data_collection_relay` bindings.
