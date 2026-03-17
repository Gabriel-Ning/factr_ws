# factr_ws

FACTR force-feedback teleoperation workspace for Franka FR3.

Two sub-projects:

| Folder | Language | Purpose |
|--------|----------|---------|
| `factr_teleoperator/` | Python | Leader arm (Dynamixel), MuJoCo sim, ZMQ client |
| `franka_server/` | C++ | Franka robot control, ZMQ server |

---

## Prerequisites

| Item | Notes |
|------|-------|
| [pixi](https://pixi.sh) | Manages all Python + C++ deps in one environment |
| Franka FR3 + Franka Hand | Firmware compatible with `libfranka 0.15.0` |
| FACTR leader arm | 8 × Dynamixel servos (7 arm + 1 gripper trigger), FTDI USB adapter |
| Two machines (or one with loopback) | **Robot PC** runs `franka_server`; **FACTR PC** runs `factr_teleop` |

---

## Network & Port Map

```
Same PC (default: 127.0.0.1 loopback)         Franka Robot (192.168.1.100)
┌──────────────────────────────────────┐         ┌────────────────┐
│  factr_teleop (Python)  500 Hz       │         │   Franka FR3   │
│  franka_server  (C++)   1 kHz        │◄───────►│   + Hand       │
│  franka_gripper_server  100 Hz state │         └────────────────┘
│                                      │
│  port 5555 PUB  ──► cmd  (arm)       │  (loopback)
│  port 5556 SUB  ◄── state (arm)      │
│  port 5558 REQ  ──► gripper action   │
│  port 5559 SUB  ◄── gripper state    │
└──────────────────────────────────────┘
```

**Communication rates:**
- Arm commands:  **500 Hz** (FACTR PC → Robot PC, ZMQ PUB/SUB)
- Follower state: **1 kHz**  (Robot PC → FACTR PC, inside `franka_server` control callback)
- Gripper state:  **100 Hz** (Robot PC PUB broadcast)
- Gripper cmd:    **on demand** (REQ/REP, only fires on OPEN/CLOSE trigger)

---

## One-time Setup

### 1. Clone

```bash
git clone https://github.com/Gabriel-Ning/factr_ws.git
cd factr_ws
```

### 2. Install pixi

```bash
curl -fsSL https://pixi.sh/install.sh | sh
# restart shell, then:
pixi install          # installs all Python + C++ toolchain deps
```

### 3. Set up Dynamixel USB serial permissions (once per machine)

```bash
pixi run setup-serial
# log out and back in (or reboot) for the dialout group to take effect
# replug the USB adapter
```

### 4. Build the C++ Franka server

```bash
pixi run build-franka-server
# binaries appear in franka_server/build/
```

### 5. Configure IPs

Edit `factr_teleoperator/src/factr_teleop/configs/franka_real.yaml`.

**Default (franka_server and factr_teleop on the same PC):**

```yaml
franka_real:
  franka_ip: "127.0.0.1"   # loopback — franka_server runs on this same machine
  factr_ip:  "*"             # bind all interfaces
  cmd_port:          5555
  state_port:        5556
  log_port:          5557
  gripper_port:      5558
```

**If running on separate PCs**, set `franka_ip` to the Robot PC's IP (e.g. `192.168.1.100`)
and ensure the two machines can reach each other over the network.

### 6. Calibrate the leader arm (once, or after hardware changes)

With the leader arm at the Franka home pose:

```bash
pixi run calibrate-real
```

Saved offsets are written into `franka_real.yaml` under `dynamixel.joint_offsets`.

---

## Running Teleoperation

### Robot PC

```bash
# Option A — launch both servers in separate terminal tabs (requires gnome-terminal)
pixi run run-robot-servers

# Option B — launch manually in two separate terminals
pixi run run-franka-server    # Terminal 1 — arm control @ 1 kHz
pixi run run-gripper-server   # Terminal 2 — gripper OPEN/CLOSE service
```

### FACTR PC

```bash
pixi run real
```

The startup sequence:
1. Loads saved calibration offsets from `franka_real.yaml`
2. Waits for first `FollowerState` from `franka_server` (confirms connectivity)
3. Prompts you to match the leader arm to the Franka home pose (norm error < 0.8 rad)
4. Pre-seeds the EMA filter for 500 ms (prevents cartesian reflex on start)
5. Enters the 500 Hz teleoperation loop

**Gripper trigger logic:**
- Squeezing trigger > 15° below calibrated neutral → sends **CLOSE**
- Releasing trigger > 15° above calibrated neutral → sends **OPEN**
- Commands are edge-triggered (fires once per transition, not continuously)

---

## MuJoCo Simulation (no hardware needed)

```bash
# Optional: calibrate against the sim model first
pixi run calibrate-sim

# Run simulation
pixi run sim
```

---

## Live Robot Viewer

Mirrors the real robot state in MuJoCo and optionally sends joint commands from sliders:

```bash
# Robot PC must have franka_server running first
pixi run test-franka-viewer
```

Controls:
- **Tab** — toggle right panel (joint + gripper sliders)
- **Space** — toggle Send Commands ON/OFF
- **S** — sync sliders to current robot position
- **Ctrl+C** — quit

---

## Hardware Tests (Dynamixel)

Run these in order to validate the leader arm before full teleoperation:

```bash
pixi run test-connection    # 1. verify USB connection
pixi run test-positions     # 2. read joint positions
pixi run test-rate          # 3. measure read rate
pixi run test-zero-torque   # 4. release all torques
pixi run test-joints        # 5. move joints individually
pixi run test-calibration   # 6. interactive calibration
pixi run test-monitor       # 7. live position monitor
pixi run test-grav-comp     # 8. gravity compensation demo
```

---

## Troubleshooting

| Symptom | Fix |
|---------|-----|
| `No FollowerState after 10 s` | Check `franka_server` is running; verify `franka_ip` in yaml |
| `cartesian_reflex` on start | Re-run `calibrate-real`; match start position more carefully |
| `ZMQError: Address already in use` | A previous server is still running — kill it: `pkill franka_server` |
| Gripper not responding | Check `franka_gripper_server` is running on robot PC |
| Dynamixel not found | Re-run `setup-serial` and replug USB |
| Build fails | Check `libfranka` version matches robot firmware — edit `pixi.toml` if needed |
