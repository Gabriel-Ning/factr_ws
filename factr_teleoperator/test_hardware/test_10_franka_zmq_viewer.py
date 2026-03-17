"""
test_10_franka_zmq_viewer.py

MuJoCo visualizer for the real Franka FR3 robot.

Subscribes to the FollowerState published by franka_server over ZMQ and
mirrors the live joint positions in a MuJoCo viewer.

The RIGHT panel contains 7 joint sliders + 1 gripper slider.
When "Send Commands" is enabled (Space key), the arm slider values are
published as LeaderCommand and the gripper slider as GripperCommand.

Usage
-----
  pixi run run-franka-server          # Terminal 1
  pixi run run-gripper-server         # Terminal 2  (optional)
  pixi run test-franka-viewer         # Terminal 3

  # Remote server:
  python -m test_hardware.test_10_franka_zmq_viewer \\
      --franka-ip 192.168.1.100 --state-port 5556 --cmd-port 5555

Controls
--------
  Right panel sliders  — set target joint angles (rad) + gripper width (m)
  Space                — toggle Send Commands ON/OFF
  S                    — sync arm sliders to current robot position
  Ctrl+C / close window — quit
"""

import argparse
import os
import signal
import sys
import threading
import time

import mujoco
import mujoco.viewer
import numpy as np
import zmq

# ── Locate project root & proto ───────────────────────────────────────────────
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PROJECT_ROOT = os.path.dirname(_THIS_DIR)
sys.path.insert(0, os.path.join(_PROJECT_ROOT, "src"))

from factr_teleop.proto import teleop_pb2  # noqa: E402

# ── MuJoCo model path ─────────────────────────────────────────────────────────
_SCENE_XML = os.path.join(_PROJECT_ROOT, "franka_fr3", "scene_with_hand.xml")

# Joint names as defined in franka_fr3/fr3_with_hand.xml
_JOINT_NAMES = [f"fr3_joint{i}" for i in range(1, 8)]

# Joint limits from fr3_with_hand.xml  [min, max] in radians
_JOINT_LIMITS = [
    (-2.7437,  2.7437),
    (-1.7837,  1.7837),
    (-2.9007,  2.9007),
    (-3.0421, -0.1518),
    (-2.8065,  2.8065),
    ( 0.5445,  4.5169),
    (-3.0159,  3.0159),
]

# Home pose
_HOME_Q = np.array([0.0, -np.pi/4, 0.0, -3*np.pi/4, 0.0, np.pi/2, np.pi/4])


# ─── ZMQ gripper state subscriber ────────────────────────────────────────────

class GripperStateReceiver:
    """Subscribes to GripperState PUB from franka_gripper_server (port 5559)."""
    def __init__(self, franka_ip: str, state_port: int):
        self._ctx = zmq.Context()
        self._sock = self._ctx.socket(zmq.SUB)
        self._sock.setsockopt(zmq.CONFLATE, 1)
        self._sock.setsockopt(zmq.RCVTIMEO, 200)
        addr = f"tcp://{franka_ip}:{state_port}"
        self._sock.connect(addr)
        self._sock.setsockopt(zmq.SUBSCRIBE, b"")
        print(f"[ZMQ] GripperState SUB connected to {addr}")

        self._lock = threading.Lock()
        self._width: float | None = None
        self._running = True
        self._thread = threading.Thread(target=self._recv_loop, daemon=True)
        self._thread.start()

    def _recv_loop(self):
        proto = teleop_pb2.GripperState()
        while self._running:
            try:
                raw = self._sock.recv()
                if proto.ParseFromString(raw):
                    with self._lock:
                        self._width = proto.width
            except zmq.Again:
                pass
            except Exception as e:
                print(f"[ZMQ] gripper state recv error: {e}")

    def get_width(self) -> float | None:
        with self._lock:
            return self._width

    def stop(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self._sock.close()
        self._ctx.term()


# ─── ZMQ subscriber ───────────────────────────────────────────────────────────

class FollowerStateReceiver:
    def __init__(self, franka_ip: str, state_port: int):
        self._ctx = zmq.Context()
        self._sock = self._ctx.socket(zmq.SUB)
        self._sock.setsockopt(zmq.CONFLATE, 1)
        self._sock.setsockopt(zmq.RCVTIMEO, 200)
        addr = f"tcp://{franka_ip}:{state_port}"
        self._sock.connect(addr)
        self._sock.setsockopt(zmq.SUBSCRIBE, b"")
        print(f"[ZMQ] FollowerState SUB connected to {addr}")

        self._lock = threading.Lock()
        self._latest_q: np.ndarray | None = None
        self._latest_tau_ext: np.ndarray | None = None
        self._msg_count = 0
        self._running = True
        self._thread = threading.Thread(target=self._recv_loop, daemon=True)
        self._thread.start()

    def _recv_loop(self):
        proto = teleop_pb2.FollowerState()
        while self._running:
            try:
                raw = self._sock.recv()
                if proto.ParseFromString(raw) and len(proto.joint_positions) == 7:
                    q   = np.array(proto.joint_positions)
                    tau = np.array(proto.tau_ext)
                    with self._lock:
                        self._latest_q = q
                        self._latest_tau_ext = tau
                        self._msg_count += 1
            except zmq.Again:
                pass
            except Exception as e:
                print(f"[ZMQ] recv error: {e}")

    def get_joint_positions(self) -> np.ndarray | None:
        with self._lock:
            return self._latest_q.copy() if self._latest_q is not None else None

    def get_tau_ext(self) -> np.ndarray | None:
        with self._lock:
            return self._latest_tau_ext.copy() if self._latest_tau_ext is not None else None

    def get_msg_count(self) -> int:
        with self._lock:
            return self._msg_count

    def stop(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self._sock.close()
        self._ctx.term()


# ─── ZMQ command publisher ────────────────────────────────────────────────────

class CommandPublisher:
    def __init__(self, factr_ip: str, cmd_port: int, franka_ip: str, gripper_port: int):
        self._ctx = zmq.Context()
        self._franka_ip = franka_ip
        self._gripper_port = gripper_port

        # Arm command PUB
        self._sock = self._ctx.socket(zmq.PUB)
        self._sock.setsockopt(zmq.CONFLATE, 1)
        addr = f"tcp://{factr_ip}:{cmd_port}"
        self._sock.bind(addr)
        print(f"[ZMQ] LeaderCommand PUB bound to {addr}")

        # Gripper command REQ — connects to franka_gripper_server REP socket
        self._gripper_req = self._ctx.socket(zmq.REQ)
        self._gripper_req.setsockopt(zmq.LINGER, 0)
        g_addr = f"tcp://{franka_ip}:{gripper_port}"
        self._gripper_req.connect(g_addr)
        print(f"[ZMQ] GripperAction REQ connected to {g_addr}")

        # Track last width that triggered a service call (None = never sent)
        self._last_sent_width: float | None = None
        # Minimum slider movement (m) required before calling OPEN/CLOSE
        self._gripper_threshold: float = 0.02   # 20 mm

        # Brief sleep so ZMQ slow-joiner doesn't drop first messages
        time.sleep(0.2)

    def send(self, q_target: np.ndarray):
        proto = teleop_pb2.LeaderCommand()
        proto.joint_positions.extend(q_target.tolist())
        proto.timestamp_us = int(time.time() * 1e6)
        try:
            self._sock.send(proto.SerializeToString(), flags=zmq.NOBLOCK)
        except Exception as e:
            print(f"[ZMQ] cmd send error: {e}")

    def send_gripper(self, width: float):
        """Send GripperAction (OPEN/CLOSE) to franka_gripper_server only when
        the slider target has moved more than _gripper_threshold from the last
        sent position.  width in [0, 0.08] m."""
        # Skip if the slider hasn't moved far enough from last sent position
        if (self._last_sent_width is not None and
                abs(width - self._last_sent_width) < self._gripper_threshold):
            return

        want_open = width >= 0.04
        # If this is the first call, also skip if already in the right state
        # (avoid spurious open on startup when gripper_server isn't running)
        proto = teleop_pb2.GripperAction()
        proto.command = (teleop_pb2.GripperAction.OPEN if want_open
                         else teleop_pb2.GripperAction.CLOSE)
        proto.timestamp_us = int(time.time() * 1e6)
        action_str = "OPEN" if want_open else "CLOSE"
        prev_str = f"{self._last_sent_width*1000:.1f} mm" if self._last_sent_width is not None else "none"
        print(f"[ZMQ] Gripper {action_str}  (slider {width*1000:.1f} mm, prev {prev_str})")
        try:
            self._gripper_req.send(proto.SerializeToString())
            poller = zmq.Poller()
            poller.register(self._gripper_req, zmq.POLLIN)
            if poller.poll(timeout=2000):
                self._gripper_req.recv()  # consume GripperState reply
                self._last_sent_width = width
            else:
                # Timeout — reset REQ socket to avoid stuck state
                print("[ZMQ] gripper REQ timeout, resetting socket")
                self._gripper_req.close()
                self._gripper_req = self._ctx.socket(zmq.REQ)
                self._gripper_req.setsockopt(zmq.LINGER, 0)
                self._gripper_req.connect(f"tcp://{self._franka_ip}:{self._gripper_port}")
        except Exception as e:
            print(f"[ZMQ] gripper cmd send error: {e}")

    def stop(self):
        self._sock.close()
        self._gripper_req.close()
        self._ctx.term()


# ─── Shared UI state (main ↔ viewer callback) ─────────────────────────────────

class UIState:
    def __init__(self, q_init: np.ndarray):
        self._lock = threading.Lock()
        # Slider target positions (7 joints)
        self.target_q: np.ndarray = q_init.copy()
        # Gripper target width [m], range [0, 0.08]; 0.04 = half-open
        self.target_gripper: float = 0.04
        # Whether to publish commands
        self.send_enabled: bool = False
        # Request to sync sliders → robot q (set by button press)
        self.sync_request: bool = False

    def get_target(self) -> np.ndarray:
        with self._lock:
            return self.target_q.copy()

    def get_gripper_target(self) -> float:
        with self._lock:
            return self.target_gripper

    def set_target(self, q: np.ndarray):
        with self._lock:
            self.target_q = np.clip(q, [l for l,_ in _JOINT_LIMITS],
                                       [h for _,h in _JOINT_LIMITS])

    def set_gripper_target(self, width: float):
        with self._lock:
            self.target_gripper = float(np.clip(width, 0.0, 0.08))

    def is_sending(self) -> bool:
        with self._lock:
            return self.send_enabled

    def toggle_send(self):
        with self._lock:
            self.send_enabled = not self.send_enabled

    def request_sync(self):
        with self._lock:
            self.sync_request = True

    def consume_sync(self) -> bool:
        with self._lock:
            v = self.sync_request
            self.sync_request = False
            return v


# ─── Main ─────────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="MuJoCo viewer + command sender for franka_server ZMQ"
    )
    parser.add_argument("--franka-ip",  default="127.0.0.1",
                        help="IP of machine running franka_server (default: 127.0.0.1)")
    parser.add_argument("--state-port", type=int, default=5556,
                        help="ZMQ port for FollowerState PUB (default: 5556)")
    parser.add_argument("--cmd-port",   type=int, default=5555,
                        help="ZMQ port for LeaderCommand PUB (default: 5555)")
    parser.add_argument("--factr-ip",   default="*",
                        help="Interface to bind command PUB on (default: *)")
    parser.add_argument("--gripper-port", type=int, default=5558,
                        help="ZMQ port for GripperCommand PUB (default: 5558)")
    parser.add_argument("--gripper-state-port", type=int, default=5559,
                        help="ZMQ port for GripperState SUB from gripper server (default: 5559)")
    args = parser.parse_args()

    # ── Validate model ────────────────────────────────────────────────────────
    if not os.path.exists(_SCENE_XML):
        print(f"[ERROR] MuJoCo scene not found: {_SCENE_XML}")
        sys.exit(1)

    # ── Load MuJoCo model ─────────────────────────────────────────────────────
    print(f"[MuJoCo] Loading model: {_SCENE_XML}")
    model = mujoco.MjModel.from_xml_path(_SCENE_XML)
    data  = mujoco.MjData(model)

    # Resolve joint → qpos index mapping
    joint_qpos_indices = []
    for name in _JOINT_NAMES:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid < 0:
            print(f"[ERROR] Joint '{name}' not found in model"); sys.exit(1)
        joint_qpos_indices.append(model.jnt_qposadr[jid])

    # Finger joint qpos indices for mirroring real gripper width
    def _get_qpos_idx(joint_name):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
        return model.jnt_qposadr[jid] if jid >= 0 else None

    finger1_qpos_idx = _get_qpos_idx("finger_joint1")
    finger2_qpos_idx = _get_qpos_idx("finger_joint2")
    if finger1_qpos_idx is None or finger2_qpos_idx is None:
        print("[WARN] Finger joints not found — gripper state will not be mirrored in qpos")

    # ── ZMQ ───────────────────────────────────────────────────────────────────
    receiver  = FollowerStateReceiver(args.franka_ip, args.state_port)
    gripper_receiver = GripperStateReceiver(args.franka_ip, args.gripper_state_port)
    commander = CommandPublisher(args.factr_ip, args.cmd_port, args.franka_ip, args.gripper_port)

    # Wait up to 5 s for first state message
    print("[ZMQ] Waiting for first FollowerState message...")
    t0 = time.time()
    while receiver.get_joint_positions() is None:
        if time.time() - t0 > 5.0:
            print("[WARN] No message after 5 s — is franka_server running?")
            print("       Opening viewer with default pose.")
            break
        time.sleep(0.05)

    q_init = receiver.get_joint_positions()
    if q_init is None:
        q_init = _HOME_Q.copy()
    else:
        print(f"[MuJoCo] Initial q (rad): {np.round(q_init, 3)}")

    for idx, qi in zip(joint_qpos_indices, q_init):
        data.qpos[idx] = qi
    mujoco.mj_forward(model, data)

    # ── Shared UI state ───────────────────────────────────────────────────────
    ui = UIState(q_init)

    # ── Signal handling ───────────────────────────────────────────────────────
    _shutdown = threading.Event()
    signal.signal(signal.SIGINT,  lambda *_: _shutdown.set())
    signal.signal(signal.SIGTERM, lambda *_: _shutdown.set())

    # ── Per-frame stats ───────────────────────────────────────────────────────
    last_print_time = [time.time()]
    last_msg_count  = [0]

    # ── Key callback: driven from the viewer's key_callback ───────────────────
    # MuJoCo passive viewer key_callback receives (keycode, scancode, action, mods)
    # We map:
    #   Space   → toggle Send Commands
    #   S       → Sync to Robot
    KEY_SPACE = 32
    KEY_S     = ord('S')

    def key_callback(keycode):
        if keycode == KEY_SPACE:
            ui.toggle_send()
            state_str = "ON  → publishing commands" if ui.is_sending() else "OFF → commands paused"
            print(f"[Ctrl] Send Commands: {state_str}")
        elif keycode == KEY_S:
            ui.request_sync()
            print("[Ctrl] Syncing sliders to robot position...")

    # ── Per-frame update ──────────────────────────────────────────────────────
    def per_frame(v):
        """Called every frame of the passive viewer loop."""
        # 1. Mirror live robot state in the viewer qpos (visualisation only).
        #    IMPORTANT: mj_forward re-computes data.ctrl from qpos for position
        #    actuators, which would wipe the user's slider values.  We save and
        #    restore data.ctrl around the call so the sliders stay editable.
        q_robot = receiver.get_joint_positions()
        gripper_width = gripper_receiver.get_width()
        if q_robot is not None:
            saved_ctrl = data.ctrl[:8].copy()          # save all 8 slider values
            for idx, qi in zip(joint_qpos_indices, q_robot):
                data.qpos[idx] = qi
            # Mirror real gripper width into finger qpos (width/2 per finger)
            if gripper_width is not None and finger1_qpos_idx is not None:
                finger_pos = np.clip(gripper_width / 2.0, 0.0, 0.04)  # per-finger max = 0.04
                data.qpos[finger1_qpos_idx] = finger_pos
                data.qpos[finger2_qpos_idx] = finger_pos
            mujoco.mj_forward(model, data)
            data.ctrl[:8] = saved_ctrl                  # restore slider values

        # 2. Publish commands to franka_server / franka_gripper_server if enabled
        if ui.is_sending():
            commander.send(ui.get_target())
            commander.send_gripper(ui.get_gripper_target())

        # 3. Terminal stats every 2 s
        now = time.time()
        if now - last_print_time[0] >= 2.0:
            count = receiver.get_msg_count()
            rate  = (count - last_msg_count[0]) / (now - last_print_time[0])
            tau   = receiver.get_tau_ext()
            tau_s = np.round(tau, 2) if tau is not None else "N/A"
            q_s   = np.round(q_robot, 3) if q_robot is not None else "N/A"
            tgt_s = np.round(ui.get_target(), 3)
            grp_s = f"{ui.get_gripper_target()*1000:.1f} mm"
            grp_real = f"{gripper_width*1000:.1f} mm" if gripper_width is not None else "N/A (no gripper server)"
            send  = "SENDING" if ui.is_sending() else "paused "
            print(f"[Viewer|{send}] {rate:.0f} msg/s")
            print(f"  robot  q={q_s}")
            print(f"  target q={tgt_s}  gripper cmd={grp_s}  gripper real={grp_real}")
            print(f"  tau_ext={tau_s}")
            last_print_time[0] = now
            last_msg_count[0]  = count

    # ── Right-panel slider overlay via mjvFigure ──────────────────────────────
    # We add a figure to the scene that acts as a HUD showing target joints.
    # The user adjusts targets by pressing number keys then arrow keys, or
    # by editing the target array via the terminal (future: full mjUI sliders).
    #
    # For a richer in-viewer slider, we use the viewer's built-in "perturbation"
    # panel approach: we write target_q into data.ctrl so the viewer's "Controls"
    # panel (right panel, Tab key) shows and edits them directly.
    #
    # ── Actuator setup for right-panel slider control ─────────────────────────
    # fr3_with_hand.xml defines 7 position actuators (arm) + 1 gripper actuator.
    # The viewer right panel ("Controls") exposes data.ctrl[0..7] as sliders.
    # ctrl[0..6] = joint targets (rad), ctrl[7] = gripper width [0, 0.08] m.
    n_act = model.nu
    assert n_act == 8, f"Expected 8 actuators (7 arm + 1 gripper), got {n_act}"
    print(f"[MuJoCo] Model has {n_act} actuators — ctrl[0..6]=arm joints, ctrl[7]=gripper width")

    # Initialise ctrl: arm joints to current robot q, gripper half-open
    for i in range(7):
        data.ctrl[i] = q_init[i]
    data.ctrl[7] = 0.04   # 40 mm = half-open

    def sync_ctrl_to_ui():
        """Read viewer slider values (data.ctrl) → ui target state."""
        ui.set_target(np.array(data.ctrl[:7]))
        ui.set_gripper_target(float(data.ctrl[7]))

    def sync_ui_to_ctrl():
        """Push ui target state back into data.ctrl."""
        tgt = ui.get_target()
        for i in range(7):
            data.ctrl[i] = tgt[i]
        data.ctrl[7] = ui.get_gripper_target()

    # ── Launch viewer ─────────────────────────────────────────────────────────
    print("\n[MuJoCo] Viewer controls:")
    print("  Tab              — toggle right panel (joint + gripper sliders)")
    print("  Space            — toggle Send Commands ON/OFF")
    print("  S                — sync arm sliders to current robot position")
    print("  ctrl[0..6]       — arm joint targets (rad)")
    print("  ctrl[7]          — gripper width (m), 0=closed  0.08=fully open")
    print("  Ctrl+C           — quit\n")

    with mujoco.viewer.launch_passive(
        model, data,
        show_left_ui=False,
        show_right_ui=True,   # show right panel (Controls = actuator sliders)
        key_callback=key_callback,
    ) as v:
        try:
            while v.is_running() and not _shutdown.is_set():
                # Read slider values set by user in the right panel → target_q
                sync_ctrl_to_ui()

                # If Sync-to-Robot was requested, push robot q back into ctrl sliders
                if ui.consume_sync():
                    q_robot = receiver.get_joint_positions()
                    if q_robot is not None:
                        ui.set_target(q_robot)
                        sync_ui_to_ctrl()
                        print(f"[Ctrl] Sliders synced: {np.round(q_robot, 3)}")

                per_frame(v)
                v.sync()
                _shutdown.wait(timeout=1.0 / 60.0)
        except KeyboardInterrupt:
            pass
        # No v.close() here — the `with` block's __exit__ handles it once.

    receiver.stop()
    gripper_receiver.stop()
    commander.stop()
    print("[Viewer] Stopped.")


if __name__ == "__main__":
    main()
