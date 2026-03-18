"""
factr_teleop_franka_real.py

Concrete implementation of FACTRTeleop for the real Franka FR3 robot.
Uses ZMQ and Protobuf for communication.

Follows the abstract interface of FACTRTeleop.
"""

import logging
import time

import numpy as np
from factr_teleop.factr_teleop import FACTRTeleop
from factr_teleop.zmq_follower_client import ZMQFollowerClient

logger = logging.getLogger(__name__)

# How long without a FollowerState message before we declare franka_server dead
_DISCONNECT_TIMEOUT_S = 1.0
# Print applied torques at this interval (seconds)
_TORQUE_PRINT_INTERVAL_S = 1.0


class FACTRTeleopFrankaReal(FACTRTeleop):
    def __init__(self, config_path: str, force_recalibrate: bool = False):
        self._force_recalibrate = force_recalibrate
        super().__init__(config_path)

        # Additional state for leader logging
        self.leader_arm_tau = np.zeros(7)
        self._first_cmd = True   # for one-shot startup print
        self._last_torque_print = 0.0  # wall-clock time of last torque print

        # Torque feedback scale: read from config (default 1.0 = unchanged)
        self.torque_feedback_scale = (
            self.config.get("controller", {})
                       .get("torque_feedback", {})
                       .get("scale", 1.0)
        )
        print(f"[FrankaReal] torque_feedback_scale = {self.torque_feedback_scale:.3f}")

    def _get_dynamixel_offsets(self, verbose=True):
        """
        Load joint offsets saved by `pixi run calibrate-real` from the yaml config.
        Falls back to live re-calibration if no saved offsets are found,
        or if force_recalibrate=True (used by test_06_calibration).

        Run `pixi run calibrate-real` once before running `pixi run real`.
        """
        stored = self.config.get("dynamixel", {}).get("joint_offsets", [])
        if stored and len(stored) == self.num_motors and not self._force_recalibrate:
            self.joint_offsets = np.array(stored, dtype=float)
            if verbose:
                print("[FrankaReal] Loaded saved calibration offsets from config:")
                print(f"             offsets (rad): {[f'{x:.4f}' for x in self.joint_offsets]}")
                print(f"             offsets (π/2): [{', '.join(f'{int(round(x/(np.pi/2)))}*π/2' for x in self.joint_offsets)}]")
            return

        # Live calibration — either no saved offsets or force_recalibrate=True.
        if self._force_recalibrate:
            print("[FrankaReal] force_recalibrate=True — running live calibration (ignoring yaml offsets).")
        else:
            print("[FrankaReal] ⚠  No saved offsets found — running live calibration.")
            print("              Tip: run `pixi run calibrate-real` once to save offsets to yaml.")
        super()._get_dynamixel_offsets(verbose=verbose)

    def set_up_communication(self):
        """
        Initializes ZMQ sockets and waits for the first follower state message.
        Requires franka_server to be running and publishing on state_port.
        """
        cfg = self.config.get("franka_real", {})
        franka_ip = cfg.get("franka_ip", "172.16.0.1")
        factr_ip = cfg.get("factr_ip", "*")
        cmd_port = cfg.get("cmd_port", 5555)
        state_port = cfg.get("state_port", 5556)
        log_port = cfg.get("log_port", 5557)
        gripper_port = cfg.get("gripper_port", 5558)

        print(f"[FrankaReal] Connecting to franka_server at {franka_ip}:{state_port} ...")
        self._zmq_client = ZMQFollowerClient(
            factr_ip=factr_ip,
            franka_ip=franka_ip,
            cmd_port=cmd_port,
            state_port=state_port,
            log_port=log_port,
            gripper_port=gripper_port,
        )

        # Wait for the first state message to confirm connectivity
        print(f"[FrankaReal] Waiting for FollowerState (cmd PUB bound to *:{cmd_port}) ...")
        start_time = time.time()
        while self._zmq_client.get_follower_state() is None:
            if time.time() - start_time > 10.0:
                print("[FrankaReal] ✗ Timeout — no message after 10 s.")
                print(f"              Is `franka_server {franka_ip} ... {state_port}` running?")
                break
            time.sleep(0.1)

        state = self._zmq_client.get_follower_state()
        if state is not None:
            q   = np.round(list(state.joint_positions),  3)
            dq  = np.round(list(state.joint_velocities), 3)
            tau = np.round(list(state.tau_ext),          3)
            print("[FrankaReal] ✓ Follower state received — ZMQ communication OK")
            print(f"             q   (rad): {q}")
            print(f"             dq  (r/s): {dq}")
            print(f"             tau (Nm):  {tau}")
        else:
            print("[FrankaReal] ✗ No follower state received — franka_server may not be running")

    def get_leader_arm_external_joint_torque(self):
        """Returns the external joint torques measured by the Franka arm."""
        return self._zmq_client.get_follower_tau_ext()

    def _match_start_pos(self):
        """
        Waits for the leader arm to be physically aligned with the Franka home position
        (using the calibrated offsets saved by `pixi run calibrate-real`), then
        pre-seeds franka_server's EMA filter with the robot's actual joint positions
        for 500 ms to guarantee a smooth start without a cartesian_reflex.

        Move your leader arm until the per-joint-norm error drops below 0.8 rad (~46°).
        """
        target = self.initial_match_joint_pos[:self.num_arm_joints]

        print("\n[FrankaReal] ── Step: Match Start Position ──────────────────────────────")
        print(f"             Target (rad): {np.round(target, 3)}")
        print(f"             Target (deg): {np.round(np.degrees(target), 1)}")
        print("             Move the leader arm until the norm error drops below 0.8 rad\n")

        curr_pos, _, _, _ = self.get_leader_joint_states()
        while np.linalg.norm(curr_pos - target) > 0.9:
            per_joint_deg = np.round(np.degrees(curr_pos - target), 1)
            total_err = np.linalg.norm(curr_pos - target)
            print(f"  leader q (deg): {np.round(np.degrees(curr_pos), 1)}")
            print(f"  error   (deg):  {per_joint_deg}  |  norm: {total_err:.3f} rad  (need < 0.8)")
            curr_pos, _, _, _ = self.get_leader_joint_states()
            time.sleep(0.5)

        print("[FrankaReal] ✓ Start position matched.\n")

        # Pre-seed franka_server's EMA filter with the robot's actual position for 500 ms
        # so the first torque command has zero error and no cartesian_reflex fires.
        follower_state = self._zmq_client.get_follower_state()
        if follower_state is None:
            print("[FrankaReal] ✗ No follower state for pre-seeding — skipping warm-up.")
            return

        franka_q = np.array(follower_state.joint_positions)
        print(f"[FrankaReal] Pre-seeding franka_server EMA filter for 500 ms")
        print(f"             Franka q: {np.round(franka_q, 3)}")
        print(f"             Leader q: {np.round(curr_pos, 3)}")
        t_end = time.time() + 0.5
        while time.time() < t_end:
            self._zmq_client.send_command(franka_q)
            time.sleep(0.001)
        print("[FrankaReal] ✓ Warm-up complete. Starting teleoperation.\n")

    def update_communication(self, leader_arm_pos, leader_gripper_pos):
        """Sends leader joint positions to Franka and publishes full leader state."""
        # ── Disconnect detection ──────────────────────────────────────────────
        if not self._zmq_client.is_connected(timeout=_DISCONNECT_TIMEOUT_S):
            print(
                f"\n[FrankaReal] ✗ No FollowerState received for >{_DISCONNECT_TIMEOUT_S:.1f}s "
                f"— franka_server appears to have stopped. Shutting down."
            )
            self._running = False
            return

        if self._first_cmd:
            print(f"[FrankaReal] ✓ Teleoperation loop running at {1/self.dt:.0f} Hz")
            print(f"             Sending leader q → franka_server")
            print(f"             First cmd (rad): {np.round(leader_arm_pos, 3)}")
            print(f"             torque_feedback_scale: {self.torque_feedback_scale:.3f}")
            self._first_cmd = False

        # ── Periodic torque print ─────────────────────────────────────────────
        now = time.monotonic()
        if now - self._last_torque_print >= _TORQUE_PRINT_INTERVAL_S:
            tau = np.round(self.leader_arm_tau, 3)
            logger.debug(f"[FrankaReal] applied τ (Nm): {tau}")
            self._last_torque_print = now

        # 1. Send joint position command to Franka
        self._zmq_client.send_command(leader_arm_pos)

        # 2. Edge-triggered OPEN/CLOSE for franka_gripper_server.
        #    leader_gripper_pos is already offset-corrected by get_leader_joint_states():
        #      gripper_pos = (raw_pos - joint_offsets[-1]) * joint_signs[-1]
        #    So the neutral/open position is always 0.0 in this frame.
        #
        #    Fire OPEN  only if: last action was CLOSE
        #                    and current_pos > +threshold
        #                    (operator has released the trigger past neutral)
        #    Fire CLOSE only if: last action was OPEN
        #                    and current_pos < -threshold
        #                    (operator has squeezed the trigger past neutral)
        #    Otherwise: do nothing.
        gripper_zero = 0.0  # neutral in the offset-corrected frame

        # Dead-band on each side of neutral: 15 deg in radians
        _GRIPPER_THRESHOLD = np.deg2rad(15.0)  # 0.262 rad

        if not hasattr(self, "_last_gripper_action"):
            self._last_gripper_action = None  # None = no command sent yet

        current_pos = float(leader_gripper_pos)
        last = self._last_gripper_action

        fire_open  = (last != "open"  and (current_pos - gripper_zero) >  _GRIPPER_THRESHOLD)
        fire_close = (last != "close" and (gripper_zero - current_pos) >  _GRIPPER_THRESHOLD)

        gripper_action_code = 0  # 0=none, 1=OPEN fired, 2=CLOSE fired
        if fire_open or fire_close:
            import threading
            want_open = fire_open
            action_str = "OPEN" if want_open else "CLOSE"
            delta = current_pos - gripper_zero
            def _send():
                self._zmq_client.send_gripper_action(open=want_open)
            threading.Thread(target=_send, daemon=True).start()
            self._last_gripper_action = "open" if want_open else "close"
            gripper_action_code = 1 if want_open else 2
            logger.info(
                f"[Gripper] {action_str} triggered "
                f"(pos={current_pos:.3f}, zero={gripper_zero:.3f}, "
                f"delta={delta:+.3f}, threshold=±{_GRIPPER_THRESHOLD:.3f})"
            )

        # 3. Publish aligned TeleopFrame for data collection (port 5560)
        #    One timestamp covers q_cmd, leader state, forwarded follower state,
        #    and the gripper edge event — no offline alignment needed.
        q, dq, _, _ = self.get_leader_joint_states()
        follower_state = self._zmq_client.get_follower_state()
        self._zmq_client.send_teleop_frame(
            q_cmd=leader_arm_pos,
            q_leader=q,
            dq_leader=dq,
            tau_leader=self.leader_arm_tau,
            follower_state=follower_state,
            gripper_action=gripper_action_code,
        )

        # 4. Also publish LeaderState on port 5557 (legacy / other subscribers)
        self._zmq_client.send_leader_state(q, dq, self.leader_arm_tau)

    def set_leader_joint_torque(self, torque_arm, torque_gripper):
        """Override to scale feedback torque and capture values for logging.
        Gripper torque is forced to zero — the gripper servo is read-only for
        triggering OPEN/CLOSE; applying torque to it would move the servo away
        from the calibrated neutral and cause false threshold crossings."""
        scaled_arm = torque_arm * self.torque_feedback_scale
        self.leader_arm_tau = scaled_arm
        super().set_leader_joint_torque(scaled_arm, 0.0)

    def friction_compensation(self, arm_joint_vel):
        """Disabled: friction compensation is not needed for real Franka."""
        return np.zeros(self.num_arm_joints)

    def get_leader_gripper_feedback(self):
        """No gripper feedback from Franka for now."""
        return 0.0

    def gripper_feedback(self, leader_gripper_pos, leader_gripper_vel, gripper_feedback):
        return 0.0

    def shut_down(self):
        super().shut_down()
        if hasattr(self, "_zmq_client"):
            self._zmq_client.stop()
            logger.info("[FrankaReal] ZMQ client stopped.")
