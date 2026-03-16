"""
factr_teleop_franka_real.py

Concrete implementation of FACTRTeleop for the real Franka FR3 robot.
Uses ZMQ and Protobuf for communication.

Follows the abstract interface of FACTRTeleop.
"""

import logging
import numpy as np
from factr_teleop.factr_teleop import FACTRTeleop
from factr_teleop.zmq_follower_client import ZMQFollowerClient

logger = logging.getLogger(__name__)


class FACTRTeleopFrankaReal(FACTRTeleop):
    def __init__(self, config_path: str):
        super().__init__(config_path)

        # Additional state for leader logging
        self.leader_arm_tau = np.zeros(7)

    def set_up_communication(self):
        """
        Initializes ZMQ sockets and waits for the first follower state message.
        """
        cfg = self.config.get("franka_real", {})
        franka_ip = cfg.get("franka_ip", "172.16.0.1")
        factr_ip = cfg.get("factr_ip", "*")
        cmd_port = cfg.get("cmd_port", 5555)
        state_port = cfg.get("state_port", 5556)
        log_port = cfg.get("log_port", 5557)

        logger.info(f"[FrankaReal] Connecting to Franka at {franka_ip}...")
        self._zmq_client = ZMQFollowerClient(
            factr_ip=factr_ip,
            franka_ip=franka_ip,
            cmd_port=cmd_port,
            state_port=state_port,
            log_port=log_port,
        )

        # Wait for the first message to ensure connection
        logger.info("[FrankaReal] Waiting for follower state...")
        start_time = time.time()
        while self._zmq_client.get_follower_state() is None:
            if time.time() - start_time > 10.0:
                logger.error(
                    "[FrankaReal] Timeout waiting for Franka server. Check if franka_server is running."
                )
                break
            time.sleep(0.1)
        logger.info("[FrankaReal] Communication initialized.")

    def get_leader_arm_external_joint_torque(self):
        """
        Returns the external joint torques measured by the Franka arm.
        """
        return self._zmq_client.get_follower_tau_ext()

    def update_communication(self, leader_arm_pos, leader_gripper_pos):
        """
        Sends leader joint positions to Franka and publishes full leader state for logging.
        """
        # 1. Send command to Franka
        self._zmq_client.send_command(leader_arm_pos)

        # 2. Publish leader state for recording (if not already published by control loop)
        # Note: self.torque_arm etc are updated in the base control_loop_callback
        # We can get them here or just send positions/velocities
        q, dq, _, _ = self.get_leader_joint_states()
        self._zmq_client.send_leader_state(q, dq, self.leader_arm_tau)

    def set_leader_joint_torque(self, torque_arm, torque_gripper):
        """
        Override to capture the torques being sent to the leader arm for logging.
        """
        self.leader_arm_tau = torque_arm
        super().set_leader_joint_torque(torque_arm, torque_gripper)

    def get_leader_gripper_feedback(self):
        """No specific gripper feedback from Franka for now."""
        return 0.0

    def gripper_feedback(
        self, leader_gripper_pos, leader_gripper_vel, gripper_feedback
    ):
        return 0.0

    def shut_down(self):
        super().shut_down()
        if hasattr(self, "_zmq_client"):
            self._zmq_client.stop()
            logger.info("[FrankaReal] ZMQ client stopped.")


import time  # Needed for the while loop in set_up_communication
