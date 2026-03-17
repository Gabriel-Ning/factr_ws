"""
zmq_follower_client.py

Handles ZMQ communication between FACTR Leader and Franka Follower.
Implements the "PUB bind, SUB connect" pattern.

Channels:
1. LeaderCommand (PUB bind): Desired joint positions for Franka.
2. LeaderState (PUB bind): Full leader state for recording.
3. FollowerState (SUB connect): Feedback from Franka (tau_ext, q, dq, pose).
"""

import threading
import time
import logging
import numpy as np
import zmq

# Protobuf generated from teleop.proto
from factr_teleop.proto import teleop_pb2

logger = logging.getLogger(__name__)


class ZMQFollowerClient:
    def __init__(
        self,
        factr_ip="*",
        franka_ip="172.16.0.1",
        cmd_port=5555,
        state_port=5556,
        log_port=5557,
        gripper_port=5558,
    ):
        self._ctx = zmq.Context()

        # 1. leader_cmd_pub (PUB bind)
        self._cmd_pub = self._ctx.socket(zmq.PUB)
        self._cmd_pub.setsockopt(zmq.CONFLATE, 1)
        cmd_addr = f"tcp://{factr_ip}:{cmd_port}"
        self._cmd_pub.bind(cmd_addr)
        logger.info(f"[ZMQ] LeaderCommand PUB bound to {cmd_addr}")

        # 2. leader_state_pub (PUB bind) - for recording
        self._state_pub = self._ctx.socket(zmq.PUB)
        self._state_pub.setsockopt(zmq.CONFLATE, 1)
        log_addr = f"tcp://{factr_ip}:{log_port}"
        self._state_pub.bind(log_addr)
        logger.info(f"[ZMQ] LeaderState PUB bound to {log_addr}")

        # 3. gripper_cmd_pub (PUB bind) -> franka_gripper_server SUB
        self._gripper_pub = self._ctx.socket(zmq.PUB)
        self._gripper_pub.setsockopt(zmq.CONFLATE, 1)
        gripper_addr = f"tcp://{factr_ip}:{gripper_port}"
        self._gripper_pub.bind(gripper_addr)
        logger.info(f"[ZMQ] GripperCommand PUB bound to {gripper_addr}")

        # 4. follower_state_sub (SUB connect)
        self._follower_sub = self._ctx.socket(zmq.SUB)
        self._follower_sub.setsockopt(zmq.CONFLATE, 1)
        follower_addr = f"tcp://{franka_ip}:{state_port}"
        self._follower_sub.connect(follower_addr)
        self._follower_sub.setsockopt(zmq.SUBSCRIBE, b"")
        logger.info(f"[ZMQ] FollowerState SUB connected to {follower_addr}")

        # Shared data
        self._lock = threading.Lock()
        self._latest_follower_state = None
        self._last_recv_time = None   # wall-clock time of last received message

        self._running = True
        self._sub_thread = threading.Thread(target=self._receive_loop, daemon=True)
        self._sub_thread.start()

    def _receive_loop(self):
        while self._running:
            try:
                msg = self._follower_sub.recv(flags=zmq.NOBLOCK)
                proto_state = teleop_pb2.FollowerState()
                if proto_state.ParseFromString(msg):
                    with self._lock:
                        self._latest_follower_state = proto_state
                        self._last_recv_time = time.monotonic()
            except zmq.Again:
                time.sleep(0.001)
            except Exception as e:
                logger.error(f"[ZMQ] Sub error: {e}")

    def send_command(self, q_target):
        proto_cmd = teleop_pb2.LeaderCommand()
        proto_cmd.joint_positions.extend(q_target)
        proto_cmd.timestamp_us = int(time.time() * 1e6)
        try:
            self._cmd_pub.send(proto_cmd.SerializeToString(), flags=zmq.NOBLOCK)
        except Exception as e:
            logger.error(f"[ZMQ] Cmd send error: {e}")

    def send_leader_state(self, q, dq, tau):
        proto_state = teleop_pb2.LeaderState()
        proto_state.joint_positions.extend(q)
        proto_state.joint_velocities.extend(dq)
        proto_state.joint_torques.extend(tau)
        proto_state.timestamp_us = int(time.time() * 1e6)
        try:
            self._state_pub.send(proto_state.SerializeToString(), flags=zmq.NOBLOCK)
        except Exception as e:
            logger.error(f"[ZMQ] LeaderState send error: {e}")

    def send_gripper_command(self, width: float, speed: float = 0.05, force: float = 10.0):
        """Send a GripperCommand to franka_gripper_server.

        Args:
            width: Target opening width [m], clamped to [0.0, 0.08].
            speed: Max motion speed [m/s] (default 0.05).
            force: Max grasping force [N] (default 10.0).
        """
        proto_cmd = teleop_pb2.GripperCommand()
        proto_cmd.width = float(np.clip(width, 0.0, 0.08))
        proto_cmd.speed = float(speed)
        proto_cmd.force = float(force)
        proto_cmd.timestamp_us = int(time.time() * 1e6)
        try:
            self._gripper_pub.send(proto_cmd.SerializeToString(), flags=zmq.NOBLOCK)
        except Exception as e:
            logger.error(f"[ZMQ] GripperCommand send error: {e}")

    def get_follower_tau_ext(self):
        with self._lock:
            if self._latest_follower_state is None:
                return np.zeros(7)
            return np.array(self._latest_follower_state.tau_ext)

    def get_follower_state(self):
        with self._lock:
            return self._latest_follower_state

    def is_connected(self, timeout: float = 1.0) -> bool:
        """Returns True if a FollowerState message was received within `timeout` seconds."""
        with self._lock:
            if self._last_recv_time is None:
                return False
            return (time.monotonic() - self._last_recv_time) < timeout

    def stop(self):
        self._running = False
        self._sub_thread.join()
        self._cmd_pub.close()
        self._state_pub.close()
        self._gripper_pub.close()
        self._follower_sub.close()
        self._ctx.term()
