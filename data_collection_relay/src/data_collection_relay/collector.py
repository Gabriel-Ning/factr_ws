"""
collector.py

FrankaDataCollector — subscribes to the TeleopFrame relay (ZMQ PUB, port 5560)
published by factr_teleop_franka_real and records teleoperation episodes.

Each TeleopFrame is one aligned snapshot assembled at ~500 Hz inside
update_communication(), containing:

    cmd_joint_positions       q_cmd[7]   sent to Franka
    leader_joint_positions    q_leader[7] measured
    leader_joint_velocities   dq_leader[7] measured
    leader_joint_torques      tau[7] applied
    follower_joint_positions  q_follower[7] (latest from franka_server)
    follower_joint_velocities dq_follower[7]
    follower_tau_ext          tau_ext[7]
    follower_ee_pose          O_T_EE [16] col-major
    gripper_action            0=none  1=OPEN fired  2=CLOSE fired
    timestamp_us              single wall-clock timestamp

Public API
----------
    collector = FrankaDataCollector(relay_ip="127.0.0.1", relay_port=5560)
    ok = collector.connect(timeout=5.0)

    collector.start_episode()
    time.sleep(10)
    episode = collector.stop_episode()          # → EpisodeData

    FrankaDataCollector.save_episode(episode, "runs/ep_000.npz")
    data = FrankaDataCollector.load_episode("runs/ep_000.npz")  # → dict[str, ndarray]
    collector.disconnect()
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np
import zmq

from data_collection_relay.proto import teleop_pb2

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Internal episode buffer
# ---------------------------------------------------------------------------

@dataclass
class _EpisodeBuffer:
    frames: list = field(default_factory=list)   # list[teleop_pb2.TeleopFrame]


# ---------------------------------------------------------------------------
# Public episode data (packed numpy arrays)
# ---------------------------------------------------------------------------

@dataclass
class EpisodeData:
    """All data from one recorded episode, aligned per control tick (~500 Hz).

    Shape key
    ---------
    N = number of frames (control ticks recorded)
    """
    # Command sent to Franka
    q_cmd:              np.ndarray   # (N, 7)  float64

    # Leader arm
    q_leader:           np.ndarray   # (N, 7)  float64
    dq_leader:          np.ndarray   # (N, 7)  float64
    tau_leader:         np.ndarray   # (N, 7)  float64

    # Follower (Franka) — latest snapshot at the time of the tick
    q_follower:         np.ndarray   # (N, 7)  float64
    dq_follower:        np.ndarray   # (N, 7)  float64
    tau_ext:            np.ndarray   # (N, 7)  float64
    ee_pose:            np.ndarray   # (N, 4, 4) float64  (O_T_EE col-major → row-major 4×4)

    # Gripper edge event
    gripper_action:     np.ndarray   # (N,)    int8   0=none 1=OPEN 2=CLOSE

    # Shared timestamp
    timestamp_us:       np.ndarray   # (N,)    int64  microseconds since epoch

    @property
    def n_frames(self) -> int:
        return len(self.timestamp_us)

    @property
    def duration_s(self) -> float:
        if self.n_frames < 2:
            return 0.0
        return (self.timestamp_us[-1] - self.timestamp_us[0]) * 1e-6


# ---------------------------------------------------------------------------
# Main collector class
# ---------------------------------------------------------------------------

class FrankaDataCollector:
    """Independent ZMQ subscriber for recording teleoperation episodes.

    Subscribes to a single TeleopFrame PUB socket (default port 5560).
    All data in each frame is aligned to one timestamp — no offline sync needed.

    Thread safety
    -------------
    connect / disconnect / start_episode / stop_episode may be called from
    the main thread while the background receive loop runs concurrently.
    """

    def __init__(
        self,
        relay_ip: str = "127.0.0.1",
        relay_port: int = 5560,
    ):
        self._relay_ip = relay_ip
        self._relay_port = relay_port

        self._ctx: Optional[zmq.Context] = None
        self._sub: Optional[zmq.Socket] = None

        self._recv_thread: Optional[threading.Thread] = None
        self._running = False

        # Latest received frame (thread-safe via lock)
        self._lock = threading.Lock()
        self._latest_frame: Optional[teleop_pb2.TeleopFrame] = None
        self._last_recv_time: Optional[float] = None   # monotonic

        # Episode recording state
        self._recording = False
        self._buf: Optional[_EpisodeBuffer] = None

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def connect(self, timeout: float = 5.0) -> bool:
        """Open ZMQ SUB socket and wait for the first TeleopFrame.

        Args:
            timeout: Seconds to wait for the first message. 0 = no wait.

        Returns:
            True if a frame arrived within *timeout* seconds, False otherwise.
        """
        self._ctx = zmq.Context()
        self._sub = self._ctx.socket(zmq.SUB)
        self._sub.setsockopt(zmq.CONFLATE, 0)      # keep every frame — no drop
        self._sub.setsockopt(zmq.RCVTIMEO, 100)    # ms — unblocks recv for clean shutdown
        addr = f"tcp://{self._relay_ip}:{self._relay_port}"
        self._sub.connect(addr)
        self._sub.setsockopt(zmq.SUBSCRIBE, b"")
        logger.info(f"[Collector] SUB connected to {addr}")

        self._running = True
        self._recv_thread = threading.Thread(
            target=self._recv_loop, daemon=True, name="collector-recv"
        )
        self._recv_thread.start()

        if timeout <= 0:
            return True

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with self._lock:
                if self._latest_frame is not None:
                    logger.info("[Collector] First TeleopFrame received — connected.")
                    return True
            time.sleep(0.05)

        logger.warning(
            f"[Collector] No TeleopFrame within {timeout:.1f}s — "
            "is factr_teleop running?"
        )
        return False

    def disconnect(self):
        """Stop the receive thread and close the ZMQ socket."""
        self._running = False
        if self._recv_thread is not None:
            self._recv_thread.join(timeout=2.0)
        if self._sub is not None:
            self._sub.close()
        if self._ctx is not None:
            self._ctx.term()
        logger.info("[Collector] Disconnected.")

    def start_episode(self):
        """Begin buffering incoming frames. Discards any previous buffer."""
        with self._lock:
            self._buf = _EpisodeBuffer()
            self._recording = True
        logger.info("[Collector] Episode started.")

    def stop_episode(self) -> Optional[EpisodeData]:
        """Stop buffering and return the packed EpisodeData.

        Returns None if no frames were recorded.
        """
        with self._lock:
            self._recording = False
            buf = self._buf
            self._buf = None

        if buf is None or not buf.frames:
            logger.warning("[Collector] stop_episode: no frames recorded.")
            return None

        return self._pack(buf)

    def get_data(self) -> dict:
        """Return a snapshot of the latest received frame as a plain dict.

        Useful for real-time monitoring without starting an episode.
        Returns an empty dict if no frame has been received yet.
        """
        with self._lock:
            frame = self._latest_frame
        if frame is None:
            return {}
        return {
            "q_cmd":           list(frame.cmd_joint_positions),
            "q_leader":        list(frame.leader_joint_positions),
            "dq_leader":       list(frame.leader_joint_velocities),
            "tau_leader":      list(frame.leader_joint_torques),
            "q_follower":      list(frame.follower_joint_positions),
            "dq_follower":     list(frame.follower_joint_velocities),
            "tau_ext":         list(frame.follower_tau_ext),
            "ee_pose":         list(frame.follower_ee_pose),
            "gripper_action":  frame.gripper_action,
            "timestamp_us":    frame.timestamp_us,
        }

    def is_connected(self, timeout: float = 1.0) -> bool:
        """True if a TeleopFrame was received within *timeout* seconds."""
        with self._lock:
            if self._last_recv_time is None:
                return False
            return (time.monotonic() - self._last_recv_time) < timeout

    # ------------------------------------------------------------------
    # Static save / load
    # ------------------------------------------------------------------

    @staticmethod
    def save_episode(episode: EpisodeData, path: str | Path):
        """Save an episode to a compressed .npz file.

        Array keys mirror the EpisodeData field names.
        """
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            str(path),
            q_cmd          = episode.q_cmd,
            q_leader       = episode.q_leader,
            dq_leader      = episode.dq_leader,
            tau_leader     = episode.tau_leader,
            q_follower     = episode.q_follower,
            dq_follower    = episode.dq_follower,
            tau_ext        = episode.tau_ext,
            ee_pose        = episode.ee_pose,
            gripper_action = episode.gripper_action,
            timestamp_us   = episode.timestamp_us,
        )
        logger.info(f"[Collector] Saved {episode.n_frames} frames → {path}")

    @staticmethod
    def load_episode(path: str | Path) -> dict[str, np.ndarray]:
        """Load an episode from a .npz file.

        Returns a plain dict of numpy arrays with the same keys as save_episode.
        """
        data = np.load(str(path))
        return {k: data[k] for k in data.files}

    # ------------------------------------------------------------------
    # Internal
    # ------------------------------------------------------------------

    def _recv_loop(self):
        """Background thread: receive TeleopFrame messages and buffer them."""
        while self._running:
            try:
                raw = self._sub.recv()
            except zmq.Again:
                # RCVTIMEO expired — loop back to check self._running
                continue
            except zmq.ZMQError as e:
                if self._running:
                    logger.error(f"[Collector] ZMQ error: {e}")
                break

            frame = teleop_pb2.TeleopFrame()
            if not frame.ParseFromString(raw):
                continue

            with self._lock:
                self._latest_frame = frame
                self._last_recv_time = time.monotonic()
                if self._recording and self._buf is not None:
                    self._buf.frames.append(frame)

    @staticmethod
    def _pack(buf: _EpisodeBuffer) -> EpisodeData:
        """Convert a list of TeleopFrame protos into stacked numpy arrays."""
        frames = buf.frames
        N = len(frames)

        q_cmd          = np.zeros((N, 7), dtype=np.float64)
        q_leader       = np.zeros((N, 7), dtype=np.float64)
        dq_leader      = np.zeros((N, 7), dtype=np.float64)
        tau_leader     = np.zeros((N, 7), dtype=np.float64)
        q_follower     = np.zeros((N, 7), dtype=np.float64)
        dq_follower    = np.zeros((N, 7), dtype=np.float64)
        tau_ext        = np.zeros((N, 7), dtype=np.float64)
        ee_pose        = np.zeros((N, 4, 4), dtype=np.float64)
        gripper_action = np.zeros(N, dtype=np.int8)
        timestamp_us   = np.zeros(N, dtype=np.int64)

        for i, f in enumerate(frames):
            if len(f.cmd_joint_positions) == 7:
                q_cmd[i]      = f.cmd_joint_positions
            if len(f.leader_joint_positions) == 7:
                q_leader[i]   = f.leader_joint_positions
            if len(f.leader_joint_velocities) == 7:
                dq_leader[i]  = f.leader_joint_velocities
            if len(f.leader_joint_torques) == 7:
                tau_leader[i] = f.leader_joint_torques
            if len(f.follower_joint_positions) == 7:
                q_follower[i]  = f.follower_joint_positions
            if len(f.follower_joint_velocities) == 7:
                dq_follower[i] = f.follower_joint_velocities
            if len(f.follower_tau_ext) == 7:
                tau_ext[i]    = f.follower_tau_ext
            if len(f.follower_ee_pose) == 16:
                # col-major (Eigen / Franka convention) → row-major 4×4
                ee_pose[i]    = np.array(f.follower_ee_pose).reshape(4, 4, order="F")
            gripper_action[i] = f.gripper_action
            timestamp_us[i]   = f.timestamp_us

        return EpisodeData(
            q_cmd          = q_cmd,
            q_leader       = q_leader,
            dq_leader      = dq_leader,
            tau_leader     = tau_leader,
            q_follower     = q_follower,
            dq_follower    = dq_follower,
            tau_ext        = tau_ext,
            ee_pose        = ee_pose,
            gripper_action = gripper_action,
            timestamp_us   = timestamp_us,
        )
