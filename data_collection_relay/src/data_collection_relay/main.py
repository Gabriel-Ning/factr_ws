"""
main.py — CLI entry point for data_collection_relay.

Installed as the `collect-data` console script via pyproject.toml.

Usage
-----
    # via pixi task
    pixi run collect-data -- -n 5 -d 20 -o ./runs

    # directly
    python -m data_collection_relay.main --relay-ip 127.0.0.1 -n 5 -d 20 -o ./runs
"""

from __future__ import annotations

import argparse
import logging
import sys
import time
from pathlib import Path

from data_collection_relay.collector import FrankaDataCollector


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        prog="collect-data",
        description="Record teleoperation episodes from the TeleopFrame relay (port 5560).",
    )
    p.add_argument(
        "--relay-ip", default="127.0.0.1",
        help="IP of the TeleopFrame PUB socket (default: 127.0.0.1)",
    )
    p.add_argument(
        "--relay-port", type=int, default=5560,
        help="Port of the TeleopFrame PUB socket (default: 5560)",
    )
    p.add_argument(
        "-n", "--num-episodes", type=int, default=1,
        help="Number of episodes to record (default: 1)",
    )
    p.add_argument(
        "-d", "--duration", type=float, default=10.0,
        help="Duration of each episode in seconds (default: 10)",
    )
    p.add_argument(
        "-o", "--output-dir", default="./runs",
        help="Directory to save episodes (default: ./runs)",
    )
    p.add_argument("-v", "--verbose", action="store_true")
    return p.parse_args()


def main() -> None:
    args = _parse_args()
    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s  %(levelname)-7s  %(message)s",
    )

    collector = FrankaDataCollector(
        relay_ip=args.relay_ip,
        relay_port=args.relay_port,
    )

    print(f"[Collector] Connecting to tcp://{args.relay_ip}:{args.relay_port} …")
    if not collector.connect(timeout=5.0):
        print("[Collector] ✗ Could not connect. Is factr_teleop running?")
        sys.exit(1)
    print("[Collector] ✓ Connected.\n")

    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    for ep_idx in range(args.num_episodes):
        ep_path = out_dir / f"ep_{ep_idx:04d}.npz"

        # 3-second count-down so the operator can prepare
        for countdown in range(3, 0, -1):
            print(
                f"  Episode {ep_idx + 1}/{args.num_episodes} starts in {countdown}s …",
                end="\r",
            )
            time.sleep(1.0)
        print()

        print(
            f"  ▶ Recording episode {ep_idx + 1}/{args.num_episodes} "
            f"for {args.duration:.1f}s …"
        )
        collector.start_episode()
        time.sleep(args.duration)
        episode = collector.stop_episode()

        if episode is None:
            print("  ✗ No data received — skipping.")
            continue

        rate = episode.n_frames / max(episode.duration_s, 1e-3)
        print(
            f"  ■ Stopped:  {episode.n_frames} frames  "
            f"| {episode.duration_s:.2f}s  "
            f"| {rate:.1f} Hz"
        )
        n_open  = int((episode.gripper_action == 1).sum())
        n_close = int((episode.gripper_action == 2).sum())
        print(f"  Gripper events: {n_open} OPEN, {n_close} CLOSE")

        FrankaDataCollector.save_episode(episode, ep_path)
        print(f"  ✓ Saved → {ep_path}\n")

    collector.disconnect()
    print("[Collector] Done.")


if __name__ == "__main__":
    main()
