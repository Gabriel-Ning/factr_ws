#!/usr/bin/env python3
import subprocess
import os
import sys


def generate_proto():
    # Paths relative to the script
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.dirname(os.path.dirname(os.path.dirname(script_dir)))

    franka_server_proto_dir = os.path.join(project_root, "franka_server", "proto")
    output_dir = os.path.join(script_dir, "proto")
    proto_file = os.path.join(franka_server_proto_dir, "teleop.proto")

    if not os.path.exists(output_dir):
        os.makedirs(output_dir)

    # Note: Using grpc_tools.protoc as it's a common dependency for uv sync
    cmd = [
        sys.executable,
        "-m",
        "grpc_tools.protoc",
        f"-I{franka_server_proto_dir}",
        f"--python_out={output_dir}",
        proto_file,
    ]

    print(f"Executing: {' '.join(cmd)}")
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0:
        print(f"Error generating proto: {result.stderr}")
        sys.exit(1)
    print("Successfully generated proto bindings.")


if __name__ == "__main__":
    generate_proto()
