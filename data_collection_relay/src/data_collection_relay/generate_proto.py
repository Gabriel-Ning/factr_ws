"""
generate_proto.py

Generates Python protobuf bindings for data_collection_relay.

Run from the data_collection_relay/ directory:
    python src/data_collection_relay/generate_proto.py

Or via pixi task:
    pixi run gen-proto-relay

Output: src/data_collection_relay/proto/teleop_pb2.py
"""

import subprocess
import sys
from pathlib import Path

# Paths relative to this file
_HERE       = Path(__file__).resolve().parent          # src/data_collection_relay/
_PKG_ROOT   = _HERE.parent.parent                      # data_collection_relay/
_PROTO_SRC  = _PKG_ROOT / "proto"                      # data_collection_relay/proto/
_PROTO_OUT  = _HERE / "proto"                          # src/data_collection_relay/proto/

_PROTO_OUT.mkdir(parents=True, exist_ok=True)

proto_file = _PROTO_SRC / "teleop.proto"
if not proto_file.exists():
    print(f"[gen-proto] ERROR: {proto_file} not found", file=sys.stderr)
    sys.exit(1)

cmd = [
    sys.executable, "-m", "grpc_tools.protoc",
    f"-I{_PROTO_SRC}",
    f"--python_out={_PROTO_OUT}",
    str(proto_file),
]
print(f"[gen-proto] Executing: {' '.join(cmd)}")
result = subprocess.run(cmd)

if result.returncode == 0:
    print(f"[gen-proto] Successfully generated → {_PROTO_OUT}/teleop_pb2.py")
else:
    print("[gen-proto] ERROR: protoc exited with non-zero status", file=sys.stderr)
    sys.exit(result.returncode)
