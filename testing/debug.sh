#!/usr/bin/env bash
# Sends one command to the debug socket of a running debug build (cargo run) and prints the answer.
# Example: testing/debug.sh video
set -euo pipefail
sock="${XDG_RUNTIME_DIR:-/tmp}/oxide-gcs-debug.sock"
python3 -I -c '
import socket, sys
s = socket.socket(socket.AF_UNIX)
s.connect(sys.argv[1])
s.sendall((" ".join(sys.argv[2:]) or "help").encode() + b"\n")
s.shutdown(socket.SHUT_WR)
print(s.makefile().read(), end="")
' "$sock" "$@"
