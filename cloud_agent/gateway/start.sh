#!/usr/bin/env bash
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
source /opt/ros/humble/setup.bash
source "$root/ros2_ws/install/setup.bash"
cd "$root"
exec "${SENSE_AGENT_PYTHON:-$HOME/.local/share/sense-agent/venv/bin/python}" -m uvicorn \
  cloud_agent.gateway.api:create_app --factory --host "${SENSE_AGENT_BIND:-127.0.0.1}" \
  --port "${SENSE_AGENT_PORT:-8765}" --no-access-log --no-proxy-headers \
  --ws none --limit-concurrency 40 --timeout-keep-alive 4 --timeout-graceful-shutdown 15

