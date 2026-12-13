#!/usr/bin/env bash
# Keep only the web gateway attached to this terminal.
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
runtime="${XDG_RUNTIME_DIR:-/run/user/$UID}"
[[ -O "$runtime" && -S "$runtime/bus" ]] || {
    printf '找不到当前用户的 systemd 会话。请检查账号登录状态。\n' >&2
    exit 1
}
export XDG_RUNTIME_DIR="$runtime"
export DBUS_SESSION_BUS_ADDRESS="unix:path=$runtime/bus"

case "${1:-start}" in
    -h|--help|help)
        printf '%s\n' '用法' '  ./start_all.sh        前台启动网页网关' \
          '  ./start_all.sh status 查看网关状态' \
          '  ./start_all.sh logs   实时查看网页操作、ROS 构建和运行日志' \
          '  ./start_all.sh stop   停止网页网关和当前会话'
        exit 0 ;;
    status) systemctl --user status --no-pager sense-agent.service; exit ;;
    logs) exec journalctl --user -u sense-agent.service --follow --lines=50 --output=cat --no-pager ;;
    stop) systemctl --user stop sense-agent.service; exit ;;
    start) ;;
    *) printf '%s\n' '参数无效。运行 ./start_all.sh --help 查看用法。' >&2; exit 2 ;;
esac

exec 9>"$XDG_RUNTIME_DIR/sense-board-gateway.lock"
flock -n 9 || { printf '%s\n' '网页网关已由另一个终端启动。' >&2; exit 1; }
gateway_python="$HOME/.local/share/sense-agent/venv/bin/python"
[[ -x $gateway_python ]] || { printf '找不到 Python 环境 %s\n' "$gateway_python" >&2; exit 1; }

sleeper=''
log_reader=''
cleanup() {
    trap - EXIT
    trap '' HUP INT TERM
    if [[ -n "$sleeper" ]]; then kill "$sleeper" 2>/dev/null || true; wait "$sleeper" 2>/dev/null || true; fi
    local stop_status=0
    systemctl --user stop sense-agent.service || stop_status=$?
    if [[ -n "$log_reader" ]]; then kill "$log_reader" 2>/dev/null || true; wait "$log_reader" 2>/dev/null || true; fi
    return "$stop_status"
}
trap cleanup EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

log_start=$(date '+%Y-%m-%d %H:%M:%S.%6N')
systemctl --user start sense-agent.service
printf '网页控制台 http://%s:%s/\n' "${SENSE_AGENT_BIND:-100.84.21.48}" "${SENSE_AGENT_PORT:-8765}"
printf '%s\n' '在网页选择建图与录制、rosbag 回放或重建地图。按 Ctrl+C 或关闭终端退出。'
journalctl --user -u sense-agent.service --since "$log_start" --follow --output=cat --no-pager 9>&- &
log_reader=$!
exec 9>&-
while systemctl --user is-active --quiet sense-agent.service; do
    sleep 2 8>&- &
    sleeper=$!
    wait "$sleeper"
    sleeper=''
done
