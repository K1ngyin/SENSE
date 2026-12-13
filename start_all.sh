#!/usr/bin/env bash
# Run the SENSE services for the lifetime of this terminal.
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
config="$HOME/.config/sense-agent"
env_file="$config/gateway.env"
gateway=sense-agent.service
stack=sense-board-stack.service

usage() {
    cat <<'EOF'
用法
  ./start_all.sh                             按板端默认地图启动，未配置默认地图时进入建图模式
  ./start_all.sh start --mapping             新建地图并启动语义建图
  ./start_all.sh start --navigation MAP.db   加载地图并启动 Nav2
  ./start_all.sh status                      查看两个服务的状态
  ./start_all.sh logs                        跟踪两个服务的日志
  ./start_all.sh stop                        先关闭网关，再关闭 ROS 2 节点
EOF
}

fail() {
    printf '%s\n' "$*" >&2
    exit 1
}

setting() {
    local value
    value=$(sed -n "s/^$1=//p" "$env_file" | tail -n 1)
    case "$value" in
        \"*\") value=${value:1:-1} ;;
        \'*\') value=${value:1:-1} ;;
    esac
    printf '%s' "$value"
}

load_ros() {
    [[ -r /opt/ros/humble/setup.bash && -r "$root/ros2_ws/install/setup.bash" ]] ||
        fail '找不到 ROS 2 Humble 或 SENSE 工作空间的安装目录。'
    source /opt/ros/humble/setup.bash
    source "$root/ros2_ws/install/setup.bash"
}

case "${1:-start}" in
    _ros)
        shift
        load_ros
        export SENSE_PROJECT_ROOT="$root"
        exec ros2 launch "$root/cloud_agent/gateway/board.launch.py" "$@"
        ;;
    -h|--help|help) usage; exit 0 ;;
    start|stop|status|logs) ;;
    *) usage >&2; exit 2 ;;
esac

# Console and su shells may omit the environment set by pam_systemd.
runtime="${XDG_RUNTIME_DIR:-}"
if [[ ! -O "$runtime" || ! -S "$runtime/bus" ]]; then
    runtime="/run/user/$UID"
fi
[[ -O "$runtime" && -S "$runtime/bus" ]] ||
    fail "找不到当前用户 $(id -un) 的 systemd 用户会话（$runtime/bus）。请检查该账号的登录会话。"
export XDG_RUNTIME_DIR="$runtime"
export DBUS_SESSION_BUS_ADDRESS="unix:path=$runtime/bus"

case "${1:-start}" in
    status) exec systemctl --user status --no-pager "$gateway" "$stack" ;;
    logs) exec journalctl --user -u "$gateway" -u "$stack" -f ;;
esac

operation=${1:-start}
if (( $# )); then shift; fi
# Concurrent calls share the same units, including while ROS is still starting.
exec 9>"$XDG_RUNTIME_DIR/sense-board-bringup.lock"
flock 9

stop_services() {
    local result=0
    systemctl --user stop "$gateway" || result=$?
    if [[ $(systemctl --user show -p LoadState --value "$stack") == loaded ]]; then
        systemctl --user stop "$stack" || result=$?
    fi
    return "$result"
}

if [[ $operation == stop ]]; then
    (( $# == 0 )) || fail 'stop 不接受额外参数。'
    stop_services
    printf '%s\n' 'SENSE 网关与脚本启动的 ROS 2 节点已关闭。'
    exit 0
fi

[[ -r $env_file ]] || fail "缺少网关配置 $env_file。"
host=$(setting SENSE_AGENT_BIND)
port=$(setting SENSE_AGENT_PORT)
agent_python=$(setting SENSE_AGENT_PYTHON)
host=${host:-127.0.0.1}
port=${port:-8765}
agent_python=${agent_python:-$HOME/.local/share/sense-agent/venv/bin/python}
[[ -x $agent_python ]] || fail "找不到 Agent Python 环境 $agent_python。"
case "$host" in
    *:*) url="http://[$host]:$port" ;;
    *) url="http://$host:$port" ;;
esac

navigation=false
database=''
case "${1:-}" in
    '')
        [[ $# == 0 ]] || fail '请指定有效的启动方式。'
        if [[ -s "$config/navigation-map" ]]; then
            database=$(< "$config/navigation-map")
            navigation=true
        fi
        ;;
    --mapping)
        [[ $# == 1 ]] || fail '--mapping 不接受地图路径。'
        ;;
    --navigation)
        [[ $# == 2 ]] || fail '--navigation 需要一个 RTAB-Map .db 路径。'
        database=$2
        navigation=true
        ;;
    *) usage >&2; exit 2 ;;
esac

if [[ $navigation == true ]]; then
    [[ $database == *.db && -f $database && -s $database && -r $database ]] ||
        fail "无法读取 RTAB-Map 地图 $database"
    database=$(realpath -- "$database")
fi

exec 8>"$XDG_RUNTIME_DIR/sense-board-foreground.lock"
flock -n 8 || fail 'SENSE 已由另一个终端启动。'
if systemctl --user is-active --quiet "$stack"; then
    fail 'ROS 2 栈仍在运行。请先执行 ./start_all.sh stop。'
fi

sleeper=''
cleanup() {
    trap - EXIT
    trap '' HUP INT TERM
    if [[ -n "$sleeper" ]]; then
        kill "$sleeper" 2>/dev/null || true
        wait "$sleeper" 2>/dev/null || true
    fi
    stop_services
}
trap cleanup EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

systemctl --user start "$gateway"
for ((attempt=0; attempt<20; attempt++)); do
    if curl --noproxy '*' --fail --silent --max-time 2 "$url/health" >/dev/null; then
        break
    fi
    sleep 1
done
(( attempt < 20 )) || fail '网关健康检查失败。请运行 ./start_all.sh logs 查看日志。'
printf '网页控制台 %s/\n' "$url"

# Match the gateway's ROS discovery settings without loading its API key.
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY
ROS_DOMAIN_ID=$(setting ROS_DOMAIN_ID)
ROS_LOCALHOST_ONLY=$(setting ROS_LOCALHOST_ONLY)
ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}
rmw=$(setting RMW_IMPLEMENTATION)
launch_env=(--setenv="ROS_DOMAIN_ID=$ROS_DOMAIN_ID" --setenv="ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY")
if [[ -n "$rmw" ]]; then
    export RMW_IMPLEMENTATION="$rmw"
    launch_env+=(--setenv="RMW_IMPLEMENTATION=$rmw")
fi

load_ros
list_nodes() {
    timeout 8 ros2 node list --no-daemon --spin-time 1
}

existing=$(list_nodes) || fail 'ROS 2 节点发现失败。'
if grep -Eq '^/(astra_camera_node|chassis_driver|rtabmap|semantic_map|sense_explore|navigation_guard|bt_navigator)$' <<<"$existing"; then
    fail '已有 SLAM、底盘、导航或探索节点，请先关闭原启动程序。'
fi

launch_args=("with_navigation:=$navigation" "agent_python:=$agent_python")
if [[ $navigation == true ]]; then
    printf '启动视觉定位、语义地图、探索 Action 和 Nav2，地图 %s\n' "$database"
    launch_args+=("saved_database:=$database")
else
    printf '%s\n' '启动实时建图、语义地图和探索 Action。'
fi
systemd-run --user --unit="$stack" --collect --property=Type=exec \
    --property=KillMode=mixed --property=KillSignal=SIGINT --property=TimeoutStopSec=45s \
    --working-directory="$root" "${launch_env[@]}" \
    "$root/start_all.sh" _ros "${launch_args[@]}" 8>&- 9>&-

expected=(/chassis_driver /astra_camera_node /rtabmap /semantic_map /sense_explore)
if [[ $navigation == true ]]; then
    expected+=(/navigation_guard /bt_navigator /controller_server /planner_server)
fi
if ! python3 "$root/cloud_agent/gateway/wait_for_board.py" "$stack" "${expected[@]}"; then
    fail 'ROS 2 栈未能启动。请运行 ./start_all.sh logs 查看原因。'
fi
printf '%s\n' 'ROS 2 节点已启动。网页会在数据收到后显示实时地图和动作状态。'
if [[ $navigation == true ]]; then
    printf '%s\n' 'Nav2 等待相机匹配已保存地图。'
fi

printf '%s\n' '保持此终端打开；按 Ctrl+C 或关闭终端会停止 SENSE。'
exec 9>&-
while systemctl --user is-active --quiet "$gateway" &&
      systemctl --user is-active --quiet "$stack"; do
    sleep 2 8>&- &
    sleeper=$!
    wait "$sleeper"
    sleeper=''
done
