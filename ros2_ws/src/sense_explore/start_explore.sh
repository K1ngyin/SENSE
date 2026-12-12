#!/usr/bin/env bash
set -eo pipefail
SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
WS_DIR=$(cd -- "$SCRIPT_DIR/../.." && pwd)
cd "$WS_DIR"
source /opt/ros/humble/setup.bash
echo "正在构建 sense_explore 及其依赖…"
colcon build --packages-up-to sense_explore
source "$WS_DIR/install/setup.bash"

slam_pid= explore_pid= rviz_pid= map_pid=
stop_group() {
    local pid=$1
    [[ -n "$pid" ]] || return 0
    kill -INT -- "-$pid" 2>/dev/null || true
    for ((i=0; i<150; i++)); do
        kill -0 -- "-$pid" 2>/dev/null || break
        sleep 0.1
    done
    if kill -0 -- "-$pid" 2>/dev/null; then
        echo "进程 $pid 未及时退出，发送 TERM。" >&2
        kill -TERM -- "-$pid" 2>/dev/null || true
        for ((i=0; i<30; i++)); do
            kill -0 -- "-$pid" 2>/dev/null || break
            sleep 0.1
        done
        kill -KILL -- "-$pid" 2>/dev/null || true
    fi
    wait "$pid" 2>/dev/null || true
}
cleanup() {
    trap - INT TERM HUP EXIT
    echo; echo "正在关闭探索、RViz 和 SLAM…"
    stop_group "$map_pid"
    stop_group "$explore_pid"
    stop_group "$rviz_pid"
    stop_group "$slam_pid"
}
trap cleanup EXIT
trap 'exec >/dev/null 2>&1; exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM
command -v setsid >/dev/null || { echo "需要安装 util-linux（setsid）。" >&2; exit 1; }
setsid rviz2 -d "$(ros2 pkg prefix sense_explore)/share/sense_explore/rviz/sense_explore.rviz" &
rviz_pid=$!
setsid ros2 launch sense_slam sense_slam.launch.py semantic_map:=true &
slam_pid=$!
echo "等待 /map 的第一条消息…"
setsid ros2 topic echo --once /map nav_msgs/msg/OccupancyGrid >/dev/null &
map_pid=$!
while kill -0 "$map_pid" 2>/dev/null; do
    if ! kill -0 "$slam_pid" 2>/dev/null || ! kill -0 "$rviz_pid" 2>/dev/null; then
        echo "SLAM 或 RViz 已退出，停止启动。" >&2
        exit 1
    fi
    sleep 1
done
if ! wait "$map_pid"; then
    map_pid=
    echo "等待地图失败。" >&2
    exit 1
fi
map_pid=
setsid ros2 run sense_explore explore --ros-args -p move:=true -p speed:=0.09 &
explore_pid=$!
echo "已启动实车探索（move:=true，speed:=0.09）；按 Ctrl+C 关闭全部进程。"
while kill -0 "$slam_pid" 2>/dev/null && kill -0 "$explore_pid" 2>/dev/null && kill -0 "$rviz_pid" 2>/dev/null; do
    sleep 1
done
echo "有进程退出，正在关闭其余进程。" >&2
exit 1
