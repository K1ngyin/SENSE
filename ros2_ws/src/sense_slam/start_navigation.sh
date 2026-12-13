#!/usr/bin/env bash
# Start live RTAB-Map localization and Nav2 with a saved SENSE map.
set -eo pipefail
SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
WS_DIR=$(cd -- "$SCRIPT_DIR/../.." && pwd)
ROOT=$(dirname "$WS_DIR")

DEFAULT_MAP="$ROOT/save/maps/20261208_161914_982054"
usage() {
    cat <<EOF
用法
  ./start_navigation.sh                         使用默认地图启动实车导航
  ./start_navigation.sh MAP_DIR                 指定含单个 .db 的建图目录
  ./start_navigation.sh MAP.db [camera_z:=...]  指定 RTAB-Map 数据库及安装参数
默认地图目录 $DEFAULT_MAP
设置 NO_RVIZ=1 可不打开 RViz，SKIP_BUILD=1 可跳过构建。
EOF
}
fail() { echo "$*" >&2; exit 1; }
case "${1:-}" in
    -h|--help) usage; exit 0 ;;
    live) shift ;;  # Keep the previous live MAP.db syntax working.
esac
map_path="$DEFAULT_MAP"
if (( $# )) && [[ $1 != *:=* ]]; then
    map_path=$1
    shift
fi
if [[ -d "$map_path" ]]; then
    shopt -s nullglob
    maps=("$map_path"/*.db)
    shopt -u nullglob
    (( ${#maps[@]} == 1 )) || fail "目录 $map_path 中应有一个 .db 文件，请指定具体地图文件。"
    map_path=${maps[0]}
fi
[[ "$map_path" == *.db && -f "$map_path" && -s "$map_path" && -r "$map_path" ]] ||
    fail "请指定可读的 RTAB-Map 地图文件（.db）或建图目录，当前路径 $map_path"
db=$(realpath -- "$map_path")
for arg in "$@"; do
    case "$arg" in
        camera_x:=*|camera_y:=*|camera_z:=*|camera_roll:=*|camera_pitch:=*|camera_yaw:=*|port:=*|visual_odometry:=*|camera_params_file:=*) ;;
        *) fail "不支持的启动参数 $arg" ;;
    esac
done

echo "实车导航，使用地图 $db"
echo "请先停止探索、建图和遥控节点，确认现场安全。"
if [[ ${NO_RVIZ:-0} != 1 && -z ${DISPLAY:-} && -z ${WAYLAND_DISPLAY:-} ]]; then
    # SSH on this board has no DISPLAY. Use the user's running VNC desktop if present.
    if pgrep -u "$UID" -x Xtigervnc >/dev/null && \
       xdpyinfo -display :1 2>/dev/null | grep 'VNC-EXTENSION' >/dev/null; then
        export DISPLAY=:1
        echo "在 VNC 桌面 :1 打开 RViz。"
    else
        fail "请在图形桌面终端运行，或设置 NO_RVIZ=1。"
    fi
fi
cd "$WS_DIR"
source /opt/ros/humble/setup.bash
if [[ ${SKIP_BUILD:-0} != 1 ]]; then
    colcon build --packages-up-to sense_slam
fi
source "$WS_DIR/install/setup.bash"

rviz=true
if [[ ${NO_RVIZ:-0} == 1 ]]; then rviz=false; fi
echo "等待 Navigation ready，核对车位后用 Nav2 Goal 拖出目标和朝向。按 Ctrl+C 退出。"
exec ros2 launch sense_slam sense_slam.launch.py navigation:=true \
    localization:=true database_path:="$db" nav_rviz:="$rviz" "$@"
