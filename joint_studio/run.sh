#!/usr/bin/env bash
set -euo pipefail

STUDIO_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO_ROOT=$(cd -- "$STUDIO_DIR/.." && pwd)
source "$REPO_ROOT/minione_sdk/scripts/environment.sh"

mode="sim"
config="$REPO_ROOT/minione_sdk/config/minione.yaml"
rviz="auto"
max_vel="0.25"
kp="15.0"
kd="1.0"
max_effort="10.0"
port="8765"
domain=""

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)
            cat <<'HELP'
用法: ./joint_studio/run.sh [--mode sim|real] [--config YAML] [--rviz | --no-rviz]
                            [--max-vel 0.25] [--kp 15.0] [--kd 1.0] [--max-effort 10.0]
                            [--port 8765] [--domain ID]
说明:
  --mode sim   内置 21 轴 PD 动力学仿真 + RViz 2 3D 拖拽 + Web 滑块/数值控制面板（默认）
  --mode real  连接实机 minione_node (allow_effort:=true)，启动时默认禁用力矩输出，
               需在 Web 界面点击“使能 PD 输出”才下发力矩（受 YAML max_effort_nm 双重限幅）
  --max-vel    线性插值最大角速度 (rad/s)，默认 0.25，硬上限 1.0
  --port       Web 控制面板端口，默认 8765（浏览器访问 http://127.0.0.1:8765）
HELP
            exit 0 ;;
        --mode) mode=${2:?missing mode}; shift 2 ;;
        --config) config=${2:?missing config}; shift 2 ;;
        --rviz) rviz="true"; shift ;;
        --no-rviz) rviz="false"; shift ;;
        --max-vel) max_vel=${2:?missing max-vel}; shift 2 ;;
        --kp) kp=${2:?missing kp}; shift 2 ;;
        --kd) kd=${2:?missing kd}; shift 2 ;;
        --max-effort) max_effort=${2:?missing max-effort}; shift 2 ;;
        --port) port=${2:?missing port}; shift 2 ;;
        --domain) domain=${2:?missing domain}; shift 2 ;;
        *) echo "joint_studio: 未知参数 $1（使用 --help 查看用法）" >&2; exit 2 ;;
    esac
done

[[ "$mode" == "sim" || "$mode" == "real" ]] || { echo "joint_studio: --mode 必须是 sim 或 real" >&2; exit 2; }
[[ -f "$config" ]] || { echo "joint_studio: 配置文件不存在: $config" >&2; exit 1; }
config=$(realpath -- "$config")

if [[ "$rviz" == "auto" ]]; then
    if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
        rviz="true"
    else
        echo "joint_studio: 未检测到图形桌面，跳过 RViz（仍可通过 http://127.0.0.1:$port 控制）" >&2
        rviz="false"
    fi
fi

minione_workspace_env

if [[ -n "$domain" ]]; then
    export ROS_DOMAIN_ID="$domain"
elif [[ "$mode" == "sim" ]]; then
    export ROS_LOCALHOST_ONLY=1
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-112}"
fi

real_hw="false"
if [[ "$mode" == "real" ]]; then
    real_hw="true"
fi

echo "=== Minione Joint Studio ==="
echo "  模式: $mode | RViz: $rviz | 最大插值速度: ${max_vel} rad/s | Kp=${kp} Kd=${kd}"
echo "  Web 控制面板: http://127.0.0.1:${port}"
if [[ "$mode" == "real" ]]; then
    echo "  [安全提示] 实机模式启动默认禁用输出；点击“使能 PD 输出”前请确认机身已支撑且可随时急停。"
fi

cmd=(
    ros2 launch "$STUDIO_DIR/launch_studio.py"
    "mode:=$mode"
    "real_hw:=$real_hw"
    "config:=$config"
    "rviz:=$rviz"
    "max_vel:=$max_vel"
    "kp:=$kp"
    "kd:=$kd"
    "max_effort:=$max_effort"
    "port:=$port"
)

if [[ "$mode" == "real" ]]; then
    mkdir -p "$MINIONE_DEPLOY_BUILD"
    exec flock -n -F "$MINIONE_DEPLOY_BUILD/hardware.lock" "${cmd[@]}"
else
    exec "${cmd[@]}"
fi
