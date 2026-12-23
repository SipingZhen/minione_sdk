#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/minione_sdk/scripts/environment.sh"

config="$MINIONE_ROOT/minione_sdk/config/minione.yaml"
model=""
policy=""
imu_topic="/imu/data"
imu_frame=""
imu_port=""
imu_baud="460800"
imu_only=false
imu_tf=false
imu_mount=""
can_overrides=""
cmd_topic="/cmd_vel"
joystick_device="/dev/input/js0"
rviz=auto
effort=false
feedback_only=false
check=false
export MINIONE_RECORD_DIR="$MINIONE_ROOT/logs/real"
export MINIONE_STAND_CONFIG=""

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)
            cat <<'HELP'
用法: ./run.sh [--check] [--rviz | --no-rviz] [--feedback-only | --effort] [--config 文件]
               [--model ONNX --policy-config YAML]
               [--single-usb] [--imu-topic 话题] [--imu-frame 帧名] [--cmd-topic 话题]
               [--imu-port 串口或auto] [--imu-baud 波特率] [--imu-mount-deg R,P,Y] [--imu-tf]
               [--can-port 编号=串口或auto]  可重复指定，例如 --can-port 7=/dev/ttyACM4
               [--joystick 设备 | --no-joystick] [--stand-config YAML] [--no-record]
       ./run.sh --imu-only [--imu-port 串口] [--rviz]  单独读取 IMU，不打开 CAN
整机部署默认打开 RViz。--no-rviz 关闭窗口，--check 不启动图形界面。
--single-usb 启用单 USB 线一体模式（自动按 /dev/serial/by-id 绑定通信板 CAN 1/2/4/5/7 与 CP2102N IMU）。
--imu-only 默认在终端监测，配合 --rviz 打开窗口。外部 IMU 话题可用 --imu-tf。
整机默认上身 IMU (waist_yaw_link)，已补偿的基座话题使用 --imu-frame base_link。
默认加载项目内的 Minione 步态策略，发布 21 轴反馈，初始保持禁用。
Start (7) 确认 INIT 归零或停用，LB+Back (4+6) 站立或返回站立，LB+X (4+2) 进入策略，Home (8) 停用。
默认记录到 logs/real，--no-record 关闭。
HELP
            exit 0 ;;
        --no-record) export MINIONE_RECORD_DIR=""; shift ;;
        --stand-config)
            [[ $# -ge 2 && -f "$2" ]] || minione_error "--stand-config 需要站姿 YAML 文件"
            MINIONE_STAND_CONFIG=$(realpath -- "$2")
            shift 2 ;;
        --check) check=true; shift ;;
        --single-usb) imu_port=auto; shift ;;
        --imu-only) imu_only=true; shift ;;
        --imu-tf) imu_tf=true; shift ;;
        --rviz) rviz=true; shift ;;
        --no-rviz) rviz=false; shift ;;
        --effort) effort=true; shift ;;
        --feedback-only) feedback_only=true; shift ;;
        --no-joystick) joystick_device=""; shift ;;
        --can-port)
            [[ $# -ge 2 && "$2" =~ ^([1-9][0-9]{0,2})=(auto|/.*)$ && "$2" != *$'\n'* ]] ||
                minione_error "--can-port 需要 编号=绝对串口路径 或 编号=auto"
            number=${BASH_REMATCH[1]}
            device=${BASH_REMATCH[2]}
            # Quote device names as YAML scalars, including paths containing colons.
            can_overrides+="$number: '${device//\'/\'\'}'"$'\n'
            shift 2 ;;
        --config|--model|--policy-config|--imu-topic|--imu-frame|--cmd-topic|--imu-port|--imu-baud|--imu-mount-deg|--joystick)
            [[ $# -ge 2 && -n "$2" && "$2" != --* ]] || minione_error "$1 缺少参数"
            case "$1" in
                --config) config=$2 ;;
                --model) model=$2 ;;
                --policy-config) policy=$2 ;;
                --imu-topic) imu_topic=$2 ;;
                --imu-frame) imu_frame=$2 ;;
                --imu-port) imu_port=$2 ;;
                --imu-baud) imu_baud=$2 ;;
                --imu-mount-deg) imu_mount=$2 ;;
                --cmd-topic) cmd_topic=$2 ;;
                --joystick) joystick_device=$2 ;;
            esac
            shift 2 ;;
        *) minione_error "未知参数 $1。运行 ./run.sh --help 查看用法" ;;
    esac
done

if [[ "$rviz" = auto ]]; then
    rviz=true
    if [[ "$imu_only" = true || "$check" = true ]]; then
        rviz=false
    elif [[ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
        echo "minione: 未检测到图形桌面，跳过 RViz。请在图形会话中运行或传入 --rviz" >&2
        rviz=false
    fi
fi

if [[ -n "$can_overrides" ]]; then
    [[ "$imu_only" = false ]] || minione_error "--imu-only 不使用电机串口"
    export MINIONE_CAN_PORTS="$can_overrides"
fi
if [[ "$imu_only" = true ]]; then
    [[ "$check" = false && "$feedback_only" = false && "$effort" = false &&
       -z "$model" && -z "$policy" ]] || minione_error "--imu-only 不能和整机模式或模型参数一起使用"
    imu_port=${imu_port:-auto}
    if [[ -z "$imu_mount" && "$rviz" = false ]]; then imu_frame=${imu_frame:-imu_link}; fi
else
    [[ -f "$config" ]] || minione_error "关节配置不存在 $config"
    config=$(realpath -- "$config")
    if [[ "$feedback_only" = true ]]; then
        [[ "$effort" = false && -z "$model" && -z "$policy" ]] || minione_error "--feedback-only 只用于反馈读取"
    elif [[ "$effort" = false && -z "$model" && -z "$policy" ]]; then
        model="$MINIONE_ROOT/minione_sdk/policy/policy.onnx"
        policy="$MINIONE_ROOT/minione_sdk/policy/locomotion.yaml"
    fi
fi
if [[ "$imu_only" = true ]]; then
    imu_frame=${imu_frame:-base_link}
else
    imu_frame=${imu_frame:-waist_yaw_link}
fi
if [[ "$rviz" = true && -n "$imu_port" ]]; then imu_tf=true; fi
if [[ "$imu_tf" = true ]]; then
    [[ "$rviz" = true ]] || minione_error "--imu-tf 需要启用 RViz"
    [[ "$imu_frame" = base_link || "$imu_frame" = waist_yaw_link ]] ||
        minione_error "IMU 姿态显示支持 base_link 或 waist_yaw_link"
fi
[[ -z "$imu_mount" || -n "$imu_port" ]] || minione_error "--imu-mount-deg 只适用于内置串口驱动"
imu_mount=${imu_mount:-0,0,0}
if [[ "$imu_port" = auto && "$check" = false ]]; then
    ports=(/dev/serial/by-id/usb-Silicon_Labs_CP2102N_*-if*-port*)
    [[ ${#ports[@]} = 1 && -c "${ports[0]}" ]] || minione_error "未找到唯一的 CP2102N 串口，请用 --imu-port 指定 IMU 设备"
    imu_port=${ports[0]}
fi
export MINIONE_ACTIVE_IMU_PORT="$imu_port"
if [[ "$check" = true ]]; then
    printf 'IMU -> %s\n' "${imu_port:-ROS $imu_topic}"
fi
if [[ -n "$model" || -n "$policy" ]]; then
    [[ -n "$model" && -n "$policy" ]] || minione_error "--model 与 --policy-config 需要一起传入"
    [[ -f "$model" && -f "$policy" ]] || minione_error "请核对 ONNX 和策略 YAML 路径"
    [[ "$effort" = false ]] || minione_error "--effort 与步态策略使用互斥的命令入口"
    model=$(realpath -- "$model")
    policy=$(realpath -- "$policy")
fi

minione_workspace_env

if [[ "$imu_only" = true && "$rviz" = false ]]; then
    command=(ros2 run minione_sdk yesense_imu_node --ros-args -p "port:=$imu_port"
        -p "baudrate:=$imu_baud" -p "frame_id:=$imu_frame" -p "mount_rpy_deg:=$imu_mount"
        -p monitor:=true -r "imu/data:=$imu_topic")
elif [[ "$check" = false && ( "$rviz" = true || -n "$imu_port" ) ]]; then
    hardware=true
    if [[ "$imu_only" = true ]]; then hardware=false; fi
    command=(ros2 launch minione_sdk view_minione.launch.py "hardware:=$hardware" "rviz:=$rviz" "imu_tf:=$imu_tf"
        "config:=$config" "allow_effort:=$effort"
        "imu_topic:=$imu_topic" "imu_frame:=$imu_frame" "cmd_topic:=$cmd_topic")
    if [[ "$imu_only" = true || "$feedback_only" = true ]]; then
        command+=(close_with_rviz:=true)
    fi
    # ROS 2 launch rejects empty values. Use the launch file defaults for unused inputs.
    if [[ -n "$model" ]]; then
        command+=("policy_model:=$model" "policy_config:=$policy")
    fi
    if [[ -n "$imu_port" ]]; then
        command+=("imu_port:=$imu_port" "imu_baud:=$imu_baud" "imu_mount:=$imu_mount")
    fi
    if [[ -n "$joystick_device" ]]; then
        command+=("joystick_device:=$joystick_device")
    fi
else
    command=(ros2 run minione_sdk minione_node --ros-args -p "config:=$config" -p "check_only:=$check"
        -p "allow_effort:=$effort" -p "imu_topic:=$imu_topic" -p "imu_frame:=$imu_frame" -p "cmd_topic:=$cmd_topic")
    if [[ -n "$model" ]]; then
        command+=(-p "policy_model:=$model" -p "policy_config:=$policy")
        if [[ -n "$joystick_device" ]]; then
            command+=(-p "joystick_device:=$joystick_device")
        fi
    fi
fi
if [[ "$check" = true ]]; then
    exec "${command[@]}"
fi
exec flock -n -F "$MINIONE_DEPLOY_BUILD/hardware.lock" "${command[@]}"
