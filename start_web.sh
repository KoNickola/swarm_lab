#!/usr/bin/env bash
set -euo pipefail

lab_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
config_module="bearing_three"
recording_args=()

usage() {
  cat <<'EOF'
用法：bash start_web.sh [--config 配置模块] [--recording-dir 目录]

同时启动 Vite 前端（127.0.0.1:5173）和 Python bridge（127.0.0.1:8765）。
  --config 模块    初始 Python 配置，默认 bearing_three
  --recording-dir 目录    添加动捕录制保存位置，可重复指定
  -h, --help       显示帮助

继承当前终端的 Python/ROS 环境；启动服务不连接设备、不发送运动指令。
按 Ctrl+C 同时关闭前后端；任一服务退出时自动关闭另一服务。
EOF
}

while (($#)); do
  case "$1" in
    --config)
      if (($# < 2)) || [[ -z "$2" || "$2" == -* ]]; then
        echo '--config 需要配置模块名，例如 bearing_three。' >&2
        exit 2
      fi
      config_module="$2"
      shift 2
      ;;
    --config=*)
      config_module="${1#*=}"
      [[ -n "$config_module" ]] || { echo '--config 不能为空。' >&2; exit 2; }
      shift
      ;;
    --recording-dir)
      if (($# < 2)) || [[ -z "$2" || "$2" == -* ]]; then
        echo '--recording-dir 需要目录路径。' >&2
        exit 2
      fi
      recording_args+=("$1" "$2")
      shift 2
      ;;
    -h|--help) usage; exit 0 ;;
    *) echo "不支持的参数：$1；使用 --help 查看用法。" >&2; exit 2 ;;
  esac
done

for executable in python3 setsid; do
  command -v "$executable" >/dev/null || { echo "缺少命令：$executable" >&2; exit 1; }
done
if [[ ! -x "$lab_dir/web/.tooling/node/bin/node" || ! -f "$lab_dir/web/node_modules/vite/bin/vite.js" ]]; then
  echo '请先在 swarm_lab/web 下运行 bash scripts/setup-node.sh 和 bash scripts/npm.sh ci。' >&2
  exit 1
fi
if ((BASH_VERSINFO[0] < 4 || (BASH_VERSINFO[0] == 4 && BASH_VERSINFO[1] < 3))); then
  echo '一键启动需要 Linux/WSL 上的 Bash 4.3 或更新版本。' >&2
  exit 1
fi

# Reject occupied ports before starting either service; existing processes are untouched.
python3 - <<'PY'
import socket
import sys

for port in (5173, 8765):
    with socket.socket() as listener:
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            listener.bind(("127.0.0.1", port))
        except OSError as error:
            sys.exit("端口 %s 不可用：%s。请检查已有的网页或 bridge 服务。" % (port, error))
PY

service_pids=()
cleanup() {
  trap '' INT TERM
  local pid active deadline=$((SECONDS + 8))
  for pid in "${service_pids[@]}"; do
    kill -TERM -- "-$pid" 2>/dev/null || true
  done
  # Signal whole process groups so npm's Vite subprocess is also stopped.
  while ((SECONDS < deadline)); do
    active=0
    for pid in "${service_pids[@]}"; do
      if kill -0 -- "-$pid" 2>/dev/null; then active=1; fi
    done
    ((active)) || break
    sleep 0.1
  done
  for pid in "${service_pids[@]}"; do
    kill -KILL -- "-$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

cd "$lab_dir"
echo '正在启动：网页 http://127.0.0.1:5173 · bridge http://127.0.0.1:8765'
echo '按 Ctrl+C 关闭前后端。'
setsid python3 -u "$lab_dir/run_web_bridge.py" --config "$config_module" ${recording_args[@]+"${recording_args[@]}"} &
service_pids+=("$!")
setsid bash "$lab_dir/web/scripts/npm.sh" run dev -- --port 5173 --strictPort &
service_pids+=("$!")

status=0
wait -n "${service_pids[@]}" || status=$?
echo '一个服务已退出，正在关闭前后端。' >&2
((status != 0)) || status=1
exit "$status"
