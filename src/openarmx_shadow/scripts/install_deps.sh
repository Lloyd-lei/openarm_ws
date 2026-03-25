#!/usr/bin/env bash
# OpenArmX Shadow 依赖安装（系统 Python，与 ROS2 Humble 一致）
#
# 用法:
#   bash scripts/install_deps.sh              # 仅 pip（用户目录）
#   bash scripts/install_deps.sh --apt        # 同时尝试 apt（需 sudo）
#
# 说明:
#   - 会临时从 PATH 中去掉 conda/miniconda，避免 pip 装到错误环境
#   - IK 需要 mujoco / numpy / scipy 装在 **ROS 使用的 Python** 上
#   - 遥操作 WebSocket 需要: sudo apt install ros-humble-rosbridge-server

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
WS_DIR="$(cd "$PKG_DIR/../.." && pwd)"
REQ_FILE="$WS_DIR/requirements.txt"

# 与 play_all_motions.sh 一致：避免 conda 抢占 python/pip
export PATH="/usr/bin:/usr/local/bin:$(echo "$PATH" | tr ':' '\n' | grep -vi conda | tr '\n' ':')"

WITH_APT=false
for arg in "$@"; do
  case "$arg" in
    --apt) WITH_APT=true ;;
    -h|--help)
      echo "Usage: $0 [--apt]"
      exit 0
      ;;
  esac
done

echo "== OpenArmX Shadow 依赖安装 =="
echo "  工作区: $WS_DIR"
echo "  包目录: $PKG_DIR"
echo ""

if [[ ! -f "$REQ_FILE" ]]; then
  echo "错误: 未找到 $REQ_FILE"
  exit 1
fi

PY="$(command -v python3)"
echo "  使用 Python: $PY"
"$PY" -c "import sys; print('  版本:', sys.version.split()[0])"

if [[ "$WITH_APT" == true ]]; then
  echo ""
  echo "== apt 安装（rosbridge、pip）=="
  if command -v sudo >/dev/null 2>&1; then
    sudo apt-get update
    sudo apt-get install -y python3-pip ros-humble-rosbridge-server || true
  else
    echo "  跳过: 无 sudo，请手动安装:"
    echo "    sudo apt-get install python3-pip ros-humble-rosbridge-server"
  fi
fi

echo ""
echo "== pip 安装（--user，与 ROS 节点同一解释器）=="
if ! "$PY" -m pip --version >/dev/null 2>&1; then
  echo "错误: 当前 python3 没有 pip。请先: sudo apt-get install python3-pip"
  exit 1
fi

"$PY" -m pip install --user --upgrade pip setuptools wheel
"$PY" -m pip install --user -r "$REQ_FILE"

echo ""
if "$PY" -c "import mujoco; print('  mujoco', mujoco.__version__, 'OK')" 2>/dev/null; then
  :
else
  echo "警告: mujoco 导入失败，请确认未在 conda 中运行本脚本。"
  exit 1
fi

echo ""
echo "完成。编译工作区:"
echo "  source /opt/ros/humble/setup.bash"
echo "  cd $WS_DIR && colcon build --packages-select openarmx_shadow openarmx_description --symlink-install"
echo ""
