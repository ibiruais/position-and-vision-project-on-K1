#!/usr/bin/env bash
# 一键将 Booster Studio K1 仿真摄像头从低分辨率（默认 320x240）切换为 720p（1280x720），
# 适用于任意安装了 Booster Studio 的电脑。
#
# 基于 docs/guide/03b-camera-resolution-permanent.md 与 docs/12-摄像头720p一键配置使用说明.md：
#   1. 自动定位本机 Booster Studio 的 simulator-library，生成/校验永久自定义 720p 资产与场景
#      （robot_k1_720.basset + football_pitch_K1_720.bscene），避免 Studio 重启还原内置包；
#   2. 自动发现本机虚拟机器人容器（*-k1），修改容器内 /root/.env 的 SCENE_KEY=football_pitch_K1_720；
#   3. 若目标容器正在运行且场景发生变化（或指定 --restart），自动保障租约心跳并重启容器生效；
#   4. 校验 K1.xml 分辨率、场景依赖 sha256 与容器 SCENE_KEY。
#
# 用法示例：
#   bash vision-train/scripts/enable_camera_720p.sh                  # 自动发现并一键启用 720p
#   bash vision-train/scripts/enable_camera_720p.sh --robot <id>     # 指定虚拟机器人 ID（或 <id>-k1）
#   bash vision-train/scripts/enable_camera_720p.sh --all            # 对本机所有 *-k1 容器生效
#   bash vision-train/scripts/enable_camera_720p.sh --no-container   # 仅生成/校验场景文件，不改容器
#   bash vision-train/scripts/enable_camera_720p.sh --check --all    # 只读检查当前配置状态
#   bash vision-train/scripts/enable_camera_720p.sh --revert         # 回退容器 SCENE_KEY 为 football_pitch_K1

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MAKE_SCENE_PY="$SCRIPT_DIR/make_custom_720_scene.py"
PATCH_BUILTIN_PY="$SCRIPT_DIR/patch_robot_camera.py"

VIRTUAL_ROBOTS_DIR="${BOOSTER_VIRTUAL_ROBOTS_DIR:-$HOME/.VirtualRobots}"
SCENE_KEY_720="football_pitch_K1_720"
SCENE_KEY_DEFAULT="football_pitch_K1"
ASSET_ID_720="robot_k1_720"

MODE="apply"
TARGET_ALL=0
NO_CONTAINER=0
FORCE_RESTART=0
START_IF_STOPPED=0
ALSO_PATCH_BUILTIN=0
EXPLICIT_LIBRARY="${BOOSTER_SIM_LIBRARY:-}"
ROBOTS=()

usage() {
  cat <<'EOF'
用法: enable_camera_720p.sh [选项]

选项:
  --robot <id|container>  指定虚拟机器人 ID 或容器名（如 abc12 或 abc12-k1），可多次指定
  --all                   对本机所有 *-k1 虚拟机器人容器生效
  --library <path>        手动指定 Booster Studio simulator-library 目录
  --no-container          仅生成并校验自定义 720p 资产与场景，不修改 Docker 容器
  --restart               即使容器的 SCENE_KEY 未变化，也重启正在运行的容器
  --start                 若目标容器处于停止状态，修改后自动拉起（含租约心跳）
  --also-patch-builtin    额外修改 builtin 的 robot_k1.basset（重启 Studio 后会被还原）
  --check                 只读检查自定义资产/场景及容器 SCENE_KEY 状态
  --revert                将目标容器的 SCENE_KEY 回退为 football_pitch_K1
  -h, --help              显示此帮助信息

环境变量:
  HYWK_VIRTUAL_ROBOT          默认目标虚拟机器人 ID
  HYWK_STUDIO_CONTAINER       默认目标容器名
  BOOSTER_SIM_LIBRARY         自定义 simulator-library 目录路径
  BOOSTER_VIRTUAL_ROBOTS_DIR  自定义 ~/.VirtualRobots 目录路径
EOF
}

log() { printf '\033[1;34m[720p]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[720p]\033[0m %s\n' "$*" >&2; }
die() { printf '\033[1;31m[720p]\033[0m %s\n' "$*" >&2; exit 1; }

while [ $# -gt 0 ]; do
  case "$1" in
    --robot)
      [ $# -ge 2 ] || die "--robot 需要参数"
      ROBOTS+=("$2")
      shift 2
      ;;
    --all)
      TARGET_ALL=1
      shift
      ;;
    --library)
      [ $# -ge 2 ] || die "--library 需要参数"
      EXPLICIT_LIBRARY="$2"
      shift 2
      ;;
    --no-container)
      NO_CONTAINER=1
      shift
      ;;
    --restart)
      FORCE_RESTART=1
      shift
      ;;
    --start)
      START_IF_STOPPED=1
      shift
      ;;
    --also-patch-builtin)
      ALSO_PATCH_BUILTIN=1
      shift
      ;;
    --check)
      MODE="check"
      shift
      ;;
    --revert)
      MODE="revert"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      die "未知参数: $1（使用 --help 查看用法）"
      ;;
  esac
done

command -v python3 >/dev/null 2>&1 || die "未找到 python3，请先安装 Python 3"

resolve_library_dir() {
  python3 - "$SCRIPT_DIR" "$EXPLICIT_LIBRARY" <<'PY'
import sys
from pathlib import Path

sys.path.insert(0, sys.argv[1])
from make_custom_720_scene import find_simulator_library

print(find_simulator_library(sys.argv[2] or None))
PY
}

LIBRARY_DIR="$(resolve_library_dir)"

has_docker() {
  command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1
}

normalize_container() {
  local name="$1"
  if [[ "$name" == *-k1 ]]; then
    echo "$name"
  else
    echo "${name}-k1"
  fi
}

list_k1_containers() {
  local running_only="${1:-0}"
  local fmt='{{.Names}}'
  if [ "$running_only" = "1" ]; then
    docker ps --format "$fmt" 2>/dev/null | grep -E '^[a-zA-Z0-9_.-]+-k1$' || true
  else
    docker ps -a --format "$fmt" 2>/dev/null | grep -E '^[a-zA-Z0-9_.-]+-k1$' || true
  fi
}

resolve_containers() {
  local result=()
  if [ "$NO_CONTAINER" -eq 1 ]; then
    return 0
  fi

  if ! has_docker; then
    warn "Docker 未安装或当前用户无权限访问 Docker daemon，跳过容器配置（仅处理本地场景文件）"
    return 0
  fi

  if [ "${#ROBOTS[@]}" -gt 0 ]; then
    for r in "${ROBOTS[@]}"; do
      result+=("$(normalize_container "$r")")
    done
  elif [ "$TARGET_ALL" -eq 1 ]; then
    while IFS= read -r c; do
      [ -n "$c" ] && result+=("$c")
    done < <(list_k1_containers 0)
  elif [ -n "${HYWK_STUDIO_CONTAINER:-}" ]; then
    result+=("$HYWK_STUDIO_CONTAINER")
  elif [ -n "${HYWK_VIRTUAL_ROBOT:-}" ]; then
    result+=("$(normalize_container "$HYWK_VIRTUAL_ROBOT")")
  else
    # 优先选择当前正在运行的 *-k1 容器；若无运行中容器，则选择本机全部 *-k1 容器
    while IFS= read -r c; do
      [ -n "$c" ] && result+=("$c")
    done < <(list_k1_containers 1)

    if [ "${#result[@]}" -eq 0 ]; then
      while IFS= read -r c; do
        [ -n "$c" ] && result+=("$c")
      done < <(list_k1_containers 0)
    fi
  fi

  if [ "${#result[@]}" -gt 0 ]; then
    printf '%s\n' "${result[@]}" | awk '!seen[$0]++'
  fi
}

verify_custom_assets() {
  python3 - "$LIBRARY_DIR" "$ASSET_ID_720" "$SCENE_KEY_720" <<'PY'
import hashlib, io, json, re, sys, zipfile
from pathlib import Path

lib = Path(sys.argv[1])
asset_id = sys.argv[2]
scene_id = sys.argv[3]

asset_path = lib / "assets" / f"{asset_id}.basset"
scene_path = lib / "scenes" / f"{scene_id}.bscene"

if not (lib / "assets").is_dir() or not (lib / "scenes").is_dir():
    print(f"MISSING_LIBRARY:{lib}")
    sys.exit(1)
if not asset_path.is_file():
    print(f"MISSING_ASSET:{asset_path}")
    sys.exit(2)
if not scene_path.is_file():
    print(f"MISSING_SCENE:{scene_path}")
    sys.exit(3)

asset_sha = hashlib.sha256(asset_path.read_bytes()).hexdigest()
with zipfile.ZipFile(asset_path) as z:
    m_asset = json.loads(z.read("manifest.json"))
    res = "unknown"
    with zipfile.ZipFile(io.BytesIO(z.read("model.mjspec.zip"))) as inner:
        for info in inner.infolist():
            if info.filename == "K1.xml" or info.filename.endswith("/K1.xml"):
                xml = inner.read(info.filename).decode("utf-8", "ignore")
                match = re.search(r'resolution="(\d+ \d+)"', xml)
                if match:
                    res = match.group(1)
                    break

if res != "1280 720":
    print(f"BAD_RES:{res}")
    sys.exit(4)

with zipfile.ZipFile(scene_path) as z:
    m_scene = json.loads(z.read("manifest.json"))

deps = [d for d in m_scene.get("dependencies", []) if d.get("preferred_key") == asset_id]
if not deps or deps[0].get("sha256") != asset_sha:
    print("SHA_MISMATCH")
    sys.exit(5)
if not deps[0].get("builtin_id") or not deps[0].get("builtin_revision"):
    print("MISSING_DEP_BUILTIN_FIELDS")
    sys.exit(6)
if m_scene.get("origin") != "user" or "builtin_id" in m_scene:
    print("BAD_SCENE_MANIFEST")
    sys.exit(7)
ris = [r.get("asset_key") for r in m_scene.get("robot_instances", [])]
if not ris or any(k != asset_id for k in ris):
    print(f"BAD_ROBOT_INSTANCES:{ris}")
    sys.exit(8)

rev = m_asset.get("builtin_revision", "?")
print(f"OK:{asset_path.name}={res}:scene={scene_path.name}:rev={rev}:sha={asset_sha[:12]}")
PY
}

ensure_lease() {
  local vr_id="$1"
  local lease="$VIRTUAL_ROBOTS_DIR/${vr_id}/.simulator-owner/heartbeat"
  mkdir -p "$(dirname "$lease")"
  if [ ! -f "$lease" ] || [ $(( $(date +%s) - $(stat -c %Y "$lease") )) -gt 8 ]; then
    if ! pgrep -f "$lease" >/dev/null 2>&1; then
      setsid nohup bash -c 'while true; do date -Is > "$1"; sleep 4; done' _ "$lease" \
        >/tmp/hywk-studio-lease.log 2>&1 </dev/null &
      log "已启动租约心跳 ($vr_id): $lease"
    fi
  fi
}

wait_physics() {
  local container="$1"
  for _ in $(seq 1 45); do
    if docker exec "$container" pgrep -f booster-physics >/dev/null 2>&1; then
      return 0
    fi
    sleep 1
  done
  warn "$container 在 45s 内未检测到 booster-physics，请检查: docker logs $container"
  return 1
}

get_container_scene_key() {
  local container="$1"
  local tmp_env
  tmp_env=$(mktemp)
  if docker cp "$container:/root/.env" "$tmp_env" >/dev/null 2>&1; then
    sed -n 's/^SCENE_KEY=//p' "$tmp_env" | tail -1 | tr -d '\r'
  fi
  rm -f "$tmp_env"
}

set_container_scene_key() {
  local container="$1"
  local target_key="$2"
  local tmp_env current changed=0

  docker inspect "$container" >/dev/null 2>&1 || die "容器 $container 不存在"

  tmp_env=$(mktemp)
  if ! docker cp "$container:/root/.env" "$tmp_env" >/dev/null 2>&1; then
    rm -f "$tmp_env"
    die "无法从 $container 读取 /root/.env"
  fi

  current=$(sed -n 's/^SCENE_KEY=//p' "$tmp_env" | tail -1 | tr -d '\r')
  if [ "$current" = "$target_key" ]; then
    log "$container: SCENE_KEY 已是 $target_key"
  else
    if grep -q '^SCENE_KEY=' "$tmp_env"; then
      sed -i "s/^SCENE_KEY=.*/SCENE_KEY=${target_key}/" "$tmp_env"
    else
      printf '\nSCENE_KEY=%s\n' "$target_key" >> "$tmp_env"
    fi
    docker cp "$tmp_env" "$container:/root/.env"
    changed=1
    log "$container: SCENE_KEY ${current:-<empty>} -> $target_key"
  fi
  rm -f "$tmp_env"

  local state vr_id
  state=$(docker inspect -f '{{.State.Running}}' "$container" 2>/dev/null || echo "false")
  vr_id="${container%-k1}"

  if [ "$state" = "true" ]; then
    if [ "$changed" -eq 1 ] || [ "$FORCE_RESTART" -eq 1 ]; then
      ensure_lease "$vr_id"
      log "正在重启运行中的容器 $container 使配置生效..."
      docker restart "$container" >/dev/null
      wait_physics "$container" || true
      log "$container 已重启完成"
    fi
  elif [ "$START_IF_STOPPED" -eq 1 ]; then
    ensure_lease "$vr_id"
    log "正在启动容器 $container..."
    docker start "$container" >/dev/null
    wait_physics "$container" || true
  fi
}

main() {
  log "Booster Studio 资产库: $LIBRARY_DIR"

  if [ "$MODE" = "check" ]; then
    if status=$(verify_custom_assets 2>&1); then
      log "自定义资产与场景校验通过: $status"
    else
      warn "自定义资产或场景异常: $status"
      exit 1
    fi

    mapfile -t containers < <(resolve_containers)
    if [ "${#containers[@]}" -eq 0 ]; then
      log "未检测到 *-k1 虚拟机器人容器"
      exit 0
    fi
    for c in "${containers[@]}"; do
      [ -z "$c" ] && continue
      local sk running cam_line
      sk=$(get_container_scene_key "$c")
      running=$(docker inspect -f '{{.State.Running}}' "$c" 2>/dev/null || echo "false")
      log "容器 $c (running=$running): SCENE_KEY=${sk:-<missing>}"
      if [ "$running" = "true" ]; then
        cam_line=$(docker logs --tail 50 "$c" 2>&1 | grep "camera received" | tail -1 || true)
        [ -n "$cam_line" ] && log "  最新相机帧: $cam_line"
      fi
    done
    exit 0
  fi

  if [ "$MODE" = "revert" ]; then
    mapfile -t containers < <(resolve_containers)
    [ "${#containers[@]}" -gt 0 ] || die "未找到可操作的目标容器"
    for c in "${containers[@]}"; do
      set_container_scene_key "$c" "$SCENE_KEY_DEFAULT"
    done
    exit 0
  fi

  # MODE = apply
  [ -f "$MAKE_SCENE_PY" ] || die "缺少脚本: $MAKE_SCENE_PY"
  if status=$(verify_custom_assets 2>&1); then
    log "自定义 720p 资产与场景已就绪: $status"
  else
    log "正在生成/修复自定义 720p 资产与场景 ($status)..."
    python3 "$MAKE_SCENE_PY" --library "$LIBRARY_DIR"
    status=$(verify_custom_assets) || die "校验失败: $status"
    log "校验通过: $status"
  fi

  if [ "$ALSO_PATCH_BUILTIN" -eq 1 ]; then
    [ -f "$PATCH_BUILTIN_PY" ] || die "缺少脚本: $PATCH_BUILTIN_PY"
    log "同时修改 builtin 资产为 1280x720..."
    BOOSTER_SIM_LIBRARY="$LIBRARY_DIR" python3 "$PATCH_BUILTIN_PY" --width 1280 --height 720
  fi

  mapfile -t containers < <(resolve_containers)
  if [ "${#containers[@]}" -eq 0 ]; then
    if [ "$NO_CONTAINER" -eq 1 ]; then
      log "已跳过容器配置（--no-container）"
    else
      log "自定义 720p 场景已就绪；当前未发现 *-k1 虚拟机器人容器。"
      log "在 Booster Studio 创建/打开 K1 虚拟机器人时，直接在场景列表选择 \"Soccer Field 720p\" 即可。"
    fi
    exit 0
  fi

  for c in "${containers[@]}"; do
    set_container_scene_key "$c" "$SCENE_KEY_720"
  done

  echo
  log "720p (1280x720) 已启用！在 Booster Studio 场景列表选择 \"Soccer Field 720p\"，或运行校验："
  log "  bash vision-train/scripts/enable_camera_720p.sh --check --all"
}

main
