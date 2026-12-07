# 01 · 新电脑安装和打开 labelImg（不污染系统 Python）

目标：在全新 Ubuntu 上装 labelImg，用 YOLO 格式改标签。**所有 Python 包都进独立 venv，不往系统 Python 装任何东西。**

## 0. 适用

- Ubuntu 22.04 / 24.04
- 有桌面（labelImg 是 Qt 图形程序；无桌面服务器只能做无头自检）
- 不需要 sudo 装 Python 包，只在装系统 Qt 运行库时用 sudo

## 1. 系统 Qt 运行库

这些是 C++ 库，不是 Python 包，必须用 apt 装：

```bash
sudo apt update
sudo apt install -y \
  python3 python3-venv python3-pip \
  libgl1 libglib2.0-0 \
  libxcb-xinerama0 libxcb-cursor0 libxkbcommon-x11-0 \
  libxcb-icccm4 libxcb-image0 libxcb-keysyms1 \
  libxcb-render-util0 libxcb-shape0
```

缺 `libxcb-*` 时，启动会报：

```text
qt.qpa.plugin: Could not load the Qt platform plugin "xcb"
```

## 2. 建独立 venv

```bash
python3 -m venv "$HOME/venvs/labelimg"
source "$HOME/venvs/labelimg/bin/activate"
python -V
pip install --upgrade pip wheel setuptools
```

确认用的是 venv 里的 Python：

```bash
which python
# 应该是 $HOME/venvs/labelimg/bin/python
```

## 3. 在 venv 里装 labelImg

```bash
pip install "PyQt5==5.15.11" "lxml>=4.9" "labelImg==1.8.6"
```

说明：

- 不要 `sudo pip install`，也不要用 `--system-site-packages`；PyQt5 和 lxml 都装在 venv 里。
- PyQt5 wheel 约 60 MB，网络慢就加镜像：

```bash
pip install --timeout 120 --retries 10 \
  -i https://pypi.tuna.tsinghua.edu.cn/simple \
  "PyQt5==5.15.11" "lxml>=4.9" "labelImg==1.8.6"
```

验证：

```bash
python - <<'PY'
import PyQt5, lxml, labelImg
print("imports ok")
PY
```

## 4. 预设成 YOLO 格式

labelImg 默认保存 PascalVOC。用 venv 里的 Python 预写设置文件：

```bash
python - <<'PY'
import os
import pickle
from libs.labelFile import LabelFileFormat

batch = "20261118_720p_pos_gated"
home = os.path.expanduser("~")
base = f"{home}/vision/data/sim/{batch}"
data = {
    "labelFileFormat": LabelFileFormat.YOLO,
    "savedir": f"{base}/labels",
    "lastOpenDir": f"{base}/images",
}
with open(f"{home}/.labelImgSettings.pkl", "wb") as f:
    pickle.dump(data, f, pickle.HIGHEST_PROTOCOL)
print("settings written")
PY
```

这个 pickle 是当前用户的全局设置；换批次时用命令行参数覆盖目录即可，格式仍是 YOLO。

## 5. 启动脚本

把下面保存成 `open_labelimg.sh`（放在项目 `scripts/` 下，路径按你的仓库改）：

```bash
#!/usr/bin/env bash
set -euo pipefail

REPO="${REPO:-$HOME/vision}"
BATCH="${1:-20261118_720p_pos_gated}"
IMAGES="$REPO/data/sim/$BATCH/images"
LABELS="$REPO/data/sim/$BATCH/labels"
CLASSES="$LABELS/classes.txt"

if [ ! -d "$IMAGES" ]; then
  echo "没有批次 $BATCH，可选："
  ls "$REPO/data/sim"
  exit 1
fi

exec "$HOME/venvs/labelimg/bin/labelImg" "$IMAGES" "$CLASSES" "$LABELS"
```

```bash
chmod +x open_labelimg.sh
```

## 6. 打开

必须在**桌面终端**里运行；无桌面的 SSH/网页终端弹不出窗口。

```bash
cd "$HOME/vision"
./scripts/open_labelimg.sh 20261118_720p_pos_gated
```

或直接：

```bash
"$HOME/venvs/labelimg/bin/labelImg" \
  "$HOME/vision/data/sim/20261118_720p_pos_gated/images" \
  "$HOME/vision/data/sim/20261118_720p_pos_gated/labels/classes.txt" \
  "$HOME/vision/data/sim/20261118_720p_pos_gated/labels"
```

## 7. 改标签

- `W` 画新框，拖角改大小，`Del` 删除
- `Ctrl+S` 保存当前图的 `.txt`
- `D` 下一张，`A` 上一张
- `Ctrl+滚轮` 放大，1280×720 下看远处小球很有用

保存后直接写回 `labels/<同名>.txt`，不动图片。

## 8. 无桌面自检

没有 X11 时验证安装：

```bash
QT_QPA_PLATFORM=offscreen timeout 6 \
  "$HOME/venvs/labelimg/bin/labelImg" \
  "$HOME/vision/data/sim/20261118_720p_pos_gated/images" \
  "$HOME/vision/data/sim/20261118_720p_pos_gated/labels/classes.txt" \
  "$HOME/vision/data/sim/20261118_720p_pos_gated/labels"
```

正常会打印 `This plugin does not support propagateSizeHints()`，然后被 timeout 杀掉；只要不报导入错误即可。

## 9. 卸载/清理

```bash
rm -rf "$HOME/venvs/labelimg"
rm -f "$HOME/.labelImgSettings.pkl"
```

系统 Python 没有被改过，不需要额外清理。

## 10. 常见问题

| 现象 | 处理 |
| --- | --- |
| `Could not load the Qt platform plugin "xcb"` | 装第 1 节的 `libxcb-*`、`libxkbcommon-x11-0` |
| 窗口弹不出来 | 在桌面终端跑，或检查 `echo $DISPLAY` |
| 保存成 XML | 设置文件没生效；重跑第 4 步，或菜单 `Change Save Format -> YOLO` |
| 类别错位 | `classes.txt` 必须是 9 行，顺序 `Ball, Goalpost, Person, L_cross, T_cross, X_cross, Penalty_point, Opponent, BR_marker` |
| 装完启动报 `libGL.so.1` | `sudo apt install libgl1` |
| 想彻底隔离 | 用 Docker + X11 转发，或在虚拟机里装；日常 venv 已经够 |
