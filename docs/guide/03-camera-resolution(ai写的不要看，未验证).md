# 03 · 改仿真相机分辨率，以及怎么不被 Studio 还原

目标：把 Booster Studio 里 K1 的相机从 320×240 改成真机 ZED2 的 1280×720。

## 1. 真机分辨率是多少

`Firmware-Salvador/CMakeLists.txt` 里 `ROBOT_MODEL=k1` 默认：

```cmake
set(CAMERA_MODEL "zed2")
```

对应 `CAMERA_WIDTH=1280`、`CAMERA_HEIGHT=720`。所以“和真机一致”取 1280×720。

## 2. 相机参数写在哪

机器人资产 `~/.config/Booster Studio/simulator-library/assets/robot_k1.basset` 是 zip，里面 `model.mjspec.zip` 再套一层，`K1.xml` 里：

```xml
<camera name="rgbd_camera" pos="0.0613 0 0.108" ... resolution="320 240" fovy="58"/>
```

场景 `football_pitch_K1.bscene` 的 `manifest.json` 里又记了这个资产的 sha256：

```json
{
  "preferred_key": "robot_k1",
  "sha256": "4eb6...",
  "builtin_id": "builtin-asset-robot_k1",
  "builtin_revision": "2026.08.2"
}
```

所以改分辨率要同时改资产和场景里的 sha。

## 3. 临时改法（已验证，会被 Studio 还原）

脚本：`vision-train/scripts/patch_robot_camera.py`

```bash
cd /home/ibiruai/HYWK-K1-冠军代码/vision-train
python3 scripts/patch_robot_camera.py --width 1280 --height 720
```

它会：

1. 备份 `robot_k1.basset`、`football_pitch_K1.bscene` 到 `vision-train/work/backup/`；
2. 改 `K1.xml` 的 `resolution`；
3. 重算 basset 的 sha256，写进场景 `manifest.json` 的依赖项。

**关键：依赖项必须保留 `builtin_id` 和 `builtin_revision`，只更新 `sha256`。** 删掉这两个字段，物理进程会报：

```text
[booster-physics] scene dependency[0] must contain the canonical robot dependency fields
```

然后重启仿真：

```bash
# 1. 保持租约心跳（另开一个终端，一直跑）
LEASE=/home/ibiruai/.VirtualRobots/67qsi/.simulator-owner/heartbeat
while true; do date -Is > "$LEASE"; sleep 4; done

# 2. 重启容器
docker stop 67qsi-k1
docker start 67qsi-k1

# 3. 查端口
docker port 67qsi-k1 8788
docker port 67qsi-k1 9876
```

起渲染器（端口按上一步替换）：

```bash
DISPLAY=:0 /usr/share/booster-studio/resources/app/booster-native/statics/native-tools/x86_64-unknown-linux-gnu/booster-camera-renderer \
  --physics-url "ws://127.0.0.1:<物理端口>" \
  --camera-publish-url "ws://127.0.0.1:<相机端口>/publish" \
  --mujoco-library /usr/share/booster-studio/resources/app/booster-native/statics/native-tools/x86_64-unknown-linux-gnu/libmujoco.so.3.10.0 \
  --model-cache-dir /home/ibiruai/.VirtualRobots/67qsi/workspace/.booster/native-render-models \
  --fps 5 --allow-software-gl
```

确认：

```bash
docker logs --tail 30 67qsi-k1 2>&1 | grep "camera received" | tail -1
# 应看到 size=1280x720

sha256sum "/home/ibiruai/.config/Booster Studio/simulator-library/assets/robot_k1.basset"
# 应是 693fc555...（改后的 hash）
```

## 4. 为什么会被还原

`robot_k1` 和 `football_pitch_K1` 都是 **builtin** 资产/场景。Studio 启动时按内置包重新展开，把 `robot_k1.basset` 覆盖回原版，hash 回到 `4eb6066e...`，相机就变回 320×240。

实测：打开 Studio 后 hash 变回原值，相机掉回 320×240；重新跑补丁并重启容器才恢复。

## 5. 稳定办法：自定义资产 + 自定义场景

思路：不改 builtin，复制一份改好的资产和场景，用新的 key，Studio 不会把它当内置包还原。

### 5.1 复制资产并改分辨率

```bash
ASSETS="/home/ibiruai/.config/Booster Studio/simulator-library/assets"
cp "$ASSETS/robot_k1.basset" "$ASSETS/robot_k1_720.basset"

/home/ibiruai/venvs/hywk-yolo/bin/python - <<'PY'
import io, json, re, zipfile
from pathlib import Path

p = Path("/home/ibiruai/.config/Booster Studio/simulator-library/assets/robot_k1_720.basset")

with zipfile.ZipFile(p) as z:
    entries = {i.filename: z.read(i.filename) for i in z.infolist()}

# 1) 改资产 manifest：新 id / 名字 / user 来源
m = json.loads(entries["manifest.json"])
m["id"] = "robot_k1_720"
m["name"] = "K1 720p"
m["origin"] = "user"
m["deletable"] = True
m.pop("builtin_id", None)
entries["manifest.json"] = json.dumps(m, ensure_ascii=False, indent=2).encode()

# 2) 改嵌套 model.mjspec.zip 里的 K1.xml
inner = zipfile.ZipFile(io.BytesIO(entries["model.mjspec.zip"]))
buf = io.BytesIO()
with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as dst:
    for info in inner.infolist():
        data = inner.read(info.filename)
        if info.filename == "K1.xml":
            text = data.decode()
            text, n = re.subn(r'resolution="\d+ \d+"', 'resolution="1280 720"', text)
            assert n == 1
            data = text.encode()
        dst.writestr(info, data)
entries["model.mjspec.zip"] = buf.getvalue()

tmp = p.with_suffix(".tmp")
with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as z:
    for name, data in entries.items():
        z.writestr(name, data)
tmp.replace(p)
print("asset written")
PY

sha256sum "$ASSETS/robot_k1_720.basset"
```

### 5.2 复制场景，改依赖

把上一步打印的 sha256 填进去：

```bash
SCENES="/home/ibiruai/.config/Booster Studio/simulator-library/scenes"
cp "$SCENES/football_pitch_K1.bscene" "$SCENES/football_pitch_K1_720.bscene"

NEW_SHA=$(sha256sum "$ASSETS/robot_k1_720.basset" | awk '{print $1}')

/home/ibiruai/venvs/hywk-yolo/bin/python - "$NEW_SHA" <<'PY'
import json, sys, zipfile
from pathlib import Path

sha = sys.argv[1]
p = Path("/home/ibiruai/.config/Booster Studio/simulator-library/scenes/football_pitch_K1_720.bscene")

with zipfile.ZipFile(p) as z:
    entries = {i.filename: z.read(i.filename) for i in z.infolist()}

m = json.loads(entries["manifest.json"])
m["id"] = "football_pitch_K1_720"
m["name"] = "Soccer Field 720p"
m["origin"] = "user"
m["deletable"] = True
m.pop("builtin_id", None)
for dep in m.get("dependencies", []):
    if dep.get("preferred_key") == "robot_k1":
        dep["preferred_key"] = "robot_k1_720"
        dep["sha256"] = sha
        dep.pop("builtin_id", None)
        dep.pop("builtin_revision", None)
entries["manifest.json"] = json.dumps(m, ensure_ascii=False, indent=2).encode()

tmp = p.with_suffix(".tmp")
with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as z:
    for name, data in entries.items():
        z.writestr(name, data)
tmp.replace(p)
print("scene written")
PY
```

### 5.3 让容器用新场景

容器的 `$HOME/.env` 是冷启动的权威来源：

```bash
docker exec 67qsi-k1 bash -lc \
  "sed -i 's/^SCENE_KEY=.*/SCENE_KEY=football_pitch_K1_720/' /root/.env && cat /root/.env"

docker stop 67qsi-k1
docker start 67qsi-k1
```

检查：

```bash
docker logs --tail 40 67qsi-k1 2>&1 | grep -E "startup: scene_key|Active scene staged|scene dependency"
```

如果物理进程报依赖字段错误，把 `builtin_id` / `builtin_revision` 加回场景依赖，或优先用 Studio 的场景复制功能生成场景，让 Studio 自己写 manifest。

> 这一步是长期方案，本次只完整验证了“临时补丁”。自定义场景的依赖字段在不同 Studio 版本上可能校验不同，切换前先备份 `scenes/` 和 `assets/`。

## 6. 临时补丁的日常用法

如果不想动自定义资产，就记住：

1. 每次打开 Studio 后检查 hash：

```bash
sha256sum "/home/ibiruai/.config/Booster Studio/simulator-library/assets/robot_k1.basset"
```

2. 不是 `693fc555...` 就重跑：

```bash
python3 /home/ibiruai/HYWK-K1-冠军代码/vision-train/scripts/patch_robot_camera.py
docker restart 67qsi-k1
```

3. 重启渲染器，确认 `size=1280x720`。

## 7. 回滚

```bash
cp /home/ibiruai/HYWK-K1-冠军代码/vision-train/work/backup/robot_k1.basset.orig \
   "/home/ibiruai/.config/Booster Studio/simulator-library/assets/robot_k1.basset"
cp /home/ibiruai/HYWK-K1-冠军代码/vision-train/work/backup/football_pitch_K1.bscene.orig \
   "/home/ibiruai/.config/Booster Studio/simulator-library/scenes/football_pitch_K1.bscene"
docker restart 67qsi-k1
```

回滚后相机回到 320×240。
