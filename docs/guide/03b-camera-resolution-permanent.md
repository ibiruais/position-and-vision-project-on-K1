# 03b · 永久改分辨率（已验证的自定义资产/场景方案）

这篇是**实测通过**的版本。旧的 `03-camera-resolution(ai写的不要看，未验证).md` 里自定义场景字段写错了，不要照那份做。

目标：把 K1 相机永久改成 1280×720，Studio 还原 builtin 资产后也不掉回 320×240。

## 1. 为什么之前的改法会被还原

`robot_k1`、`default_pitch_K1` 都是 builtin 包。Studio 启动时会按内置包重新展开，覆盖：

- `robot_k1.basset` → 相机回到 320×240
- `football_pitch_K1.bscene` → 依赖 sha 回到原值

所以“改 builtin 文件 + 重算 sha”只能撑到下一次 Studio 启动。

## 2. 正确思路

复制一份**自定义资产 + 自定义场景**，用新的 key：

```text
robot_k1_720.basset
football_pitch_K1_720.bscene
```

自定义文件 Studio 不按 builtin 包还原；场景引用的是自定义资产，所以 builtin 怎么还原都不影响。

## 3. 一键生成

仓库里已经放了脚本：

```bash
cd /home/ibiruai/HYWK-K1-冠军代码/vision-train
python3 scripts/make_custom_720_scene.py
```

它会生成：

```text
~/.config/Booster Studio/simulator-library/assets/robot_k1_720.basset
~/.config/Booster Studio/simulator-library/scenes/football_pitch_K1_720.bscene
```

并打印两个 sha256。

脚本做的事：

1. 复制 `robot_k1.basset` → `robot_k1_720.basset`；
2. 改 manifest：`id=robot_k1_720`、`origin=user`、`deletable=true`；
3. 改嵌套 `model.mjspec.zip` 里 `K1.xml` 的 `resolution="1280 720"`；
4. 复制 `football_pitch_K1.bscene` → `football_pitch_K1_720.bscene`；
5. 场景依赖改成 `preferred_key=robot_k1_720`、新 sha；
6. `robot_instances[].asset_key` 改成 `robot_k1_720`；
7. 重算两个包的 sha256。

## 4. 字段坑（实测）

自定义资产/场景不是随便改 manifest 就能被物理进程接受。实测必须满足：

### 4.1 自定义资产也要带 builtin 身份

`robot_k1_720.basset` 的 manifest 需要：

```json
{
  "id": "robot_k1_720",
  "origin": "user",
  "deletable": true,
  "builtin_id": "builtin-asset-robot_k1_720",
  "builtin_revision": "2026.08.2"
}
```

只写 `origin=user`、删掉 `builtin_id` 会报：

```text
robot asset builtin identity does not match scene dependency
```

### 4.2 场景依赖要同时有 builtin 字段和 sha

```json
{
  "preferred_key": "robot_k1_720",
  "sha256": "<新 sha>",
  "builtin_id": "builtin-asset-robot_k1_720",
  "builtin_revision": "2026.08.2"
}
```

删掉 `builtin_id`/`builtin_revision` 会报：

```text
scene dependency[0] must contain the canonical robot dependency fields
```

### 4.3 场景本身不能声称 builtin

场景 manifest 顶层要删掉 `builtin_id` / `builtin_revision`，并设：

```json
{
  "origin": "user",
  "deletable": true,
  "is_default": false
}
```

否则物理进程会报“用户场景不能声称 builtin 身份/默认状态”。

### 4.4 `robot_instances[].asset_key` 也要改

只改 `dependencies` 不改实例，场景仍会去找 `robot_k1`，相机还是 320。

## 5. 让容器用自定义场景

容器冷启动读 `/root/.env` 的 `SCENE_KEY`。改它：

```bash
docker cp 67qsi-k1:/root/.env /tmp/67qsi.env
sed -i 's/^SCENE_KEY=.*/SCENE_KEY=football_pitch_K1_720/' /tmp/67qsi.env
docker cp /tmp/67qsi.env 67qsi-k1:/root/.env
docker restart 67qsi-k1
```

前提：租约心跳在跑，否则容器起来几秒就退：

```bash
LEASE=/home/ibiruai/.VirtualRobots/67qsi/.simulator-owner/heartbeat
mkdir -p "$(dirname "$LEASE")"
while true; do date -Is > "$LEASE"; sleep 4; done
```

## 6. 验证

```bash
docker ps --filter name=67qsi-k1 --format '{{.Status}}'
# Up ...

docker port 67qsi-k1 8788
docker port 67qsi-k1 9876
```

起渲染器（端口换成上面查到的）：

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
# size=1280x720
```

## 7. 实测记录

1. 用自定义场景启动，`size=1280x720`。
2. 把 builtin `robot_k1.basset` 还原成原始 `4eb6066e...`（320×240），重启容器。
3. 自定义场景仍然是 `size=1280x720`。
4. 再把 builtin 打回 1280，自定义场景不变。

说明：**Studio 还原 builtin 资产不会再影响自定义场景**。

## 8. Studio 里怎么选

自定义场景会出现在场景列表里，名字是 `Soccer Field 720p`。给虚拟机器人选它一次即可。

如果 Studio 打开后又切回内置场景，检查容器 `.env`：

```bash
docker cp 67qsi-k1:/root/.env /tmp/e && grep SCENE_KEY /tmp/e
```

不是 `football_pitch_K1_720` 就重新执行第 5 节并 `docker restart`。

> Studio 可能会在打开机器人时重写 `.env`。自定义文件本身不会被还原；只需要保证 `SCENE_KEY` 指向自定义场景。

## 9. 回滚

```bash
docker cp 67qsi-k1:/root/.env /tmp/e
sed -i 's/^SCENE_KEY=.*/SCENE_KEY=default_pitch_K1/' /tmp/e
docker cp /tmp/e 67qsi-k1:/root/.env
docker restart 67qsi-k1

rm -f "$HOME/.config/Booster Studio/simulator-library/assets/robot_k1_720.basset"
rm -f "$HOME/.config/Booster Studio/simulator-library/scenes/football_pitch_K1_720.bscene"
```

内置资产如果被改过，用备份恢复：

```bash
cp /home/ibiruai/HYWK-K1-冠军代码/vision-train/work/backup/robot_k1.basset.orig \
   "$HOME/.config/Booster Studio/simulator-library/assets/robot_k1.basset"
```

## 10. 结论

- 已验证：自定义资产 + 自定义场景 + `SCENE_KEY`，可以在 builtin 被还原后仍然保持 1280×720。
- 不能只改 builtin：Studio 每次启动都会覆盖。
- 自定义场景的依赖字段必须完整，尤其是 `builtin_id` / `builtin_revision` 和 `asset_key`。
