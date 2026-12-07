---
name: camera-720p
description: >-
  Use this skill whenever the user asks to enable, switch, restore, or verify
  1280x720 (720p) camera resolution for the K1 Booster Studio simulation
  (upgrading from the default 320x240 / "360p" camera or fixing a resolution
  reset after Booster Studio restarts).
---

# K1 仿真摄像头 720p (1280×720) 启用流程

Booster Studio 内置资产 `robot_k1.basset` 的默认相机分辨率为 `320 240`（常被口头称为 360p/低清），且每次启动 Studio 都会还原内置资产。永久方案是使用自定义资产/场景（`robot_k1_720.basset` + `football_pitch_K1_720.bscene`）并将容器 `/root/.env` 的 `SCENE_KEY` 指向 `football_pitch_K1_720`。

本技能跨机器通用，会自动定位本机 Booster Studio 的 `simulator-library` 与 `*-k1` 虚拟机器人容器。

## 一键启用

在工作区根目录执行：

```bash
bash vision-train/scripts/enable_camera_720p.sh
```

常用参数：

- 指定虚拟机器人 ID 或容器名（如 `<id>` 或 `<id>-k1`）：
  ```bash
  bash vision-train/scripts/enable_camera_720p.sh --robot <id>
  ```
- 对本机所有 `*-k1` 容器启用：
  ```bash
  bash vision-train/scripts/enable_camera_720p.sh --all
  ```
- 若容器尚未启动，修改后直接拉起（自动维护租约心跳）：
  ```bash
  bash vision-train/scripts/enable_camera_720p.sh --robot <id> --start
  ```
- 本机尚未创建虚拟机器人容器时，仅生成自定义 720p 场景：
  ```bash
  bash vision-train/scripts/enable_camera_720p.sh --no-container
  ```
- 回退到内置场景 `football_pitch_K1`：
  ```bash
  bash vision-train/scripts/enable_camera_720p.sh --revert --robot <id>
  ```

## 验证是否生效

1. 只读检查自定义资产、场景 sha256 与容器 `SCENE_KEY`：
   ```bash
   bash vision-train/scripts/enable_camera_720p.sh --check --all
   ```
2. 如在完整仿真链中使用，可执行前置检查：
   ```bash
   HYWK_VIRTUAL_ROBOT=<id> bash sim/run_studio_sim.sh --check
   ```
3. 容器与渲染器运行后，确认容器日志中的接收帧分辨率：
   ```bash
   docker logs --tail 30 <id>-k1 2>&1 | grep "camera received" | tail -1
   # 期望包含 size=1280x720
   ```

## 参考文件

- [enable_camera_720p.sh](../../vision-train/scripts/enable_camera_720p.sh)
- [make_custom_720_scene.py](../../vision-train/scripts/make_custom_720_scene.py)
- [12-摄像头720p一键配置使用说明.md](../../docs/12-摄像头720p一键配置使用说明.md)
- [03b-camera-resolution-permanent.md](../../docs/guide/03b-camera-resolution-permanent.md)
