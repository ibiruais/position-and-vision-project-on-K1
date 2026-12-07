# 上游仓库基线说明

本仓库以 Monorepo 形式统一管理本地文档、仿真脚本、视觉训练脚本以及在 `sim/Firmware-Salvador/` 中所做的改造。未改动的上游仓库副本及大模型/数据集未直接纳入 Git（见根目录 `.gitignore`），可按如下基线复原：

| 本地路径 | 上游仓库 | 基线 Commit | 说明 |
| --- | --- | --- | --- |
| `sim/Firmware-Salvador/` | `https://github.com/NaoHTWK/Firmware-Salvador.git` | `708dee9` (`removed custom walk build elements`) | 已合入本仓库，相对基线的完整改动留档见 [2026-12-07-studio-sim.patch](2026-12-07-studio-sim.patch) |
| `deploy/Firmware-Salvador/` | `https://github.com/NaoHTWK/Firmware-Salvador.git` | `708dee9` | 未修改的真机部署上游基线副本 |
| `deploy/htwk-gym/` / `sim/htwk-gym/` | `https://github.com/NaoHTWK/htwk-gym.git` | `cbb4f51` (`updated readme to use gif`) | 未修改的强化学习训练仓库副本 |

如在另一台机器克隆本仓库后需要补齐 `deploy/` 或 `sim/htwk-gym/`，可执行：

```bash
git clone https://github.com/NaoHTWK/Firmware-Salvador.git deploy/Firmware-Salvador
git -C deploy/Firmware-Salvador checkout 708dee9

git clone https://github.com/NaoHTWK/htwk-gym.git deploy/htwk-gym
git -C deploy/htwk-gym checkout cbb4f51
cp -r deploy/htwk-gym sim/htwk-gym
```
