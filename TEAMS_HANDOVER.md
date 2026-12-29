# 无人机飞越冰湖交接清单

本页是 GitHub 材料索引及提交前缺项清单。现有 [Word 报告](report/实验报告.docx)、[Markdown 报告](report/实验报告.md) 和 `scripts/build_report_*.py` 本轮均未修改或重新生成。

## 图表与数据

| 用途 | 文件或定位方式 |
|---|---|
| 4×4 / 8×8 仿真训练曲线、评估成功率、价值与策略 | [artifacts/figures/](artifacts/figures/) 下的 `[8x8_]<场景>_learning.png`、`[8x8_]<场景>_success.png`、`[8x8_]<场景>_<算法>_policy.png`。4×4 不加前缀，8×8 加 `8x8_`。场景为 `deterministic`、`stochastic`、`weighted`，算法为 `q_learning`、`sarsa`、`expected_sarsa`、`value_iteration` |
| 4×4 Mock 轨迹 | [Deterministic PNG](artifacts/figures/demo_deterministic.png) · [GIF](artifacts/figures/demo_deterministic.gif) · [Stochastic PNG](artifacts/figures/demo_stochastic.png) · [GIF](artifacts/figures/demo_stochastic.gif) · [Weighted PNG](artifacts/figures/demo_weighted.png) · [GIF](artifacts/figures/demo_weighted.gif) |
| 8×8 Mock 轨迹 | [Deterministic PNG](artifacts/figures/demo_8x8_deterministic.png) · [GIF](artifacts/figures/demo_8x8_deterministic.gif) · [Stochastic PNG](artifacts/figures/demo_8x8_stochastic.png) · [GIF](artifacts/figures/demo_8x8_stochastic.gif) · [Weighted PNG](artifacts/figures/demo_8x8_weighted.png) · [GIF](artifacts/figures/demo_8x8_weighted.gif) |
| 8×8 实飞轨迹 | [Deterministic 14 步](artifacts/figures/8x8_demo_deterministic.png) · [Stochastic 18 步](artifacts/figures/8x8_demo_stochastic.png)：均为 Trajectory 网格推算、到达 63 号格。 [Weighted 14 步重绘](artifacts/figures/8x8_demo_weighted_real.png) · [同图别名](artifacts/figures/8x8_demo_weighted.png)：根据已记录的 Global XYZ 网格路径重绘，均为 GOAL，并非现场原始截屏或第三次实测 |
| 指标与标定 | [4×4 单种子](artifacts/metrics/summary.json) · [4×4 五评估种子](artifacts/metrics/multi_seed_summary.json) · [8×8 单种子](artifacts/metrics/8x8_summary.json) · [加权闭环实飞记录](artifacts/metrics/weighted_real_flight.json) · [8×8 标签映射](tags_8x8.json) · [Global XYZ 坐标标定](location_calibration.json) |

## 8×8 实飞视频与同框截图

| 模式 | 屏幕与飞机同框视频 | 跟随视角视频 | 同框截图（视频时间） |
|---|---|---|---|
| Deterministic | [01 同框视角](artifacts/videos/01_deterministic_同框视角.mp4) | [02 跟随视角](artifacts/videos/02_deterministic_跟随视角.mp4) | [同框截图](artifacts/figures/real_frame_deterministic.png)（00:35.25） |
| Stochastic | [03 同框视角](artifacts/videos/03_stochastic_同框视角.mp4) | [04 跟随视角](artifacts/videos/04_stochastic_跟随视角.mp4) | [同框截图](artifacts/figures/real_frame_stochastic.png)（00:32.93） |
| Weighted 闭环 | [05 同框视角](artifacts/videos/05_weighted_闭环_同框视角.mp4) | [06 跟随视角](artifacts/videos/06_weighted_闭环_跟随视角.mp4) | [同框截图](artifacts/figures/real_frame_weighted.png)（00:15.50） |

截图均为同框视频的原尺寸帧，画面同时包含飞行中的无人机和电脑端位置可视化。前两张为 720 × 1280，Weighted 同框源视频为 320 × 568，未放大。以上是 8×8 实飞证据，不代表另有 4×4 实飞录像。

## 加权实飞证据（2026-12-29）

- **16:59 左右，最终采用的视频版本**：在 `9f1a04e` 之后实飞，已知参数为 `--step-x-cm 62 --step-y-cm 42 --arrive-tolerance-cm 10 --yaw-correct`。14 步到达逻辑终点 63，`Global XYZ` / `GOAL` / 累计代价 `0.14`；物理落点在 63 号格下方约 20 cm。同框及跟随视频均已归档；未保留逐行终端日志，不补写该次逐步误差或未经确认的其他命令参数。
- **16:30，对照实测**：`--step-x-cm 59 --step-y-cm 42 --arrive-tolerance-cm 14`，逻辑轨迹与结果相同。归档记录包括完整运行命令、起飞前电压 4.0 V、悬停观测和 14 步各自的到达误差，均在 `move 1/4` 收敛；最后实测 `(413, 296, 82) cm`，物理落点在 62/63 格交界处。以上遥测仅属于 16:30，不用于说明 16:59 的误差。

## GitHub 仓库清单

| 类别 | 已归档内容 |
|---|---|
| 仿真、实机和显示代码 | [`agents/`](agents/)、[`envs/`](envs/)、[`drone/`](drone/)、[`viz/`](viz/)、[`sdk/`](sdk/)、[`scripts/`](scripts/)、[`tests/`](tests/)；实机运行使用仓库中的 `sdk/`，本地参考副本 `code/` 不纳入仓库 |
| 实验产物 | [`artifacts/models/`](artifacts/models/)（两种尺寸 × 三模式 × 四算法）、[`artifacts/metrics/`](artifacts/metrics/)、[`artifacts/figures/`](artifacts/figures/)、[`artifacts/videos/`](artifacts/videos/) |
| 报告与运行资料 | [`report/`](report/)、[`README.md`](README.md)、[`VALIDATION.md`](VALIDATION.md)、[`requirements.txt`](requirements.txt)、本交接清单，以及两份标定／映射 JSON |

本地课程 PPT/PDF、教师示例视频、参考副本及运行缓存不入库；目录中的两份「示例视频」不是本组实飞证据。

## 缺失与待提交

- 6 段实飞视频与 3 张同框截图均已入库。发邮件前仅需人工完善 [Word 报告](report/实验报告.docx)：填入组员姓名和学号，将这 3 张同框图贴入第六节，按需补充加分项图文。若引用 Weighted 对照遥测，须标明它来自 16:30，不能替代 16:59 录像对应的未留存日志。完成后即可发邮件。

## 2026-12-29 实飞参数

以下命令会起飞。核对 COM 口、标签映射、场地与遥控接管后执行，机头朝地图行号增加方向。稳定等待单位为秒，步进及高度单位为厘米。

```powershell
python scripts/run_flight.py --backend real --map-size 8 --mode deterministic --port COM9 --tag-map tags_8x8.json --step-cm 50 --takeoff-cm 80 --speed-cms 30 --settle-sec 3.5
python scripts/run_flight.py --backend real --map-size 8 --mode stochastic --algo value_iteration --seed 454 --port COM9 --tag-map tags_8x8.json --step-x-cm 55 --step-y-cm 50 --takeoff-cm 80 --speed-cms 30 --settle-sec 3.5
```

后续复测可尝试 `--takeoff-cm 55`，以及 Stochastic 的 `--step-y-cm 47`。这两项是改进建议。

## 从 GitHub 复现

使用 Python 3.12。仓库已包含训练产物，可直接跑测试和 Mock。需要重新训练时，在评估前执行 `python scripts/train.py` 和 `python scripts/train.py --map-size 8`。

```powershell
git clone https://github.com/easoneason0705-crypto/robot-experiment.git
cd robot-experiment
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python scripts/run_flight.py --backend mock --map-size 8 --mode stochastic --algo value_iteration --seed 454 --headless --save-gif artifacts/figures/demo_8x8_stochastic.gif
python scripts/run_flight.py --backend mock --map-size 4 --mode weighted --headless --save-gif artifacts/figures/demo_weighted.gif
python scripts/run_flight.py --backend mock --map-size 8 --mode weighted --headless --save-gif artifacts/figures/demo_8x8_weighted.gif
python scripts/evaluate_multi_seed.py
```
