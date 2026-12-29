# 无人机飞越冰湖交接清单

提交前填写组员姓名和学号，并在第六节各贴一张「无人机实飞与电脑实时位置同框」截图。使用 [Word 报告](report/实验报告.docx) 提交，[Markdown 报告](report/实验报告.md) 可用于查阅、复制表格及核对图源。

## 图表与数据

| 用途 | 文件或定位方式 |
|---|---|
| 4×4 / 8×8 仿真训练曲线、评估成功率、价值与策略 | [artifacts/figures/](artifacts/figures/) 下的 `[8x8_]<场景>_learning.png`、`[8x8_]<场景>_success.png`、`[8x8_]<场景>_<算法>_policy.png`。4×4 不加前缀，8×8 加 `8x8_`。场景为 `deterministic`、`stochastic`、`weighted`，算法为 `q_learning`、`sarsa`、`expected_sarsa`、`value_iteration` |
| 4×4 Mock 轨迹 | [Deterministic PNG](artifacts/figures/demo_deterministic.png) · [GIF](artifacts/figures/demo_deterministic.gif) · [Stochastic PNG](artifacts/figures/demo_stochastic.png) · [GIF](artifacts/figures/demo_stochastic.gif) |
| 8×8 Mock 轨迹 | [Deterministic PNG](artifacts/figures/demo_8x8_deterministic.png) · [GIF](artifacts/figures/demo_8x8_deterministic.gif) · [Stochastic PNG](artifacts/figures/demo_8x8_stochastic.png) · [GIF](artifacts/figures/demo_8x8_stochastic.gif) |
| 8×8 实飞电脑端轨迹 | [Deterministic 14 步](artifacts/figures/8x8_demo_deterministic.png) · [Stochastic 18 步](artifacts/figures/8x8_demo_stochastic.png)。源为 Trajectory 网格推算，同框画面从实飞视频取图 |
| 指标与标定 | [4×4 单种子](artifacts/metrics/summary.json) · [4×4 五评估种子](artifacts/metrics/multi_seed_summary.json) · [8×8 单种子](artifacts/metrics/8x8_summary.json) · [8×8 标签映射](tags_8x8.json) |

## 2026-12-29 实飞参数

以下命令会起飞。核对 COM 口、标签映射、场地与遥控接管后执行，机头朝地图行号增加方向。稳定等待单位为秒，步进及高度单位为厘米。

```powershell
python scripts/run_flight.py --backend real --map-size 8 --mode deterministic --port COM9 --tag-map tags_8x8.json --step-cm 50 --takeoff-cm 80 --speed-cms 30 --settle-sec 3.5
python scripts/run_flight.py --backend real --map-size 8 --mode stochastic --algo value_iteration --seed 454 --port COM9 --tag-map tags_8x8.json --step-x-cm 55 --step-y-cm 50 --takeoff-cm 80 --speed-cms 30 --settle-sec 3.5
```

后续复测可尝试 `--takeoff-cm 55`，以及 Stochastic 的 `--step-y-cm 47`。这两项是改进建议。

## 从 GitHub 复现

使用 Python 3.12。仓库已包含训练产物，可直接跑测试、Mock 和报告构建。需要重新训练时，在评估前执行 `python scripts/train.py` 和 `python scripts/train.py --map-size 8`。

```powershell
git clone https://github.com/easoneason0705-crypto/robot-experiment.git
cd robot-experiment
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
python scripts/run_flight.py --backend mock --map-size 8 --mode stochastic --algo value_iteration --seed 454 --headless --save-gif artifacts/figures/demo_8x8_stochastic.gif
python scripts/evaluate_multi_seed.py
python scripts/build_report_markdown.py
python scripts/build_report_docx.py
```
