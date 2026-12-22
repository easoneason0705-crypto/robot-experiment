# Phase 1 验收

环境：Windows / Anaconda base Python 3.12.7；NumPy 1.26.4、Matplotlib 3.9.2、Gymnasium 1.4.0、pyserial 3.5、Pillow 10.4.0。未安装 PyTorch，未实现可选 Double DQN。

根目录：`D:\机器人实验\drone-frozenlake-rl`。核心目录：sdk、envs、agents、drone、viz、scripts、tests、artifacts。README.md 包含复现及实机标定说明。

| 算法 | Deterministic 成功率/成功步数 | Stochastic 成功率/成功步数 | Weighted 成功率/成功步数 |
|---|---|---|---|
| Q-Learning | 100% / 6 | 73.97% / 39.05 | 100% / 6 |
| SARSA | 100% / 6 | 73.07% / 37.46 | 100% / 6 |
| Expected SARSA | 100% / 6 | 72.53% / 37.55 | 100% / 6 |
| Value Iteration | 100% / 6 | 73.73% / 38.71 | 100% / 6 |
| Random | 1.37% / 12.78 | 1.30% / 13.54 | 1.37% / 12.78 |

每算法每模式3000次评估，单训练种子42。Weighted四算法平均回报0.94；其余指标和收敛轮次见 artifacts/metrics/summary.json。随机场景三种TD方法的训练滑窗均未达到所定义收敛阈值，记录null，不等于评估失败。Value Iteration优化gamma=.99无限时域折扣回报，评估限100步，因此样本成功率不构成严格理论上界。

运行并通过：

```
python scripts/train.py
python scripts/run_flight.py --backend mock --mode deterministic --headless --save-gif artifacts/figures/demo_deterministic.gif
python scripts/run_flight.py --backend mock --mode stochastic --headless --save-gif artifacts/figures/demo_stochastic.gif
python -m unittest discover -s tests -v
python -m compileall -q sdk envs agents drone viz scripts
```

训练输出12份Q表、18张训练/成功率/策略价值PNG及summary.json。两份GIF和对应PNG正常生成；确定性演示6步到达15，随机演示14步到达15。5项单元测试通过（视觉报文、边界、双模定位、实机起飞前保护、转移概率）。

SDK实际方法名：`takeoff(high)`、`land()` 已构造报文；`forward(distance)`、`back(distance)`、`left(distance)`、`right(distance)`、`move(direction,distance)`、`speed(speed)` 原文件均为空TODO。新增 `vision_mode(mode)`；定位 `st.thead_local_read.rdp.get_vision()`；退出 `st.shutdown()`。没有擅自猜测运动协议。实机模式明确在打开串口前报错，故**实机能力尚未完成、未连接无人机验收**；需要完整运动SDK或官方协议后续补齐。现有说明文档.pdf只含定位/打滑示例，未发现派单所称第十六周-说明文档.pdf，视觉模式按派单给定代码实现。
