# Phase 1 验收

环境：Windows / Anaconda base Python 3.12.7；NumPy 1.26.4、Matplotlib 3.9.2、Gymnasium 1.4.0、pyserial 3.5、Pillow 10.4.0。未安装 PyTorch，未实现可选 Double DQN。

根目录：`D:\机器人实验\无人机大作业`。核心目录：sdk、envs、agents、drone、viz、scripts、tests、artifacts。README.md 包含复现及实机标定说明。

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

训练输出12份Q表、18张训练/成功率/策略价值PNG及summary.json。两份GIF和对应PNG正常生成；确定性演示6步到达15，随机演示14步到达15。Phase 1.5 更新后共7项单元测试通过（视觉与运动报文、边界、双模定位、转移概率、真实串口初始化及异常清理）。

## Phase 1.5 更新

工程已迁移至当前根目录；原始code、PDF、PPTX及MP4保留并由.gitignore排除。补充第十六周-说明文档.pdf已复制并校验SHA256一致。

已合入用户提供的完整版CommandConstructor，保留双兼容导入和可选q_write构造参数，新增vision_mode通过_command_lock保护生成报文。实机方法为takeoff(high)、speed(speed)、forward(distance)、back(distance)、left(distance)、right(distance)、land()；get_vision和shutdown接口保持兼容。运动指令基于提供的SDK，未猜测协议；read_setting延续完整版SDK的NotImplementedError限制。

SerialDroneController已打通真实SerialThread和CommandConstructor初始化，默认起飞80cm、单格50cm、速度30cm/s；按vision_mode(3)、speed、takeoff、稳定、移动、视觉读取、land、shutdown执行。移除原空方法拦截。视觉读取仅由调用者在移动稳定后执行，避免重复读取将AprilTag来源覆盖为Trajectory。

迁移后单元测试覆盖完整二进制帧、可选构造参数、真实串口线程与构造器衔接、正常降落与异常/Ctrl+C清理；实机硬件未连接，不能把Mock串口通过视为实飞验收。

## Phase 2 统计与报告

固定seed=42已训练Q表，采用[0,1,2,3,42]五组独立评估种子，每组2500轮、100步，统计样本标准差ddof=1；这不是五次独立重训。结果保存于 artifacts/metrics/multi_seed_summary.json。完整报告位于report/实验报告.md与report/实验报告.docx，Word含14张内嵌图片、9张原生表格（含2个实机截图框），已由python-docx重新读取并用Microsoft Word导出XPS逐页检查。7项单元测试通过；实机记录保持待填。
