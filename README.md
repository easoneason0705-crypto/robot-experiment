# 无人机飞越冰湖

Python 3.12；在仓库根目录执行 `python -m pip install -r requirements.txt`。

```
python scripts/train.py
python -m unittest discover -s tests -v
python scripts/run_flight.py --backend mock --mode deterministic --headless --save-gif artifacts/figures/demo_deterministic.gif
python scripts/run_flight.py --backend mock --mode stochastic --headless --save-gif artifacts/figures/demo_stochastic.gif
```

训练固定种子42，三个场景各训练三个模型无关算法及 Value Iteration；默认100000轮，每轮100步，独立评估3000轮。Q表从零初始化，未用动态规划初始化。收敛轮次为训练1000轮滑窗首次达到理论基准成功率90%的轮次，未达到为null；受探索影响，不代表策略稳定性。差距包含评估成功率差及平均回报差。成功步数仅统计成功轨迹。随机策略也在相同种子上评估。单训练种子不能支持统计显著性结论。

weighted 默认确定性转移，每步代价0.01，格6、10额外代价0.08；优化折扣回报，非无折扣最短路证明。环境类支持自定义非负安全格代价。优先Gymnasium、再Gym；缺少两者时警告并使用NumPy相同转移。Gym四元组、Gymnasium五元组均统一。

动作0左、1前（地图行号增加）、2右、3后；起点左上。默认边界动作原地停留，与训练FrozenLake一致。`--boundary resample`复现说明文档拒绝越界后重采样的逻辑，会改变边界转移概率，训练成功率不适用于此模式。打滑仅采样一次，不重复交给slippery环境。

## 实机状态与标定

原始SDK的forward/back/left/right/speed均为TODO空方法。因此当前real模式在打开串口前拒绝启动，**尚未具备实机运动能力**。不猜测协议。须从课程完整SDK或协议确认并实现后，由操作者完成地面报文及低速单格验收，才能解除该检查。vision_mode严格采用派单给定报文；本地资料只找到说明文档.pdf，其内容为轨迹定位及打滑示例，未找到名为第十六周-说明文档.pdf的文件。

接口命令示例（当前会安全拒绝）：
```
python scripts/run_flight.py --backend real --port COM5 --step-cm 30 --settle-sec 3 --speed 20 --tag-map tags.json
```

tags.json格式为`{"0":0,"1":1,"15":15}`，须人工逐格读取实际tag_id并映射到0..15，不能默认标签号等于状态。有效标志flag & 0x10，已映射且新收到的视觉对象优先定位，否则按执行轨迹推算。缓存重复对象拒绝视为新观测；没有设备时间戳，仍需实机验证视觉延迟。起飞前vision_mode(3)，每步稳定后读取视觉；finally中降落再shutdown。低速参数是计划接口，原SDK空方法尚无法发送。真机未连接，不能宣称安全飞行已验证。

## 目录

sdk为四个课程源文件，修正包导入、添加vision_mode并修复线程共享退出队列；envs为统一环境与边界采样；agents含四算法；drone含抽象、mock及串口控制器；viz为交互和无头轨迹图；scripts为训练与执行；tests为协议/边界/定位验证。artifacts/models保留Q表，metrics/summary.json为结构化指标，figures含高清图和GIF。无PyTorch，未添加可选Double DQN。

GUI演示去掉`--headless`。模型、图表和指标均可重新生成，根目录运行脚本时输出路径固定在仓库。真实控制不依赖Gym环境移动，mock同样使用单次采样器以确保可解释的意图/实际动作。
