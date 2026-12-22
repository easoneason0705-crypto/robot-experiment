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

已合入用户提供的完整运动SDK。实机命令：
```
python scripts/run_flight.py --backend real --port COM5 --takeoff-cm 80 --step-cm 50 --settle-sec 3 --speed-cms 30 --tag-map tags.json
```

网格动作0=Left、1=Down/Forward、2=Right、3=Up/Back。地图起点为左上角，地图向下必须对应无人机机头向前，左右为机身左右；起飞后保持机头朝向，不进行偏航。默认单格边长50cm，起飞80cm，速度30cm/s，移动后稳定3秒；起飞至少等待5秒。速度限制1..30cm/s。

起飞前检查：

- 确认COM端口、无人机电量、遥控接管与紧急降落可用。
- 标定网格尺度、机头朝向和每个AprilTag到状态的映射；确认有效标志及新视觉报文。
- 清空场地，确认完整4×4网格及边界留有空间，先完成低速单格往返实测。
- 确认电脑可视化正常，先运行mock，人工核对动作方向再进行实飞。

源码已通过Mock串口集成验证，尚未进行硬件实飞验证。原始资料留在本地，PDF/PPTX/MP4与code目录均不推送GitHub。

tags.json格式为`{"0":0,"1":1,"15":15}`，须人工逐格读取实际tag_id并映射到0..15，不能默认标签号等于状态。有效标志flag & 0x10，已映射且新收到的视觉对象优先定位，否则按执行轨迹推算。缓存重复对象拒绝视为新观测；没有设备时间戳，仍需实机验证视觉延迟。起飞前vision_mode(3)，每步稳定后读取视觉；finally中降落再shutdown。低速参数通过完整SDK发送；真机未连接，不能宣称实飞已验证。

## 目录

sdk为四个课程源文件，修正包导入、添加vision_mode并修复线程共享退出队列；envs为统一环境与边界采样；agents含四算法；drone含抽象、mock及串口控制器；viz为交互和无头轨迹图；scripts为训练与执行；tests为协议/边界/定位验证。artifacts/models保留Q表，metrics/summary.json为结构化指标，figures含高清图和GIF。无PyTorch，未添加可选Double DQN。

GUI演示去掉`--headless`。模型、图表和指标均可重新生成，根目录运行脚本时输出路径固定在仓库。真实控制不依赖Gym环境移动，mock同样使用单次采样器以确保可解释的意图/实际动作。

## 完整实验报告

报告位于 report/实验报告.md 与 report/实验报告.docx。五种子为固定训练策略的独立环境评估，非五次重训。依次运行 python scripts/evaluate_multi_seed.py、python scripts/build_report_markdown.py、python scripts/build_report_docx.py 可更新统计表和双版本报告。实机截图及实测表待实验室填写。
