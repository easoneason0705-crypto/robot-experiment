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

## 8×8 地图

不传 --map-size 时仍使用 4×4。8×8 按行编号，state = 8 × r + c，起点 0，终点 63。站在起点后方，r 向前增加，c 向右增加。以下命令分别用于训练、模拟和手持标定（仅启用视觉，端口按现场调整）：

~~~
python scripts/train.py --map-size 8
python scripts/run_flight.py --map-size 8 --backend mock --mode deterministic --headless --save-gif artifacts/figures/demo_8x8_deterministic.gif
python scripts/run_flight.py --map-size 8 --backend mock --mode stochastic --algo value_iteration --seed 454 --headless --save-gif artifacts/figures/demo_8x8_stochastic.gif
python scripts/calibrate_tags.py --map-size 8 --port COM9
~~~

8×8 的三个时序差分算法每批并行采样最多 256 条轨迹，同步更新时取同一状态动作的平均 TD 误差。模型、训练图和指标使用 8x8_ 前缀，指标见 artifacts/metrics/8x8_summary.json。标定默认保存为 tags_8x8.json，可用 --output 改名。实飞前先核对场地、朝向和标签映射，实测命令见 [队友交接清单](TEAMS_HANDOVER.md)。

## 实机状态与标定

已合入用户提供的完整运动SDK。实机命令：
```
python scripts/run_flight.py --backend real --port COM5 --takeoff-cm 80 --step-cm 50 --settle-sec 3 --speed-cms 30 --tag-map tags.json
```

网格动作0=Left、1=Down/Forward、2=Right、3=Up/Back。地图起点为左上角，地图向下必须对应无人机机头向前，左右为机身左右。默认单格边长50cm，起飞80cm，速度30cm/s，移动后稳定3秒；起飞至少等待5秒。速度限制1..30cm/s。

默认不发送偏航指令。启用 `--yaw-correct` 后，起飞前记录地面 IMU 航向作为基准。地面航向缺失时，使用悬停后的航向作为基准。起飞悬停及每次移动稳定后，偏航误差达到 `--yaw-threshold`（默认 5°）时触发修正，每次最多 25°。缺少参考或当前航向时跳过修正。首次启用时先在空旷场地低速验证修正方向。若误差增大，降落后将 `--yaw-sign` 改为 `-1` 再验证。实测网格非正方形时，可分别设置 `--step-x-cm`（左右）与 `--step-y-cm`（前后），未设置的轴沿用 `--step-cm`。

起飞前检查：

- 确认COM端口、无人机电量、遥控接管与紧急降落可用。
- 标定网格尺度、机头朝向和每个AprilTag到状态的映射；确认有效标志及新视觉报文。
- 清空场地，确认所选尺寸的完整网格及边界留有空间，先完成低速单格往返实测。
- 确认电脑可视化正常，先运行mock，人工核对动作方向再进行实飞。

源码已通过 Mock 串口集成验证。2026-12-29 在 COM9 完成 8×8 Deterministic 和 Stochastic 实飞演示，两次均到达终点，详细记录见报告第六节。

4×4 的 tags.json 以标签号为键、0..15 的状态为值，8×8 的实测映射见 tags_8x8.json。控制器筛选 flag & 0x10 有效且已映射的新帧，并按曼哈顿距离确认校正，其他情况按执行轨迹推算。起飞前调用 vision_mode(3)，每步稳定后读取位置，最后尝试降落并关闭串口。

## 加权地图和绝对坐标飞行

`--mode weighted` 加载所选地图和算法的加权 Q 表。`6`、`10` 号格用暖色突出，进入这些格子的代价为 0.09，其余可走格为 0.01。图中同时保留当前位置、历史轨迹和终点，并按实际确认的每一步累计代价。原地停留也产生该格的一步代价，起始摆放不计费。

以下 4×4 流程使用模拟坐标和模拟串口，覆盖标定、协议编解码、起飞、航点确认和降落。图片输出到当前目录。

```powershell
python scripts/calibrate_loc.py --local-point 0 0 0 --local-point 150 0 0 --local-point 0 150 0 --global-point 10 20 0 --global-point 160 20 0 --global-point 10 170 0 --output "$env:TEMP\frozenlake-loc.json"
python scripts/run_flight.py --backend mock --mode weighted --control-mode arrive --location-calibration "$env:TEMP\frozenlake-loc.json" --headless --save-gif "$env:TEMP\frozenlake-weighted.png"
```

### COM9 实机准备

1. 量取网格中心距。以起点为 `(0, 0, 0)`，朝地图右侧为 +X、朝前为 +Y、竖直向上为 +Z。以下命令使用 8×8 的 55 cm 列间距和 50 cm 行间距，两条轴的远端参考点分别为 `(385, 0, 0)` 和 `(0, 350, 0)`。若场地间距不同，同时修改参考坐标和飞行步长。
2. 保持电机停转，按提示把无人机放在三个参考格中心，以同一机身高度静止采样。每点采五帧新位置数据。标定输出刚体变换、残差和正交性误差。用相同的定位配置回到起点，检查电池规格及最低安全整包电压。
3. 将机头朝向网格 +Y，确认空域和遥控接管可用。首次在低速下加 `--max-steps 1`，观察坐标误差和纠偏日志，确认一个航点后降落，再把无人机放回起点跑全程。电压阈值以伏特输入。位置原点、网格或定位配置改变后重新标定。

```powershell
python scripts/calibrate_loc.py --port COM9 --local-point 0 0 0 --local-point 385 0 0 --local-point 0 350 0 --output location_calibration.json
$minBatteryV = Read-Host '输入已核对的最低安全整包电压（V）'
python scripts/run_flight.py --backend real --port COM9 --map-size 8 --mode weighted --control-mode arrive --location-calibration location_calibration.json --step-x-cm 55 --step-y-cm 50 --takeoff-cm 80 --speed-cms 15 --min-battery-v $minBatteryV
```

`arrive` 使用 `0x05` 分轴移动和 `Fh0cBase.loc` 实时全局坐标闭环。每次移动后按距离和设定速度等待，并留 0.4 s 稳定余量，再用新遥测计算下一次修正。每个航点最多发出 4 次移动（含首次），单次至少 10 cm，水平上限为对应轴格距加 10 cm，垂直上限为 `max(15 cm, 2 × 容限)`，同时受当前位置到飞行边界的余量限制。连续 3 帧的三维全局误差均达标才推进网格状态。默认容限 8 cm，单航点超时 12 s，可用 `--arrive-tolerance-cm`、`--arrive-timeout-sec` 调整。SDK 保留 `CommandConstructor.arrive` 接口；当前固件曾忽略该接口发送的 `0x09`，航点闭环使用 `0x05`。`--control-mode relative` 仍支持原有 AprilTag 和 IMU 路径。

实机 `arrive` 要求提供 `--min-battery-v`。相对控制也可传同一参数启用保护。基础遥测的 `Fh0cBase.vol` 为伏特，等于或低于阈值会阻止起飞，飞行中则发送降落并报告中止。飞行中，基础遥测在最后一帧后的 5 秒内有效，随后等待至多 1 秒补收新帧。绝对定位越界、离开上一个确认航点、纠偏次数耗尽、航点超时或遥测断流也会中止并降落。`0x05` 闭环覆盖 4×4 和 8×8 模拟串口测试，COM9 实机收敛待验证。

## 目录

sdk为四个课程源文件，修正包导入、添加vision_mode并修复线程共享退出队列；envs为统一环境与边界采样；agents含四算法；drone含抽象、mock及串口控制器；viz为交互和无头轨迹图；scripts为训练与执行；tests为协议/边界/定位验证。artifacts/models保留Q表，metrics/summary.json为结构化指标，figures含高清图和GIF。无PyTorch，未添加可选Double DQN。

GUI演示去掉`--headless`。模型、图表和指标均可重新生成，根目录运行脚本时输出路径固定在仓库。真实控制不依赖Gym环境移动，mock同样使用单次采样器以确保可解释的意图/实际动作。

## 完整实验报告

报告位于 report/实验报告.md 与 report/实验报告.docx。五种子统计来自同一训练策略的五组独立环境评估。依次运行 python scripts/evaluate_multi_seed.py、python scripts/build_report_markdown.py、python scripts/build_report_docx.py 可更新统计表和双版本报告。实测表已回填，提交前填写组员信息并贴入两张同框截图。
