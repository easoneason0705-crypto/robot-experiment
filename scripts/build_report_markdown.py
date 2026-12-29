"""Regenerate the experiment report from recorded simulation and flight evidence."""
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
METRICS = ROOT / 'artifacts/metrics'
TD_ALGORITHMS = ('q_learning', 'sarsa', 'expected_sarsa')
MODE_NAMES = {
    'deterministic': 'Deterministic',
    'stochastic': 'Stochastic',
    'weighted': 'Weighted',
}
ALGORITHM_NAMES = {
    'q_learning': 'Q-Learning',
    'sarsa': 'SARSA',
    'expected_sarsa': 'Expected SARSA',
    'value_iteration': 'Value Iteration',
    'random': '随机策略',
}


def extension_results(single, large, figure_count):
    small_results = single['results']
    large_results = large['results']
    evaluation_episodes = large_results['deterministic']['q_learning']['evaluation_episodes']
    parts = [f'''### 4.5 8×8 扩展实验

8×8 地图按 s=8r+c 编号，含 64 个状态，起点为 0，终点为 63。表格策略包含 64×4 个状态动作值。训练种子为 {large['seed']}，每种 TD 方法训练 {large['training_episodes']} 轮，每个策略独立评估 {evaluation_episodes} 轮，每轮最多 {large['step_limit']} 步，折扣因子为 {large['gamma']}。8×8 的 TD 训练按批并行采样，对同一状态动作的同时更新取 TD 误差均值。成功步数仅统计成功回合，平均回报覆盖所有回合。

| 场景 | 算法 | 成功率 % | 成功步数 | 平均回报 | 首次达标轮次 |
|---|---|---|---|---|---|''']
    for mode, results in large_results.items():
        for algorithm, metrics in results.items():
            steps = metrics['mean_success_steps']
            step_text = '—' if steps is None else f'{steps:.2f}'
            episode = metrics.get('convergence_episode')
            convergence = '不适用'
            if algorithm in TD_ALGORITHMS:
                convergence = '未达标' if episode is None else str(episode)
            parts.append(
                f"| {MODE_NAMES[mode]} | {ALGORITHM_NAMES[algorithm]} | "
                f"{metrics['success_rate'] * 100:.2f} | {step_text} | "
                f"{metrics['mean_return']:.4f} | {convergence} |"
            )

    parts.append('\n首次达标指训练成功率的 1000 轮滑窗首次达到同场景 VI 评估成功率的 90%。'
                 'VI 和随机策略没有 TD 训练滑窗。')
    deterministic = large_results['deterministic']
    thresholds = '、'.join(
        f"{ALGORITHM_NAMES[algorithm]} "
        f"{small_results['deterministic'][algorithm]['convergence_episode']} → "
        f"{deterministic[algorithm]['convergence_episode']}"
        for algorithm in TD_ALGORITHMS
    )
    stochastic = large_results['stochastic']
    small_stochastic = small_results['stochastic']
    changes = '、'.join(
        f"{ALGORITHM_NAMES[algorithm]} {small_stochastic[algorithm]['success_rate']:.2%} → "
        f"{stochastic[algorithm]['success_rate']:.2%}"
        for algorithm in (*TD_ALGORITHMS, 'value_iteration')
    )
    weighted = large_results['weighted']
    parts.append(f'''
**Deterministic。** 从 4×4 的 16 个状态扩展到 8×8 的 64 个状态后，确定性成功航程由 {small_results['deterministic']['value_iteration']['mean_success_steps']:.0f} 步增至 {deterministic['value_iteration']['mean_success_steps']:.0f} 步。终点是唯一正奖励来源，探索需要覆盖更多状态动作，奖励也要沿更长的前驱链传播。首次达标轮次出现分化，{thresholds}。Q-Learning 在 8×8 较晚达标，SARSA 和 Expected SARSA 在本次记录中较早达标。地图布局和 TD 更新方式也随尺寸变化，单次训练无法把达标轮次变化单独归因于状态数。

**Stochastic。** 同口径单种子评估的成功率分别为 {changes}。VI 的平均成功步数由 {small_stochastic['value_iteration']['mean_success_steps']:.2f} 增至 {stochastic['value_iteration']['mean_success_steps']:.2f}，增加了多次滑移、绕路及达到 {large['step_limit']} 步上限的机会。两种尺寸的三种 TD 方法均未达到各自的训练滑窗阈值。VI 的成功率也下降，表明地图与有限评估步数给已知模型策略带来额外难度。

**Weighted。** 8×8 的四种求解算法均达到 {weighted['value_iteration']['success_rate']:.0%} 成功率。SARSA 的成功轨迹平均 {weighted['sarsa']['mean_success_steps']:.0f} 步、平均回报 {weighted['sarsa']['mean_return']:.2f}，其余三种均为 {weighted['value_iteration']['mean_success_steps']:.0f} 步、{weighted['value_iteration']['mean_return']:.2f}，反映了额外步进代价。
''')
    for offset, (filename, caption) in enumerate((
        ('8x8_deterministic_learning.png', '8×8 Deterministic 训练滑窗成功率'),
        ('8x8_stochastic_learning.png', '8×8 Stochastic 训练滑窗成功率'),
        ('8x8_demo_deterministic.png', '8×8 Deterministic 实飞电脑端轨迹（Trajectory 网格推算）'),
        ('8x8_demo_stochastic.png', '8×8 Stochastic 实飞电脑端轨迹（Trajectory 网格推算）'),
    ), start=1):
        parts.append(f'\n![图{figure_count + offset} {caption}](../artifacts/figures/{filename})\n')
    return '\n'.join(parts)


def main():
    single = json.loads((METRICS / 'summary.json').read_text(encoding='utf-8'))
    multi = json.loads((METRICS / 'multi_seed_summary.json').read_text(encoding='utf-8'))
    large = json.loads((METRICS / '8x8_summary.json').read_text(encoding='utf-8'))
    parts=['''# 无人机飞越冰湖实验报告

课程：《智能技术与系统综合实验》
课题：《深度强化学习在无人机飞行控制上的应用（无人机飞越冰湖）》
组员姓名：________　学号：________
实机实验日期：2026-12-29
开源复现：https://github.com/easoneason0705-crypto/robot-experiment

本项目实现表格型强化学习、动态规划基准、串口控制与实时可视化。课程题目中的“深度强化学习”是应用背景；本次实际运行的是Q表算法，没有训练神经网络。4×4 与 8×8 均完成仿真评估。8×8 Deterministic 与 Stochastic 各完成一次所记录的实飞演示，终态均为 63(G)。

## 一、实验任务与强化学习MDP建模

### 1.1 状态、动作及终止

地图为4×4，按行编号s=4r+c，共16个状态；初始状态0，终点15，冰洞为5、7、11、12。地图四行为SFFF、FHFH、FFFH、HFFG。动作0向左、1向下/机头向前、2向右、3向上/向后。到达H或G终止；100步仍未终止则截断。冰洞失败、终点成功，截断算失败。状态只表示网格位置，不包含速度、姿态与风速，因此它是高层航点决策模型，无法描述完整飞行动力学。

### 1.2 转移与奖励

Deterministic中P(s'|s,a)=1对应唯一相邻格；越界映射回当前状态。Stochastic中实际动作在(a−1) mod 4、a、(a+1) mod 4间各以1/3选择，重合后继状态的概率相加。到达终点奖励1，其他转移奖励0，折扣因子γ=0.99。

Weighted采用确定性转移，奖励r=1{s'=G}−0.01−w(s')，其中w(6)=w(10)=0.08，其余为0。它惩罚行程长度与指定冰格的穿越代价，引导选择较短、低代价的安全路径。“安全”表示避开冰洞，权重代表可配置的路径偏好，不是实测风风险。优化目标仍是折扣回报，不能声称证明了任意权重下的无折扣最短路。

## 二、算法原理与对比设计

以下d表示本次转移结束，终止后不再自举。Q表大小16×4，从0初始化，模型无关算法训练100000轮，行为策略ε-greedy，ε随训练从1线性下降并保持不低于0.05。访问计数N下学习率α=max(0.015,1/(1+N/100))，三种TD方法使用相同训练预算。

| 方法 | 更新目标y | 特点与成本 |
|---|---|---|
| Q-Learning | r+γ(1−d)max_b Q(s',b) | Off-policy；用贪心目标评价未来，单次更新常数级 |
| SARSA | r+γ(1−d)Q(s',a') | On-policy；a'来自实际ε-greedy行为策略 |
| Expected SARSA | r+γ(1−d)Σ_b π(b∣s')Q(s',b) | 对动作取期望；4个动作求和消除下一动作抽样噪声 |
| Value Iteration | Q(s,a)=Σ P(s',r,d∣s,a)[r+γ(1−d)V(s')] | 已知模型动态规划；V=max_a Q，迭代到最大变化小于10⁻¹² |

三种TD统一更新Q(s,a)←Q(s,a)+α[y−Q(s,a)]。Expected SARSA在本实现中期望等于(1−ε)max Q+ε mean Q。Value Iteration需要转移模型，不能当作未知真实风场下可直接获得的免费策略。

评估使用固定贪心动作argmax，训练与评估策略不同。训练曲线是1000轮滑窗的训练成功率，含探索风险；收敛轮次定义为滑窗首次达到VI评估成功率90%的轮次。随机场景未达到该阈值时记录null，不把它改写为已收敛。

## 三、实机控制、双模定位与实时可视化

### 3.1 串口与控制协议

串口500000 baud，读超时0.01秒。下行帧为32字节：帧头BB 1D、功能F3、两份相同13字节order、64 00、1字节累加校验和。order包含00、命令码、序号及参数，不足13字节补零。多字节数使用小端编码，序号模127递增；_command_lock保护序号生成和入队。写线程重复最近命令，依赖设备按序号去重，不能将重复帧理解为多次位移。

| 接口 | 命令码与参数 | 控制作用 |
|---|---|---|
| vision_mode(3) | 0E；mode=3 | 启用视觉定位模式 |
| speed(30) | 02；int16速度 | 低速30cm/s |
| takeoff(80) | 00；int16高度、50、0 | 起飞至80cm |
| forward/back/left/right(50) | 05；方向1/2/3/4、int16距离 | 按机身坐标移动50cm |
| land() | FE；参数0 | 安全降落 |

连接后依次vision_mode、speed、takeoff，起飞等待至少5秒。每步位移后等待settle_sec（默认3秒）再读取位置。到G/H、异常或Ctrl+C均进入finally，先land再shutdown；串口异常时清理仍会尝试，但不能保证通信中断后无人机必然收到降落命令，现场仍需遥控接管。

### 3.2 AprilTag优先与轨迹兜底

每次动作后调用一次 get_position()。控制器在该调用内部轮询 st.thead_local_read.rdp.get_vision()，去除重复缓存对象，筛选 flag & 0x10 有效且标签已映射的新帧。以动作推算格为参考，曼哈顿距离不超过 1 格时接纳校正，距离为 2 格时要求同一标签连续 3 帧确认，更远的观测被拒绝。没有获准校正时使用 Trajectory 状态。对象去重不能判断设备时间戳或通信延迟，无有效标签时仍可能积累开环误差。

### 3.3 打滑与边界

hold策略先按三向等概率采样，越界则不发运动指令、状态不变，与Gym一致。resample先删除会越界的动作，再在剩余动作中均匀选择，等价于说明文档的拒绝重采样。例：左上角意图向前时，hold得到左越界原地、前、右各1/3；resample中前和右各1/2，不再原地。两者是不同的MDP，不能用hold训练指标直接保证resample效果。默认hold以保持训练与执行一致。

4×4 采样器同步forward_steps=3−r、back_steps=r、right_steps=3−c、left_steps=c，保证两对计数和均为3。8×8 的两对计数和均为7。边界检查约束逻辑网格，实际漂移需通过现场留空与视觉反馈处理。实机打滑由软件对方向随机采样实现。

### 3.4 实时可视化

Matplotlib窗口区分S/F/H/G配色，橙色高亮当前位置，以箭头展示历史轨迹，并显示步数、意图/实际动作、AprilTag或Trajectory来源以及终点/冰洞状态。无头模式输出PNG与GIF，适用于助教无无人机复现。

## 四、实验结果与深入分析

### 4.1 实验协议与完整结果

环境：Python 3.12.7、NumPy 1.26.4、Matplotlib 3.9.2、Gymnasium 1.4.0、pyserial 3.5。单种子模型训练种子42，每模型评估3000轮。五种子实验固定上述模型，使用独立评估种子[0,1,2,3,42]，每组2500轮、最多100步，纯NumPy向量化按相同转移规则运行，共12种组合×12500轮。

下表均值±标准差使用5组样本标准差（ddof=1）；成功率单位为%，成功平均步数只在成功回合上统计，平均回报包括失败和超时。五种子仅测评估环境随机性，未重训五套模型，不能支持训练稳定性、显著优越或方差缩减的统计结论。确定性场景标准差为0是固定策略和转移的结果。
''']
    parts.append('| 场景/算法 | 单种子成功率% | 成功步数 | 平均回报 |\n|---|---|---|---|')
    for mode,results in single['results'].items():
        for algo,m in results.items():parts.append(f"| {mode}/{algo} | {m['success_rate']*100:.2f} | {m['mean_success_steps']:.2f} | {m['mean_return']:.4f} |")
    parts.append('\n| 场景/算法 | 五种子成功率% | 成功步数 | 平均回报 |\n|---|---|---|---|')
    for mode,results in multi['results'].items():
        for algo,m in results.items():
            vals=[]
            for metric in ('success_rate','mean_success_steps','mean_return'):
                x=m['aggregate'][metric];scale=100 if metric=='success_rate' else 1
                vals.append(f"{x['mean']*scale:.3f} ± {x['std']*scale:.3f}")
            parts.append(f"| {mode}/{algo} | {' | '.join(vals)} |")
    parts.append('''
### 4.2 学习曲线与策略

确定性四算法均100%成功、6步到达终点。随机环境的单种子三种TD成功率72.53%—73.97%，远高于随机策略1.30%；VI样本成功率73.73%。Q-Learning略高于VI的样本成功率不表示超过理论最优：VI优化无限时域折扣回报，评价是100步内成功率，目标不同且有抽样误差。

SARSA把未来探索动作纳入价值目标，理论上会降低靠近冰洞路径的价值；Q-Learning假设后续选择贪心动作，可能在探索期更冒险。本实验没有统计边缘访问率或分训练种子风险，不能据成功率排序断言SARSA已学到更安全路径。进一步可记录训练掉洞率、到冰洞的最小距离和多次重训置信区间。

随机滑移下奖励只在终点出现，早期探索很难成功，价值要沿多个前驱状态逐步传播。Expected SARSA对下一动作取期望减少动作抽样方差，却保留转移随机性和稀疏奖励问题；此次它的成功率没有超过Q-Learning，说明降方差并不自动等于更高有限预算成绩。
''')
    count=0
    for mode in ('deterministic','stochastic','weighted'):
        for suffix,desc in [('learning','训练滑窗成功率'),('success','单种子评估成功率'),('q_learning_policy','Q-Learning策略与价值')]:
            count+=1;parts.append(f'\n![图{count} {mode}：{desc}](../artifacts/figures/{mode}_{suffix}.png)\n')
    for algo in ('sarsa','expected_sarsa','value_iteration'):
        count+=1;parts.append(f'\n![图{count} stochastic：{algo}策略与价值](../artifacts/figures/stochastic_{algo}_policy.png)\n')
    parts.append('''
### 4.3 Weighted改进的实证边界

Weighted四种算法均选择6步路径，平均回报0.94=1−6×0.01，表明所选轨迹未穿越额外收费格6和10；相对未加权基线没有缩短步数，因为基线已达到6步下界。因此实证支持“保留最短成功路径并避开配置代价”，不支持“显著提高成功率或缩短路径”。若要证明对绕路的改善，应增加同样终点回报但存在更长安全路径的受控地图，以及权重消融和路径总代价比较。

### 4.4 可扩展性与实机误差

16×4的Q表仅64个值，易核对且无需GPU。大网格与连续姿态速度会令离散状态爆炸；DQN可用神经网络近似动作价值，Double DQN分离动作选择与评价以缓解最大化过估计，但不能保证解决所有环境中的估计偏差。连续推力和姿态控制可考虑PPO等策略梯度方法；本项目未实现这些扩展，不能将其列为已验证成果。

低速步进可减少急加速引入的位移误差，稳定等待后AprilTag反馈可纠正逻辑状态。4×4 仿真未量化硬件漂移改善，8×8 实机观测见第六节。后续应记录每步实际厘米误差、识别率、帧延迟，并与纯轨迹推算做相同场地对照。100步上限还意味着策略绕行会有超时损失，需要同时比较成功率与成功步数。
''')
    for mode in ('deterministic','stochastic'):
        count+=1;parts.append(f'\n![图{count} {mode}：Mock飞行轨迹，非实机照片](../artifacts/figures/demo_{mode}.png)\n')
    parts.append(extension_results(single, large, count))
    parts.append('''
## 五、遇到的问题与解决办法

| 工程问题 | 根因与处理 | 验证及剩余限制 |
|---|---|---|
| 初始SDK模板无法移动 | 原方法仅TODO；合入用户提供完整协议，vision_mode加锁，并兼容传入q_write或构造后赋值 | 对vision/speed/takeoff/四方向/land逐字节校验32字节完整帧，实飞见第六节 |
| 串口退出线程隐患 | ThreadLocal类属性exit_queue被读写线程共享；改为每实例单独Queue | Mock串口真实启动两线程，退出后均不存活且串口关闭 |
| AprilTag漏检与缓存重复 | 同一缓存对象不代表新观测；有效标志、映射及对象去重后采用视觉，否则轨迹兜底 | 测试有效标签、失效标志、未知标签和重复读取；延迟帧仍需时间戳 |
| 边界转移定义不一致 | 说明文档resample改变边界概率；显式分离hold/resample，默认与训练一致 | 遍历16状态与4动作检查不越界及计数不变量 |
| 风扰、漂移与退出保护 | 采用低速、稳定等待、标签校正及finally降落后关闭串口 | 正常流程、异常、Ctrl+C通过Mock测试；风扰控制效果尚待硬件测量 |

## 六、实机飞行演示记录

### 6.1 2026-12-29 实验室标定与飞行

使用 tags_8x8.json。手托无人机在 35–50 cm 高度逐格标定，64/64 格通过。映射由起点标签 327 对应状态 0，直到终点标签 180 对应状态 63，完整标签清单见映射文件。机头朝地图行号增加方向。

| 记录项 | 8×8 Deterministic 实测 | 8×8 Stochastic 实测 |
|---|---|---|
| 串口 | COM9 | COM9 |
| 步进参数 | step=50 cm | step_x=55 cm，step_y=50 cm |
| 起飞高度 | 80 cm | 80 cm |
| 速度与每步稳定等待 | 30 cm/s，3.5 s | 30 cm/s，3.5 s |
| 策略与滑移种子 | 确定性执行 | Value Iteration，seed=454 |
| 终态与步数 | 63(G)，14 步直达 | 63(G)，18 步到达 |
| AprilTag 命中/飞行步数 | 0/14（0.0%） | 0/18（0.0%） |
| 定位与落点 | Trajectory 全程稳定，飞行与落点表现优秀 | Trajectory 定位，横向与终点对齐，纵向过冲约 18 cm |

电脑端终态和轨迹来自动作序列推算，落点表现来自现场观察。命中率按采用标签定位的步数计算。

### 6.2 实测问题与改进

**斜向跳变。** 飞行循环曾在同一步双读 get_position()，两次视觉读取可能选取不同状态，在面板上形成对角线跳变。改为单次权威读取，并加入曼哈顿门限去抖后，两次实飞均未再出现这种跳变。

**飞行高度与 AprilTag。** 手托 35–50 cm 逐格标定为 64/64，80 cm 飞行时两场景的标签命中率均为 0%。手托逐格覆盖与飞行按步命中的采样条件不同。建议下一轮在 55 cm 高度复测，分别记录有效视觉帧和最终用于定位的步数。

**横纵位移不对称。** Stochastic 实飞采用 55 cm 横向步进与 50 cm 纵向步进，横向对齐而纵向过冲约 18 cm。下一轮可用 --step-x-cm 55 --step-y-cm 47 复测纵向落点。

**航向基准缺失。** 起飞阶段未收到 Fh0cBase 航向帧，控制器无法建立初始航向参考，长程飞行仍出现自然偏航。后续可记录起飞窗口内的航向帧到达时间，再验证启用航向微纠时的落点。

[截图框：Deterministic 实机飞行与电脑实时位置同框图]

[截图框：Stochastic 实机飞行与电脑实时位置同框图]

## 七、代码结构与一键复现

| 目录 | 核对内容 |
|---|---|
| envs/ | FrozenLake兼容封装、代价奖励、边界采样 |
| agents/ | Q-Learning、SARSA、Expected SARSA、VI |
| sdk/与drone/ | 二进制报文、串口线程、双模控制定位 |
| viz/与scripts/ | 实时面板、训练、飞行、统计和报告生成 |
| tests/ | 报文、边界、定位和串口完整流程 |
| artifacts/ | 可直接加载的Q表、JSON指标与高清图 |
| report/ | Markdown与Word双版本报告 |

在仓库根目录用Python 3.12执行：
```text
python -m pip install -r requirements.txt
python scripts/train.py
python scripts/train.py --map-size 8
python scripts/evaluate_multi_seed.py
python -m unittest discover -s tests -v
python scripts/run_flight.py --backend mock --mode deterministic --headless
python scripts/run_flight.py --backend mock --mode stochastic --headless
python scripts/build_report_markdown.py
python scripts/build_report_docx.py
```

交互窗口去掉--headless；GIF可加--save-gif artifacts/figures/demo_stochastic.gif。重新训练会更新单种子产物，应依次重新运行评估和两份报告构建，保证表格同步。

实机依据所用地图逐格标定，标签号映射至网格状态。先确认机头方向、场地边界及遥控接管，再执行 TEAMS_HANDOVER.md 中的 COM9 实测命令。

报告依据包括课程《实验内容-第16,17周.pptx》《说明文档.pdf》《第十六周-说明文档.pdf》、仓库源码、summary.json、multi_seed_summary.json、8x8_summary.json、tags_8x8.json，以及任务提供的 2026-12-29 实验室实测记录。
''')
    (ROOT/'report').mkdir(exist_ok=True)
    (ROOT/'report/实验报告.md').write_text('\n'.join(parts),encoding='utf-8')

if __name__=='__main__':main()
