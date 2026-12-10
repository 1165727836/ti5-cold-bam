六款 51∶1 关节模组 · 冷态 BAM 实机辨识数据
整理日期  2026-12-10

数据范围
六台，每台三个额外配重档、每档 16 条，共 288 条实机正式试次。每台 24 条拟合、24 条独立验证，共 144/144 条。72 条抬升试次同时包含主动抬升段与 15 s 撤力释放段，已计入 288 条。
从各台 hardware 记录筛选 source=hardware、stage=active、status=complete、cleanup=restored；再按输出轴原始计数、电流标度、时钟、工作计数器、阶段顺序和撤力事件逐条复核。samples.csv 与 manifest.json 保留原始字节。

辨识入口
trials.csv 每行一条试验，samples_path 和 manifest_path 均相对于本包根目录。包含型号、额外配重、片中心半径、方向、轮次、fit/validation、工况版本、限流与电容状态、指令峰值、实际释放起始角、样本行数及 SHA-256。时间列 started_utc / ended_utc 使用 UTC。
各机型目录下的“测试条件.txt”列出配重及试次间变化；conditions.json 供程序读取。reference.json 为有效下垂零点，nameplate.jpg 为本机铭牌。每个型号的 index.json 中，folder 相对于该 index.json 所在目录。hardware/ 子目录名保留原始试次编号和 UTC 时间。
每档 1–8 条为第一轮 fit，9–16 条为第二轮 validation。按整条试次划分。每轮依次为往复抬落、复合正弦、扫频正弦、抬升释放，每种曲线两个方向。单条方向以 sign 为准。配重质量指安装在臂上的额外总质量。

原始信号和时间
q_relative_rad 为相对下垂参考的输出轴实测角度（rad），velocity_rad_s 为输出轴实测角速度（rad/s），current_A 为有符号反馈电流（A）。q_command_rad、velocity_command_rad_s 是主动阶段指令。current_permille 乘以 manifest.drive.current_scale_mA / 1e6 得到 A。反馈力矩字段 torque_permille 由驱动报告，Keff 辨识使用 current_A。温度与连续母线电压未采集，冷态表示试验方案，实际绕组温度未知。
原始时钟单位 ns。沿用原方法时，主动段选择 phase 为 entry/body/exit，以 (tx_ns + rx_ns) / 2 为时刻；被动段选择 release，以 rx_ns 为时刻。每个分析段独立减去起始时间，保留真实采样间隔。t_s 只在部分阶段累计，不宜当整条试次时间轴。release_transition、top_hold、reacquire 和 return_from_release 是独立阶段。释放段的指令字段为空；release.start_rx_ns 是驱动已去使能且反馈电流进入零带的首帧，release.start_q_rad 为实测起始角。
逐条驱动设定、读回限值及当前采样标度见 manifest.json。release_speed_limit_rad_s 为被动观测判停限值，drive_max_motor_speed_rpm 是电机端的驱动设置。current_A 是实际电流；寄存器 Kt 是电机侧输入，输出轴的有效转矩系数需另外辨识。
现场所说的 50/30/20 cm 是输出轴中心到配重片中心的距离。摆臂总长略长，未单独登记。RI100-120 含螺栓质量 6.1 kg 为现场估计，其他五台裸摆臂质量未独立称量。带臂数据直接约束组合惯量和一阶质量矩；将裸臂质量、质心或裸模组惯量分开解释时需要相应的独立信息。原始 profile 中 synthetic_ 开头的字段仅用于仿真。
外接母线电容按现场装配记录标记。RI100-120 的 0 kg、3 kg 和 6 kg 第 1–2 条为 0，6 kg 第 3–16 条及后续五台全部为 1。0/1 表示未接/已接，并非连续电气测量。

读取示例（Python 标准库，从解压后的包根目录运行）
    import csv
    from pathlib import Path
    root = Path.cwd()
    with (root / 'trials.csv').open(encoding='utf-8-sig', newline='') as f:
        selected = [r for r in csv.DictReader(f) if r['model'] == 'ri40_52_51' and r['role'] == 'fit']
    with (root / selected[0]['samples_path']).open(newline='') as f:
        first_sample = next(csv.DictReader(f))

在原项目的辨识环境中，也可调用 motor_lab.bam_ethercat_lab.review.load_segments(型号目录下的 index.json 路径)。该入口按既有方法为每台生成 48 段主动数据与 12 段释放数据；其输出包含重采样数组，包中的 CSV 保持原始采样。
包内校验：在本目录运行 sha256sum -c SHA256SUMS。
