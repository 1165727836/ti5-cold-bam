# 拟合与验证

每台模组独立建输出轴侧的单自由度摆模型，同一台的三个配重档共用一套参数。令额外配重为 m、片中心距轴心为 R、配重片绕自身中心的单位质量惯量为 κ。输出轴的总惯量为 J₀ + m(R² + κ)，重力项为 (H + mR)g sin(q + δ)。驱动转矩为 K_eff i，摩擦包括库仑项 F_c 和黏性项 b。

| 参数 | 物理含义 | 单位 |
|---|---|---|
| J₀ | 模组折算到输出轴的惯量与裸摆臂绕轴惯量之和 | kg·m² |
| H | 裸摆臂含紧固件的质量与质心半径之积 | kg·m |
| F_c | 输出轴库仑摩擦幅值 | N·m |
| b | 输出轴黏性摩擦系数 | N·m·s/rad |
| K_eff | 反馈电流到输出轴有效转矩的比例 | N·m/A |
| δ | 下垂参考到重力模型的角度偏移 | rad |

各型号从 `conditions.json` 读取 R。仿真用等效刚体实现辨识出来的 J₀ 和 H；这两个量不足以独立求裸摆臂质量、质心与裸模组惯量。当前为参考几何版。3 kg 环片沿用旧台架外径 180 mm、孔径 30 mm，6 kg 为两片叠加。其余片先按点质量处理。有新实测尺寸时，可更新 κ = (D² + d²)/8（D、d 均以 m 计），在新目录重新拟合。[几何假设](../results/plate_geometry.json)

## 每次拟合怎样更新参数

1. 按整条试次划分训练与留出集合。提取主动段及释放段，各段从实测初始角度和速度开始。输出角度和速度对齐到 20 ms 网格，电流保留原采样时间，主动段用实测电流驱动，释放段用零电流。
2. 固定 δ=0，用运动样本（绝对速度大于 0.08 rad/s）的力矩平衡构造线性设计矩阵，对 J₀、H、F_c、b、K_eff 做有界最小二乘。每条试次等权，释放试次的主动与释放段各占半权。
3. 以线性解和训练数据的动量平衡候选为起点，开放 δ。优化目标是 MuJoCo 开环回放的加权角度均方误差。先以 4 ms 步长做有界非线性最小二乘、差分进化和 Powell 搜索，再以 1 ms 精调。随机种子固定为 20261210。最终在 1 ms 下比较初值和精调误差，并用 0.5 ms 复核步长敏感性。
4. 参数冻结后对留出数据作前向预测。报告角度 MAE、RMSE、最大误差和速度 RMSE。主动段和释放段分别初始化，抬升后保持、撤力切换与重新接管区间不计入拟合误差。

| 方案 | 用于更新参数 | 用于评估 |
|---|---|---|
| `repeat` 重复试次 | 三档配重各第 1–8 条，共 24 条 | 同三档各第 9–16 条，共 24 条；衡量同工况重复性 |
| `high_load` 负载外推 | 低、中两档各第 1–8 条，共 16 条 | 最高档两轮共 16 条；检验未参与拟合的配重 |

首页的拟合曲线来自 `repeat/refined`。它们支持查看同一工况下的吻合程度。评估跨负载能力应单独查看 `high_load/refined/held`，尤其是 RI80-97 和 RI60-70，其最高配重留出误差较大。[误差总表](../results/scores.csv)

## 复现六台并重新出图

在仓库根目录激活安装好根目录依赖的 Python 3.11 环境。原版中文报告在 Ubuntu 使用 `fonts-droid-fallback` 字体包。下面的 `runs/all` 和 `runs/curves` 应为新的输出位置。

```bash
set -e
mkdir -p runs/all
cp results/plate_geometry.json runs/all/
for model in data/ri*; do
  python -m motor_lab.bam_ethercat_lab.fit_campaign "$model" runs/all --plates-json results/plates.json
done
python -m motor_lab.bam_ethercat_lab.report_campaign data runs/all
python -m motor_lab.bam_ethercat_lab.plot_trials --data data --results runs/all --out runs/curves
```

只想从归档参数重画六台的 16 条曲线，可以直接运行下行。绘图程序会逐段核对回放 RMSE 和归档数值。

```bash
python -m motor_lab.bam_ethercat_lab.plot_trials --data data --results results --out runs/curves
```

每台的 `result.json` 含两套数据划分下的初值、精调参数、搜索边界和得分。`segments.csv` 为逐段误差，`payload_*kg.xml` 为三档配重对应的重复试次拟合模型。
