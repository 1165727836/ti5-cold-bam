# 六台 TI5 关节模组的冷态 BAM 辨识

本仓库提供六台 51∶1 模组的 EtherCAT 实机数据、采集程序、MuJoCo 拟合代码和已完成的辨识结果。每台用专用摆臂测三个配重档，每档 16 条，共 288 条完整试次、2,308,491 行采样。数据采于 2026 年 12 月。

| 模组 | 片中心距轴心 | 额外配重（kg） | 现场条件 | 实测与精调预测（每图 16 条） |
|---|---:|---|---|---|
| RI100-120 | 50 cm | 0、3、6 | [测试条件](data/ri100_120_51/测试条件.txt) | [拟合图](results/拟合曲线/ri100_120_51.png) |
| RI80-97 | 50 cm | 0、3、6 | [测试条件](data/ri80_97_51/测试条件.txt) | [拟合图](results/拟合曲线/ri80_97_51.png) |
| RI70-80 | 50 cm | 0、1.75、3 | [测试条件](data/ri70_80_51/测试条件.txt) | [拟合图](results/拟合曲线/ri70_80_51.png) |
| RI60-70 | 50 cm | 0、1、1.75 | [测试条件](data/ri60_70_51/测试条件.txt) | [拟合图](results/拟合曲线/ri60_70_51.png) |
| RI50-60 | 20 cm | 0、1、1.75 | [测试条件](data/ri50_60_51/测试条件.txt) | [拟合图](results/拟合曲线/ri50_60_51.png) |
| RI40-52 | 30 cm | 0、1、1.25 | [测试条件](data/ri40_52_51/测试条件.txt) | [拟合图](results/拟合曲线/ri40_52_51.png) |

0 kg 表示已装摆臂、无额外配重。PNG 在同一面板叠加三档配重。PDF 每台每档单独一页，实线为实测输出角度，虚线为精调预测。[逐配重 18 页曲线](results/拟合曲线/六台模组_逐配重16条拟合曲线.pdf)

## 浏览实验与结果

- 采集顺序、原始信号、释放定义和逐试次工况见[测试方法](docs/testing.md)和[试次索引](data/trials.csv)。原始 CSV 和对应的 manifest 按型号和试次存放。
- 六个参数的定义、训练与验证划分、优化算法、几何假设和复现命令见[拟合方法](docs/fitting.md)。
- 查数可用[参数表](results/parameters.csv)、[误差总表](results/scores.csv)和[按负载及阶段分组的误差](results/scores_by_load_phase.csv)。完整分析见[辨识报告](results/六台关节模组_冷态BAM辨识报告.pdf)。

## 快速复现

从仓库根目录运行。校验数据只用 Python 标准库。拟合使用 Linux、Python 3.11 和固定版本的科学计算依赖，全程离线回放实测电流。

```bash
python3 tools/verify_dataset.py
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m motor_lab.bam_ethercat_lab.fit_campaign data/ri70_80_51 runs/refit --plates-json results/plates.json
```

新结果在 `runs/refit/ri70_80_51/`，归档结果在 `results/ri70_80_51/`。每个型号都可以单独复算。重画图和完整报告的命令在[拟合方法](docs/fitting.md)。

代码取自 TI5 电机实验项目，保留[原项目 Apache-2.0 代码许可证](LICENSE)。本次共享的数据、现场照片和辨识报告未单独指定开放许可。
