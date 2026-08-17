# Multi-Lane Traffic Risk Propagation Simulator

一个用于研究与展示多车道交通冲突风险演化与传播过程的交互式 Python 仿真程序。程序提供固定三车道视野、连续车辆流入、车辆选择与人工干预、概率响应、风险计算、CSV 导出和结果图生成等功能。

## 功能

- 固定三车道视野，车辆从左侧持续进入并从右侧驶出
- 鼠标点击车辆或输入车辆 ID 进行选择
- 对选中车辆执行急刹、左变道或右变道
- 周围车辆按可调权重选择跟随制动、避让变道或暂不主动响应
- 响应车辆可继续触发后续车辆，形成纵向或跨车道风险传播
- 实时显示车辆速度、加速度、风险值和事件日志
- 导出完整车辆时序数据为 CSV
- 一键生成 5 组结果图，并同时保存 PNG 和 PDF

## 环境要求

- Python 3.10 或更高版本
- Tkinter
- Matplotlib

Windows 和 macOS 的官方 Python 通常包含 Tkinter。Ubuntu/Debian 如缺少 Tkinter，可安装：

```bash
sudo apt install python3-tk
```

安装 Python 依赖：

```bash
pip install -r requirements.txt
```

## 运行

```bash
python traffic_risk_simulator.py
```

## 界面操作

程序启动后，左侧为固定道路视野，右侧为控制面板。

1. 点击道路中的车辆，或在“车辆 ID”输入框中输入编号后选择车辆。
2. 使用“左变道”“急刹”“右变道”按钮施加人工扰动。
3. 可调整车辆流入强度、急刹减速度、急刹持续时间、制动响应权重、变道响应权重和平均反应时间。
4. “暂停/继续”用于控制仿真运行，“重置”重新初始化交通流。
5. “导出 CSV”保存从仿真开始到当前时刻的车辆状态记录。
6. “生成结果图”将当前已有记录整理为适合分析的过程图。

## 模型概要

车辆纵向状态按离散运动学更新：

```text
x(t+dt) = x(t) + v(t)dt + 0.5a(t)dt^2
v(t+dt) = max(0, v(t) + a(t)dt)
```

车辆安全距离采用反应距离与制动距离组合：

```text
d_safe = d_min + v*tau + v^2/(2*b_max)
```

对于后车与其当前有效前车，先计算实际净间距，再结合闭合速度修正安全裕度，并通过 Sigmoid 映射得到 0–1 风险值：

```text
margin = gap - d_safe - 2*max(0, v_follower - v_leader)
risk = 1 / (1 + exp(margin / sigma))
```

换道采用连续半余弦轨迹。车辆进入响应阶段后，制动、变道和暂不响应三类行为根据界面中的权重归一化后随机选择；当目标车道空间不足时，避让变道会退化为制动。

## 主要参数

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `LANE_COUNT` | 3 | 车道数 |
| `WORLD_LENGTH_M` | 300 m | 固定视野对应的道路长度 |
| `TIME_STEP_S` | 0.05 s | 仿真时间步长 |
| `CAR_LENGTH_M` | 4.5 m | 车辆长度 |
| `MAX_ACCEL_MPS2` | 2.0 m/s² | 最大加速度 |
| `MAX_BRAKE_MPS2` | 8.0 m/s² | 最大制动减速度 |
| `TIME_HEADWAY_S` | 1.25 s | 普通跟驰期望时距 |
| `MIN_GAP_M` | 5.0 m | 最小静态间距 |
| `RISK_SCALE_M` | 6.0 | 风险函数平滑参数 |
| `RISK_TRIGGER_THRESHOLD` | 0.46 | 风险响应触发阈值 |

## CSV 输出

导出的 CSV 每 0.1 s 记录一次车辆状态，字段包括：

| 字段 | 含义 |
|---|---|
| `time_s` | 仿真时间 |
| `vehicle_id` | 车辆 ID |
| `lane` | 主车道编号 |
| `lane_position` | 连续车道位置，用于表示换道过程 |
| `x_m` | 纵向位置 |
| `speed_mps` | 速度 |
| `accel_mps2` | 加速度 |
| `risk` | 当前风险值 |
| `action` | 当前动作状态 |
| `selected` | 是否为人工选中车辆 |

## 结果图

点击“生成结果图”后，程序会输出：

1. 场景最大风险和平均风险随时间变化
2. 高风险车辆风险传播曲线
3. 车辆时间—空间轨迹
4. 车辆车道—时间轨迹
5. 关键车辆速度响应曲线
6. 统计摘要 CSV

每张图同时生成 PNG 和 PDF。PNG 使用 600 dpi，PDF 为矢量格式。
