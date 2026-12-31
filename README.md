# 灵巧手三维仿真与姿态控制平台

一个基于 **Python + PyQt5 + pyqtgraph.opengl** 的桌面端五指灵巧手 7 自由度实时仿真项目。项目以机械手掌、关节、指骨和指尖为主要渲染元素，可通过滑块实时调整关节角度，并提供多种预设姿态、视角切换、网格和坐标轴开关。

> 场景比例与运动学均为演示用途的简化模型，不代表某款实体机械手的精确尺寸、限位、动力学或硬件协议。

## 功能概览

- **7 自由度实时控制**
  - 小拇指弯曲
  - 无名指弯曲
  - 中指弯曲
  - 食指弯曲
  - 大拇指旋转
  - 大拇指弯曲关节 2
  - 大拇指弯曲关节 1
- **实时 3D 模型更新**：调整滑块后立即重新计算关节坐标并刷新模型。
- **现代化深色控制界面**：信息卡片、滑块状态、姿态操作区和场景工具栏。
- **姿态预设**：张开、握拳、捏取、指向。
- **随机姿态与归零**：快速生成测试姿态或恢复初始状态。
- **视图控制**：透视、俯视、正面视角快速切换。
- **场景辅助**：网格与坐标轴显示开关。
- **简化运动学**：普通四指采用 MCP/PIP/DIP 级联弯曲分配；大拇指采用旋转与两段屈曲组合。
- **可扩展结构**：界面、运动学、网格生成和渲染部件相对独立，便于替换为硬件 SDK 或 URDF 数据。

## 运行效果

主界面分为左侧控制面板和右侧 OpenGL 视口：

- 左侧可调节 7 个关节角度，并切换预设姿态。
- 中央右侧可旋转、缩放和平移 3D 场景。
- 顶部工具栏可切换视角及辅助元素。
- 底部状态区显示 7 个自由度的平均角度。

## 环境要求

### 推荐环境

- Windows 10 / Windows 11（x64）
- Linux 桌面发行版（x64，需桌面会话和 OpenGL 支持）
- Python 3.9–3.12（推荐；源码运行建议 Python 3.10 或更高版本）
- 支持桌面 OpenGL 的显卡及驱动
- 至少 4 GB 内存
- 建议屏幕分辨率不低于 `1280 × 800`

### 核心依赖

- `PyQt5`：桌面界面与控件
- `pyqtgraph`：2D/3D 场景与网格渲染
- `numpy`：向向量、旋转矩阵和运动学计算

## 快速复现

### 1. 克隆项目

```powershell
git clone https://github.com/dzh-gitcode/Five-finger-dexterous-hand-simulation.git
cd Five-finger-dexterous-hand-simulation
```

若尚未使用 Git，也可直接下载 ZIP 并解压到任意目录。

### 2. 创建虚拟环境

在项目根目录执行：

```powershell
py -3.10 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
```

如果 PowerShell 阻止激活脚本，先执行：

```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
.\.venv\Scripts\Activate.ps1
```

### 3. 安装依赖

推荐使用项目提供的依赖清单：

```powershell
python -m pip install -r requirements.txt
```

也可手动安装：

```powershell
python -m pip install PyQt5 numpy pyqtgraph
```

### 4. 启动仿真

```powershell
python Dexterous_Hand_Simulation.py
```

启动后应打开一个约 `1300 × 850` 的窗口，并看到深色科技风控制面板和中央三维机械手。

## 下载预构建 Release

在 GitHub Releases 页面下载对应系统的压缩包：

- `Dexterous-Hand-Simulation-Windows-x64.zip`
- `Dexterous-Hand-Simulation-Linux-x64.zip`

### Windows

解压 ZIP 后双击运行 `Dexterous_Hand_Simulation.exe`。首次运行若被 SmartScreen 阻止，可确认发布者与文件来源后选择“仍要运行”。

### Linux

解压后赋予可执行权限并启动：

```bash
unzip Dexterous-Hand-Simulation-Linux-x64.zip
chmod +x Dexterous_Hand_Simulation
./Dexterous_Hand_Simulation
```

Ubuntu/Debian 若缺少运行库，可安装：

```bash
sudo apt update
sudo apt install -y libgl1 libegl1 libxcb-cursor0
```

Linux 源码运行

```bash
sudo apt update
sudo apt install -y python3 python3-venv python3-pip libgl1 libegl1 libxcb-cursor0
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
python Dexterous_Hand_Simulation.py
```

## 使用说明

1. 拖动左侧滑块，模型会实时更新。
2. 单击预设姿态按钮快速切换手型。
3. 在右侧视口中拖动鼠标旋转视角，滚动鼠标滚轮缩放。
4. 使用 `透视`、`俯视`、`正面` 按钮切换固定视角。
5. 使用 `坐标轴` 和 `网格` 开关控制辅助元素。
6. 单击 `随机姿态` 可快速生成测试姿态。
7. 单击 `全部归零` 可恢复四指与拇指为零角度。

## 项目结构

```text
Five-finger-dexterous-hand-simulation/
├── Dexterous_Hand_Simulation.py  # 主程序、UI、运动学与渲染
├── requirements.txt              # Python 依赖约束
├── README.md                     # 项目说明与复现文档
├── LICENSE                       # MIT 开源许可证
└── .gitignore                    # Git 忽略规则
```

## 核心技术说明

### 坐标与比例

项目中的尺寸单位按米解释但主要用于保持模型比例，例如：

- 四指近、中、远节长度：约 `40 mm / 25 mm / 22 mm`
- 手掌长度与宽度：约 `88 mm / 70 mm`
- 所有角度均以度为输入单位，内部转换为弧度参与计算

### 普通四指运动学

普通手指采用关节角按比例级联分配：

```text
MCP = bend_angle × 0.50
PIP = bend_angle × 0.60
DIP = bend_angle × 0.45
```

坐标由绕 Z/Y 轴旋转和局部向量平移计算得到。

### 大拇指运动学

大拇指包含旋转、弯曲 2 和弯曲 1 共三个自由度，由基座姿态、旋转矩阵和两段指骨向量组合得到最终关节位置。

## 常见问题

### 启动时提示没有 OpenGL

- 更新显卡驱动。
- 确认已安装显卡厂商或系统提供的桌面 OpenGL 支持。
- 使用独立显卡运行程序，不要只在兼容 GPU 上运行。
- 虚拟机或远程桌面环境可能无法直接使用硬件 OpenGL，可尝试启用软件 OpenGL 或改用本地桌面。

### 黑屏或模型不可见

- 检查是否安装了与 Python 位数匹配的依赖。
- 更新显卡驱动并重启计算机。
- 使用透视视角或拖动鼠标重新定位相机。
- 确认没有同时运行多个冲突的 Qt 版本。

### 启动时报 `No module named ...`

确认虚拟环境已激活，再重新安装依赖：

```powershell
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

可用以下命令确认当前解释器：

```powershell
python -c "import sys; print(sys.executable)"
```

### 想接入真实机械手

当前项目未直接发送串口、CAN 或 ROS 指令。接入真实设备时建议：

1. 在 `_on_slider_change()` 中保留角度状态回调。
2. 将角度映射为实体关节标定范围。
3. 加入限位、零点、方向及速度约束。
4. 将硬件通信封装为独立模块，再由滑块或预设按钮触发。
5. 上线前先在低速度、低扭矩模式下联调。

## 开发建议

- 修改关节长度或比例时，重点检查 `_get_bases()`、`_calculate_kinematics()` 和 `_update_3d_hand_model()`。
- 修改三维模型时，可复用 `_get_sphere_mesh()`、`_get_cylinder_mesh()` 和 `_get_rounded_palm_mesh()`。
- 若需要引入真实产品尺寸，建议将尺寸、限位和零点参数集中到配置类或 JSON 文件。
- 若需要硬件控制，建议先实现一个统一的 `HandInterface`，再提供仿真与实体后端。

## 开源与贡献

欢迎提交 Issue、功能建议和 Pull Request。贡献前建议：

1. 使用新分支开发。
2. 保持代码为 UTF-8 编码。
3. 不提交 `.venv`、缓存、IDE 临时文件或模型生成结果。
4. 变更运动学时附上关节坐标定义、角度正方向和必要截图。

若仓库尚未指定许可证，请发布前确认专利、署名和分发条款。仓库中提供的 `LICENSE` 已采用 MIT 许可证示例。

## 许可证

本项目采用 MIT License，详见 `LICENSE` 文件。
