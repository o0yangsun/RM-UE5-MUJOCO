# RM-UE5-MUJOCO

**RoboMaster 2027 · UE 5.7 rendering · MuJoCo physics**

面向 RMUC 工程车操控和科技核心装配训练的联合仿真工程。UE 负责渲染、相机与交互界面，MuJoCo 负责底盘、机械臂、场地机构和能量单元的物理状态。

![Engineering robot](docs/public/vehicle.png)

## 功能

- RMUC 2027 场地，基地护甲、能量机关、前哨站、补给站与双侧科技核心。
- V27 工程车全向底盘、六轴机械臂及双目相机。
- Feetech 串行控制器接入，J1–J6 姿态跟随；G 键控制夹爪。
- P 键一键训练供矿，夹爪夹持圆柱中段，张开后释放。
- 进场动画、车辆配置、画质与相机选择、按键说明。
- 125 Hz 本地 UDP 位姿传输，渲染和物理分离。

## Windows 运行

需要 Unreal Engine **5.7**、Visual Studio C++ 构建工具、Windows SDK 和 Python 3.11（包含 Tk）。

在仓库根目录建立环境：

    python -m venv .venv
    .venv\Scripts\python.exe -m pip install -r requirements.txt

如果 UE 不在自动识别的位置，设置环境变量 RM_UE_EDITOR 为 UnrealEditor.exe 的完整路径，或者给 tools/run_rm.py 传入 --ue。

首次编译和生成场地机构网格：

    .venv\Scripts\python.exe tools/build_ue.py
    .venv\Scripts\python.exe tools/bake_field.py

双击 RunRM.cmd 打开车辆配置与按键查看页面，选择控制方式后进入场地。RunRM_Controller.cmd 默认选择实物控制器，RunRM_Fast.cmd 默认选择性能优先。加 --direct 可直接启动。

![Arena introduction](docs/public/intro.png)

## 控制器

首次使用，请复制 bridge/controller.example.json 为 bridge/controller.json，将 port 改为实际串口；将控制器放在收纳参考姿态后标定：

    .venv\Scripts\python.exe bridge/feetech_input.py --port COM3 --calibrate bridge/controller.json

标定文件仅保留在本地。控制器只读取编码器，仿真不向实物舵机写入运动指令。J1、J2、J4、J6 方向已经针对当前控制器反转。G 键开合夹爪，J7 读数只用于诊断。

## 主要操作

| 按键 | 功能 |
| --- | --- |
| WASD / Q E | 底盘移动 / 旋转 |
| Shift + WASD | 加速 |
| G / P | 夹爪开合 / 生成训练能量单元 |
| 1–6 / [ ] | 键盘模式选择、调节机械臂关节 |
| V / M | 车辆相机 / 场地机构视角 |
| Tab | 选红蓝方 |
| F / Shift+F | 科技核心工作位 / 难度 |
| Shift+U | 兑矿下一步骤 |
| B / N / U | 基地展开 / 前哨停止 / 补给释放 |
| Enter / T | 跳过进场或开始计时 / 重置 |
| F1 | 查看仿真内按键定义 |

![Control reference](docs/public/controls.png)

![Training cell grasp](docs/public/grip.png)

![Technology core](docs/public/core.png)

## 工程结构

| 目录 | 内容 |
| --- | --- |
| arena/ | 场地 MJCF、碰撞与原始网格 |
| assets/ | 机器人及场馆资产 |
| bridge/ | 物理仿真、协议、控制器接入 |
| config/ | 车型注册及运动学参考 |
| tools/ | 启动配置、构建、场地网格生成 |
| ue/RMUe/ | 可编译的 Unreal Engine C++ 工程、地图和资源 |
| verify/ | 数值、通信和实机回归验证 |

- [架构与车型扩展](docs/architecture.md)
- [资产来源和许可](docs/ASSETS.md)

现有项目支持工程车 V27，其他车型需新增对应的物理控制适配器和 UE 模型绑定。训练供矿使用临时夹持约束，完整装配判定和比赛裁判系统还未实现。

项目原创代码采用 MIT 许可；场地、模型和 UE 等第三方内容适用各自的权利及许可条件。详见 LICENSE 与资产说明。
