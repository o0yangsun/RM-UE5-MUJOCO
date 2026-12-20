# RM-UE5-MUJOCO

**RoboMaster 2027 · UE 5.7 rendering · MuJoCo physics**

面向 RMUC 工程车操控和科技核心装配训练的联合仿真工程。UE 负责渲染、相机与交互界面，MuJoCo 负责底盘、机械臂、场地机构和能量单元的物理状态。

![Engineering robot](docs/public/vehicle.png)

## 功能

- RMUC 2027 场地，基地护甲、能量机关、前哨站、补给站与双侧科技核心。
- 工程（V27）全向底盘、六轴机械臂及双目相机，重装四轮底盘、鼠标偏航俯仰云台和 42 mm 弹丸。
- Feetech 串行控制器接入，J1–J6 姿态跟随；G 键控制夹爪。
- P 键一键训练供矿，随机朝上或朝下的装配口，夹爪夹持圆柱中段。
- 双侧科技核心支持物理插入、受力抬升、P/Q 旋转、装配确认、回收和成功次数统计。
- 科技核心的半扇灯、侧灯和装配柱灯随装配阶段独立闪烁，红蓝双方使用独立状态。
- 双车装甲板命中、血量、发射热量、基地及前哨站血量、伤害、击毁和胜负计分。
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

J1–J4 按 V27 HTML 中的固件软限位转换到 CAD 关节坐标。J5 扩展至 ±90°，J6 支持连续旋转，串口输入在编码器跨越零点时累积角度。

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
| C | 确认已完成的科技核心装配 |
| Shift+U | 空载机构动作演示 |
| B / N / U | 基地展开 / 前哨停止 / 补给释放 |
| Enter / T | 跳过进场或开始计时 / 重置 |
| F1 | 查看仿真内按键定义 |

![Control reference](docs/public/controls.png)

![Training cell grasp](docs/public/grip.png)

![Technology core](docs/public/core.png)

## 科技核心装配训练

1. 通过 Tab 选择对应科技核心，F 进入工作位，Shift+F 切换一级至三级难度，等待 HUD 提示可插入。
2. 抓取资源站能量单元，或按 P 获取随机开口方向的训练单元。将空心端对准装配柱，沿柱轴实际推入约 100 mm，直到 HUD 显示 SEATED。
3. 一级直接完成插入；二级继续用机械臂带动单元抬升 150 mm；三级再带动 P 轴上翻 90°，沿面盘 Q 轴旋转至 +30°，保持约 2 秒。
4. 按 G 释放夹爪，再按 C 确认。装配到位才会自动回收单元并增加成功次数；提前确认、反向插入、脱落或抽出均无法计数。

训练沿用之前的 150 mm 抬升行程，三级 Q 目标固定为视频中的 +30°。物理模型通过开口、插销和滑动/旋转关节执行接触仿真，完全插入后采用可受力、可拔出的软约束近似磁性固定。半扇灯的流水、1 Hz 与 3 Hz 闪烁、Q 轴目标指示与绿色对准灯参考 2027 规则手册表 5-13。正式比赛的四级双侧同步与裁判交互卡尚待接入。

## 重装训练

在车辆配置界面选择“重装（42 mm）”，可作为操作车辆或对方训练车辆。重装与工程可以混合出场。

双车同场时，可选择性能优先画质（45 FPS 上限）。动态场地与重装模型使用索引网格，物理仿真平时使用 4 ms 步长，弹丸飞行或 P 键训练单元被夹持时自动使用 2 ms 步长。

![Heavy 42 mm vehicle](docs/public/heavy.png)

[发射时的第一人称视角](docs/public/heavy_fire.png)

| 操作 | 功能 |
| --- | --- |
| WASD / Q E / Shift | 全向底盘移动、转向与加速 |
| 移动鼠标 / 按住右键 | 偏航俯仰瞄准 / 降低灵敏度精瞄 |
| 1 / 2，随后 [ ] | 偏航、俯仰微调 |
| 鼠标左键 | 发射 42 mm 球形弹丸 |
| H / V | 云台回中 / 瞄准、跟随及观察视角 |

弹丸由 MuJoCo 按重力和接触积分，并通过装甲板的受击面判定命中。参考 2027 规则手册表 5-1、5-2，42 mm 弹丸有效法向速度须大于 8 m/s，伤害为 200 HP，同一装甲板两次识别的最小时间间隔为 200 ms。重装初始 HP 600（已安装发射机构训练配置），工程初始 HP 400，基地 HP 10000、前哨站 HP 1000。HUD 显示红蓝双方血量、伤害、击毁、控制得分和热量。基地被击毁或计时结束时按训练裁判规则判定胜负。

发射速度 16 m/s、相邻发射间隔 0.30 s、俯仰范围 −15° 至 +35° 为训练参数。车辆装甲板尺寸与位置是根据现有模型设置的近似值。当前比赛计分支持双车、前哨控制、基地护盾、科技核心收益和三级防御，完整参赛阵容、复活、其他占领区域与裁判系统仍需扩展。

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

现有项目支持工程和重装两种车型。其他车型需新增对应的物理控制适配器和 UE 模型绑定。P 键供矿采用稳定的临时夹持辅助，正式资源站单元保持物理接触抓取。

项目原创代码采用 MIT 许可；场地、模型和 UE 等第三方内容适用各自的权利及许可条件。详见 LICENSE 与资产说明。
