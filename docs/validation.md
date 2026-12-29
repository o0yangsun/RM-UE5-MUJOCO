# 双车仿真验收记录

本轮按工程和重装两个现有车型验收。第二阶段按要求跳过。项目未保留原始十阶段清单，以下编号对应本轮采用的工作顺序。

| 阶段 | 完成判据 | 复测入口 |
| --- | --- | --- |
| 4 重装射击 | 实际弹丸接触装甲，法向速度、命中面、重复判定正确。10 Hz 冷却和超限锁定彼此独立 | heavy_checks、match_checks |
| 5 弹药经济 | 限弹模式无弹禁射，现场和远程购弹分开结算。余额不足、封顶、等待期间战亡和结算后下单均有检查 | match_checks、UE 比赛试跑 |
| 6 场地增益 | 验证基地防御、中央区争抢、重回堡垒不刷储备、失活暂停和连续占领后基地展开 | match_checks、sync_checks |
| 7 机动对抗 | 对手开赛前等待，开赛后真实轮驱横移、折返及发射，低血量停止追击并后撤 | opponent_checks |
| 8 限时训练 | 两个储矿位分别放稳 1 秒，机械臂推动三级机构完成确认，重装两次物理命中。过期任务不能补记 | handling_checks、arm_exchange、heavy_checks、drill_checks |
| 9 训练复盘 | 采样、写入、重置与不完整末行处理，生成单文件 HTML。浏览器可拖动时间轴和点击事件 | practice_loopback、实际启动器退出后的 reports 目录 |
| 10 性能 | 工程对重装和双重装各采 625 个周期，记录 8 ms 超时数。另测 UDP 回环和 UE 窗口帧耗时 | performance、practice_loopback、UE 比赛试跑 |

## 在 Windows 上复测

1. 根据 README 编译插件、生成场地网格。退出正在占用端口的旧仿真。
2. 在仓库根目录运行 `selfcheck.cmd`，包括上述功能测试。测试会设置可复现的初始场景，夹爪和弹丸之后由仿真驱动。
3. 使用已安装依赖的 Python 执行 `python verify/performance.py`。此测试单独记录机器性能，避免设备性能差异影响功能测试。
4. 执行下列命令。试跑自动开局、下单并等待 10 发到账，然后发射一次，检查弹量和任务编号，退出后查看生成的复盘。两次命中任务的成功判定由 heavy_checks 独立覆盖。

```powershell
python tools/run_rm.py --trial --fast --skip-intro --competition --player-vehicle heavy_42mm --opponent-vehicle engineer_v27 --opponent-mode sparring --drill hits
```

## 验收边界

- 车辆、能量单元和机械臂采用简化物理。未用实车测力、实弹或本轮新采集的控制器数据校准。
- 场地区域按图 5-23 近似。固定训练车道内的对手读取仿真状态，未包含视觉识别或全场路径规划。
- 复盘按 10 Hz 保存数值轨迹。间隔内的短暂变化可能不显示。正常关闭 UE 后生成报告，强制结束启动器可能无法生成。
- 短时负载测试与 UE 窗口测试分别测量，不能据此推断所有硬件或整场七分钟比赛的帧率。
