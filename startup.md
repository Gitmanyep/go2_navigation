# Go2 原厂雷达与路径预览启动

**鸟鸣导航请直接看 [TAMAGO 启动指南](TAMAGO_START.md)。** 本页下文是数字键盘与 RViz 目标模式，授权时限不同。

本页在 **NoMachine 连接后的机载电脑终端**使用。默认只显示原厂体素、方向目标、路径和候选速度。只有第 5 节的 `--remote-live` 模式允许遥控器授权运动，尚未实机验收。

2026-12-23 使用的机载工程目录为 `/home/unitree/go2_session_20261220_zC4CA1`。同步文件不会自动重启运行中的进程。切换目录后请相应调整下方路径，日志保存在启动程序所在的工程目录。

## 1. 检查是否已经启动

打开机载终端，复制：

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
pgrep -af '[n]ative/runner.py|[n]ative/obstacle_runner.py|[p]hysical_keypad.py'
```

有输出表示对应程序可能已在运行，先确认它所属的目录和窗口，不要重复启动。下面三步分别使用三个终端，命令执行后保持终端打开。

## 2. 原厂雷达体素桥接

终端一：

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
./bin/go2-native --voxel --no-radar-on --no-rviz
```

终端会显示 `SOURCE` 和 `LOG`，其中 `LOG` 是本次日志目录。这个命令订阅已有原厂雷达输出，不发送雷达开机命令。机器狗上的原厂雷达需要已有输出。此前现场观察为狗趴下时体素停更，站立后恢复；具体原因尚未确认。

## 3. 路径预览与 RViz

终端二在已更新的机载工程目录使用新版默认配置。

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
./bin/go2-obstacle-preview
```

确认终端的 `SOURCE` 和 `LOG` 属于本次启动。新版默认配置使用 `ground_model=local`，RViz 标签应显示 **LOCAL GROUND**。旧的 `local/obstacle_rectangle_20261126.json` 可能缺少地面和扫掠参数，也可能保留上次定位的高度。不要直接套用旧文件。

启动后先让机器狗保持站稳。默认自动寻找附近地面，RViz 显示 `AUTO FLOOR n/3`。连续三帧确认后，等新体素显示 `connected`，即可选方向。黄球为目标，青线为参考路径。若长时间没有确认，或需修正基准，可用 **Publish Point** 点击附近与脚下连续的真实地面，避开机身和墙面。手动点选后重新选择方向。定位跳变后按提示重新点选。参见[拟合状态和路径诊断](docs/obstacle_only_preview.md#局部地面拟合状态)。

使用独立测试包时，按包内 `README.md` 启动第二、第三个终端，避免重复运行预览或键盘窗口。

## 4. 数字方向窗口

终端三：

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
source /opt/ros/noetic/setup.bash
unset ROS_HOSTNAME
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
/usr/bin/python3 scripts/physical_keypad.py
```

在方向窗口点击一下，保持焦点后按键。8 前、7 左前、9 右前、4 左、6 右、1 左后、2 后、3 右后；5 清除方向。窗口失去焦点也会清除方向。

规划器把 4 米作为方向上的期望目标。该目标不可达时，会在已观测且可达的区域选择较近临时目标。体素停更、方向失效或无可达路径时，预览保持零候选速度。

## 5. 可选的遥控器授权模式

先单独核对遥控器。在机载工程目录运行 `./bin/go2-nav remote-handoff-preview --iface eth0`。这个进程只读，原厂遥控器本身的按键功能仍可能生效。确认启动日志显示 `hold_s: 0.0`。同时短按 A+B，两个键完全松开后应出现 `tracking_requested: true`，再按任一键或拨杆后变回 false。若按键映射不符、机身状态不更新或原厂功能冲突，保持预览模式。按 Ctrl+C 退出只读进程。

**下列命令允许实机运动。** 确认原厂避障开启、机器狗已站稳、有独立停机手段且周围无人。仅在受控平地尝试。当前地面容差 20 cm 可能漏掉低矮障碍，机身包络和停止距离尚未标定。不要同时运行手动面板或其他运动程序。

用以下命令替换第 3 节的启动命令。保留第 2、4 节，等待自动地面初始化完成。必要时可手动点选地面。

```bash
./bin/go2-obstacle-preview --remote-live
```

1. 默认显示 `LIVE | MANUAL`。地面初始化完成后选方向或 RViz 目标。**每次按 A+B 前，确认机器狗当前位置周围半径 0.8 米的整圈地面安全、空旷**。两键同时按下时记录当时的有效位姿，蓝色圆固定在该位置。松开后只接受本次声明对应的新规划。撤销后清除圆，下一次重新确认。若按下时无有效位姿，保持手动。数字方向仍锁定为里程计系目标，最远 4 米，按 5 清除后可重选。
2. 摇杆归中，所有按键松开后，同时短按 A+B，再完全松开。只需一帧新数据同时检测到 A 和 B，无需长按。松开后最多等 1 秒，RViz 显示 `LIVE | MANUAL | waiting_for_plan`。切换前保持手动。原厂确认切换后可能在零速度下短暂等待新包（最多 50 ms，仍计入 1 秒）。按任意键或拨杆可取消。只有松开后开始计算、仍在有效期内的新规划通过检查，才会尝试接管。**这 1 秒内可能开始运动，无需再次按键。** 超时显示 `plan_wait_timeout`，之后即使规划恢复也不会自行接管。扫掠受阻、目标撤销或遥控器状态失效会取消等待。
   接管后显示 `LIVE | PLANNER`。原有的规划、位姿和体素有效期不变，接管后失效不再等 1 秒。线速度上限 0.50 m/s，角速度上限 0.80 rad/s。更换方向或目标会更新规划，先交还控制权再改目标更便于核对。
3. 规划期间，任意按键（包括再次按 A 或 B）或摇杆偏离中心超过 0.08 都会撤销授权。程序请求零速度、停止和 API 交还。无有效路线、起点仅允许参考路径、扫掠失败、计划过期、低层状态超时或退出也会撤销授权。恢复后需要重新操作 A+B。
4. 在同一日志目录的 `handoff.log` 核对请求和返回值。SDK 交还失败会退出，先确认机身实际状态及原厂控制权。界面只表示程序状态。低层状态接收超时门限是 0.3 秒，不能证明遥控器无线链路仍有效。主机断电、进程被强杀或原厂接口阻塞都可能影响及时交还。

## 6. 查看日志

另开终端，查看最近一次启动目录：

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
ls -td logs/native_lidar_* | head -1
ls -td logs/obstacle_only_* | head -1
```

查看最新规划状态：

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
GO2_PLAN_LOG=$(ls -td logs/obstacle_only_* | head -1)
tail -f "$GO2_PLAN_LOG/obstacle_status.jsonl"
```

按 Ctrl+C 退出日志查看。状态里的 `reason` 是当前规划状态，`goal_selection` 显示目标选择方式，`path_points` 是路径点数，`candidate` 是候选前进速度和转向角速度。`motion_commands_sent` 是预览节点记录的发送数量。

查看最新雷达桥接状态：

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
GO2_LIDAR_LOG=$(ls -td logs/native_lidar_* | head -1)
tail -f "$GO2_LIDAR_LOG/status.jsonl"
```

雷达目录中的 `bridge.log`、`status.jsonl` 和 `voxel_samples.jsonl` 分别记录桥接输出、接收状态和体素采样。规划目录中的 `planner.log`、`obstacle_status.jsonl`、`obstacle_inputs.jsonl` 和 `metadata.json` 分别记录运行输出、规划状态、方向等输入事件、启动命令与配置。

## 6. 结束

先在方向窗口按 5 清除，再在终端二按 Ctrl+C 停止路径预览，最后在终端一按 Ctrl+C 停止本次体素桥接；关闭方向窗口结束终端三。各程序只停止自己启动的子进程。

如果看不到体素，先检查雷达日志中的接收状态，再结合狗当前姿态和原厂体素是否正在更新排查。当前地面观测和转弯机身扫掠检查尚有缺口，显示出路径不代表已经完成实机自主行走验收。
