# Go2 原厂雷达与路径预览启动

本页在 **NoMachine 连接后的机载电脑终端**使用。启动后显示原厂体素、方向目标、路径和候选速度。当前是预览，尚未接入自动运动和遥控器优先接管。

上次使用的机载仓库是 `/home/unitree/go2_physical_20261124`。如果目录不存在，先找到实际 Git 仓库并替换下面命令里的路径。以下程序均从该仓库启动，日志也保存在该仓库。

## 1. 检查是否已经启动

打开机载终端，复制：

```bash
cd /home/unitree/go2_physical_20261124
pgrep -af '[n]ative/runner.py|[n]ative/obstacle_runner.py|[p]hysical_keypad.py'
```

有输出表示对应程序可能已在运行，先确认它所属的仓库和窗口，不要重复启动。下面三步分别使用三个终端，命令执行后保持终端打开。

## 2. 原厂雷达体素桥接

终端一：

```bash
cd /home/unitree/go2_physical_20261124
./bin/go2-native --voxel --no-radar-on --no-rviz
```

终端会显示 `SOURCE` 和 `LOG`，其中 `LOG` 是本次日志目录。这个命令订阅已有原厂雷达输出，不发送雷达开机命令。机器狗上的原厂雷达需要已有输出。此前现场观察为狗趴下时体素停更，站立后恢复；具体原因尚未确认。

## 3. 路径预览与 RViz

终端二：

```bash
cd /home/unitree/go2_physical_20261124
./bin/go2-obstacle-preview --settings local/obstacle_rectangle_20261126.json
```

终端会显示 `SOURCE` 和 `LOG`。这条命令使用上次机载留下的本地配置；它是被 Git 忽略的文件，新克隆仓库不一定有。如果提示该文件不存在，使用仓库默认配置启动：

```bash
cd /home/unitree/go2_physical_20261124
./bin/go2-obstacle-preview
```

默认配置没有预填地板高度，启动后需要在 RViz 用 **Publish Point** 点一次确认平整的地面。上次本地配置使用的地面高度是当时 `odom` 坐标系下的值；重启定位或更换环境后，应重新核对地面基准。黄球是目标，青线是路径；黄橙色格为障碍物周围的缓冲区。

## 4. 数字方向窗口

终端三：

```bash
cd /home/unitree/go2_physical_20261124
source /opt/ros/noetic/setup.bash
unset ROS_HOSTNAME
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
/usr/bin/python3 scripts/physical_keypad.py
```

在方向窗口点击一下，保持焦点后按键。8 前、7 左前、9 右前、4 左、6 右、1 左后、2 后、3 右后；5 清除方向。窗口失去焦点也会清除方向。

规划器把 4 米作为方向上的期望目标。该目标不可达时，会在已观测且可达的区域选择较近临时目标。体素停更、方向失效或无可达路径时，预览保持零候选速度。

## 5. 查看日志

另开终端，查看最近一次启动目录：

```bash
cd /home/unitree/go2_physical_20261124
ls -td logs/native_lidar_* | head -1
ls -td logs/obstacle_only_* | head -1
```

查看最新规划状态：

```bash
cd /home/unitree/go2_physical_20261124
GO2_PLAN_LOG=$(ls -td logs/obstacle_only_* | head -1)
tail -f "$GO2_PLAN_LOG/obstacle_status.jsonl"
```

按 Ctrl+C 退出日志查看。状态里的 `reason` 是当前规划状态，`goal_selection` 显示目标选择方式，`path_points` 是路径点数，`candidate` 是候选前进速度和转向角速度。`motion_commands_sent` 是预览节点记录的发送数量。

查看最新雷达桥接状态：

```bash
cd /home/unitree/go2_physical_20261124
GO2_LIDAR_LOG=$(ls -td logs/native_lidar_* | head -1)
tail -f "$GO2_LIDAR_LOG/status.jsonl"
```

雷达目录中的 `bridge.log`、`status.jsonl` 和 `voxel_samples.jsonl` 分别记录桥接输出、接收状态和体素采样。规划目录中的 `planner.log`、`obstacle_status.jsonl`、`obstacle_inputs.jsonl` 和 `metadata.json` 分别记录运行输出、规划状态、方向等输入事件、启动命令与配置。

## 6. 结束

先在方向窗口按 5 清除，再在终端二按 Ctrl+C 停止路径预览，最后在终端一按 Ctrl+C 停止本次体素桥接；关闭方向窗口结束终端三。各程序只停止自己启动的子进程。

如果看不到体素，先检查雷达日志中的接收状态，再结合狗当前姿态和原厂体素是否正在更新排查。当前地面观测和转弯机身扫掠检查尚有缺口，显示出路径不代表已经完成实机自主行走验收。
