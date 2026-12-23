# TAMAGO 鸟鸣寻向

在运行导航的 Linux 电脑上直连 TAMAGO-03。默认只预览。用同一台机载电脑运行声学、原厂体素桥接和路径规划，才能直接使用机载 ROS 1 话题。笔记本 ROS 2 没有这些话题时只能看方向。旧的 [UDP 演示](acoustic_preview.md) 仍然只做预览。

## 1. 检查与标定

从本次同步的机载工程目录开始。先核对是否已有导航或实机接管进程，避免重复运行。

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
pgrep -af '[n]ative/runner.py|[n]ative/obstacle_runner.py|[p]lanner_handoff.py|[a]coustic.listener'
./bin/go2-acoustic --check
arecord -l
```

`--check` 只加载 ALSA 库、阵列坐标、YAMNet、标签和定位参数，不采音、不运行 ROS 或 SDK。机载声学进程使用 `/home/unitree/miniforge3/envs/rl/bin/python`，规划器保持原有解释器。Ubuntu 22.04 笔记本使用系统 Python 3.10，首次安装可用 `python3 -m pip install --only-binary=:all: --target local/tamago-py310 -r acoustic/requirements.txt`。依赖留在本机。

阵列水平固定，核对通道与 [XML](../config/microphones.xml) ID 0 到 7 的对应关系。`--yaw-deg` 为从机身正前转到阵列 +X（ID 0 径向）的安装角，左正右负。下文假设声卡 2、设备 0，ID 0 朝前。按实际硬件替换。仅用 ALSA 直接硬件设备，要求八路交织 PCM。默认 16 kHz，可加 `--rate 48000` 使用 48 kHz 采集和带抗混叠滤波的降采样。支持 S24_3LE、S16_LE、S32_LE、S24_LE。实际格式见 tamago.log。ALSA 采集错误会撤销声控并每秒重试。持续报错时检查 USB 连接、设备占用和采样率。

## 2. 默认预览

若原厂体素桥接尚未启动，在机载第一个终端启动纯订阅。已有桥接时跳过。需要原厂雷达已有输出。

```bash
./bin/go2-native --voxel --no-radar-on --no-rviz
```

在同目录第二个终端启动，不需要数字键盘。

```bash
./bin/go2-acoustic --device hw:2,0 --yaw-deg 0
```

- 开始采集后留 3 秒环境底噪。先保持机身静止，在正前、左侧、右侧分别核对真实鸟鸣方向。粉色箭头应分别指向约 0°、+90°、−90°。固定偏角可修正安装角，左右反向要查通道顺序。角度未核准时保持预览。
- `body_only_waiting_for_matched_odom` 表示仅有机身方向。检查同一 ROS 环境的 `/go2/native/odom`、`/go2/native/voxel_decoded`、`/go2/native/cloud_deskewed` 与自动地面状态。里程计按本机接收时间与定位窗中心配对，最大差 120 ms。声学时刻依据 ALSA 缓冲延迟估算，未测量硬件偏差。
- 方向在 odom 中连续两帧相差不超过 5° 才生成目标。青线是参考路径，黄球可能是绕障局部终点。沿原方向前进 2 米后滚动更新 4 米前视目标。没有距离或到达判定，不能据此推断鸟的位置或高度。
- 观察鸟鸣中止、方向突变和音频中断时的撤销。模型每 250 ms 检查最近 975 ms 音频，定位窗 250 ms，每 50 ms 更新。分类窗中仍可能含先前鸟鸣，其他强声源也可能占据谱峰。不要将 500 ms 数据有效期理解为物理停稳时间。

## 3. 可选运动接入，尚未实机验收

**以下命令允许真实运动。** 先退出预览，保留原厂桥接。核对遥控器接管、停止、原厂避障及场地条件。仅在隔离空旷区域且有人持遥控器监护时使用。不要同时运行其他运动程序。

```bash
./bin/go2-acoustic --device hw:2,0 --yaw-deg 0 --remote-live
```

1. 仅机载 ROS Noetic。使用原有运动模式 RViz，查看 `TAMAGO`、角度、目标和路径。只自动初始化地面。此模式不接受键盘、RViz 点击或 UDP 目标。
2. 等待 `LIVE | MANUAL`、地面连通和 `target_updated` 或 `target_held`。后者表示新观测维持原目标。每次按键前人工确认以当前位置为中心半径 0.8 米的整圈地面安全、空旷。摇杆归中，所有按键先松开，短按 A+B 再完全松开。松开后 1 秒内通过原有授权、原厂避障、实时规划与碰撞检查即可开始运动。按任意键或拨动摇杆撤销。
3. 仅使用当前分类周期的阳性结果和可靠新定位。沿用原始采集时限，方向窗中心和最近阳性分类窗末端分别限制为 500 ms。失效、断流、未匹配位姿或相对已确认方向突变至少 10° 时撤销原目标。失效后重新识别需要新的 A+B。停止与控制权交还由原有 handoff 执行，必须人工确认实际停稳及遥控权恢复。

## 4. 日志与来源

每次运行保存到 `logs/tamago_时间/`。看 `tamago.log` 的采集格式、分类、方向、峰值比、数据年龄和拒绝原因，预览看 `acoustic.jsonl` 的 `pose_skew_s`、`plan`、`path_points`，运动看 `obstacle_status.jsonl`、`plan_timing.jsonl` 和 `handoff.log`。默认不保存原始音频。

移植自同级 TAMAGO_Bird_Radar 的 YAMNet 分类、底噪校准和 GEVD-MUSIC。参数见 [acoustic.json](../config/acoustic.json)。保留空间谱平滑，机身姿态补偿后的方向平滑由导航端完成。去掉原窗口使用的鸟鸣和方向保持。谱峰比只用于定位筛选。模型原始来源、校验值与许可见 [SOURCES](../acoustic/models/SOURCES.txt) 和 [LICENSE](../acoustic/models/LICENSE.txt)。没有复制演示录音或接入 WAV 播放。

## 机载鸟鸣会话

当前安装角为 -179°，设备为 hw:TAMAGO03,0。单独预览用 `./bin/go2-tamago-preview`。退出预览后，`./bin/go2-tamago-live` 启用真实运动接管，包含上节之外的 `--bird-session` 选项。

等待麦克风校准完成和地面数据有效，按上节要求确认场地后短按 A+B 并松开。授权没有固定倒计时，可先授权再播放鸟鸣。确认目标后，即使鸟鸣停止也会继续向已检查的局部终点规划，到达后等待新鸟鸣。按任意键或拨动摇杆撤销。麦克风断开会清除目标并撤销授权，重连校准完成后须重新按 A+B。

路径过期、等待路径或规划超时时，程序停车并交还运动控制权。只要原授权有效，停车完成后产生的完整路径通过检查即可重新接管。界面显示 `MANUAL | bird_session_armed` 时仍可能自动起步。需要靠近机器前，先通过遥控器撤销并确认已停稳、ARMED 消失。遥控器或规划通信超时、传感器故障和明确的碰撞否决仍会撤销授权。
