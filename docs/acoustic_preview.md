# 声学方向和路径预览

本页仅说明 UDP 预览。使用本机八通道阵列时见 [TAMAGO 鸟鸣寻向](tamago.md)，该入口有独立的本机输入和可选的遥控授权模式。

在工程根目录启动。数字键盘仍使用原来的 `./bin/go2-obstacle-preview` 和 `scripts/physical_keypad.py`。声学预览独立运行，忽略键盘和 RViz 点击，不接管控制权，与 `--remote-live` 互斥。不要同时运行另一个实机接管进程来测试声学输入。

## 笔记本本机测试

第一终端启动声学预览，默认只接收 127.0.0.1 发往本机 UDP 5005 的消息。

```bash
./bin/go2-obstacle-preview --acoustic
```

第二终端进入声学同学提供的 `sound_demo.py` 所在目录，向本机发送右前方 45°。

```bash
python3 sound_demo.py 127.0.0.1 -45
```

原脚本不带参数时会占用接收端口，不要另开接收端。正角向左，负角向右。原脚本发约 2 秒，最后一包主动撤销。按 Ctrl+C 退出预览。若只查看日志可加 `--no-rviz`。

- 粉色箭头表示声源方向，长度固定 1.3 米，不表示声源距离。只有声音时显示机身相对方向和 `body_only_waiting_for_matched_odom`。有匹配位姿后显示在 odom 中滤波过的水平方向。
- 青色折线是 A* 参考路径。黄色球是当前规划目标，可能是局部替代目标。路径存在也可能伴随 `sweep_blocked`，不能用作运动许可。
- 图层使用 `base_link` 显示，红轴向前，绿轴向左，网格间距 0.5 米。断流、无效包或低置信度会撤销方向和路线。位姿或地图输入不满足条件时不能生成有效路线。
- 日志在 `logs/acoustic_时间/acoustic.jsonl`。查看 `state`、`pose_skew_s`、`filtered_odom`、`target_xy`、`goal_xy`、`plan` 和 `path_points`。状态中的目标和 ROS 路径均使用 odom 坐标。

## 生成路径所需输入

声学预览复用现有体素地面估计、去畸变点云、A*、局部替代目标及矩形扫掠。默认自动初始化地面，使用与键盘预览相同的临时起点圆，不能授予 A+B 复核豁免。需要同一 ROS 环境下的实时数据。

| 话题 | 类型与用途 |
|---|---|
| `/go2/native/odom` | Odometry，odom 到 base_link |
| `/go2/native/voxel_decoded` | PointCloud2，原厂体素，odom |
| `/go2/native/cloud_deskewed` | PointCloud2，去畸变点云，odom |
| `/go2/native/status` | String，可选，原厂体素分辨率 |

笔记本使用本机 ROS 2 Humble 和 RViz2，启动器设置 `ROS_LOCALHOST_ONLY=1`。机载 ROS 1 话题不会自动出现在笔记本 ROS 2 中。没有本地传感器话题时只能看声学方向。Noetic 环境使用本机已有 ROS 1 master 和 RViz。此入口不会启动雷达或 ROS 跨机桥。

只输出 `/go2/acoustic_preview/markers`（MarkerArray）、`/go2/acoustic_preview/path`（Path）和 `/go2/acoustic_preview/status`（String）。没有控制套接字，也不向键盘方向话题发消息。

## 跨电脑声学输入

指定本机实际网卡地址和声学发送端 IPv4。示例地址需要按现场网络替换，发送端目标是运行预览的电脑。

```bash
./bin/go2-obstacle-preview --acoustic --acoustic-bind 192.168.1.102 --acoustic-peer 192.168.1.103 --acoustic-port 5005
```

每个 UDP 数据报只发送一个 UTF-8 JSON 对象，最多 4096 字节。来源 IP 过滤不能代替身份认证。仅在可信测试网络使用。发送与接收电脑需对时。

1. 兼容原脚本的 `frame="base_link"`、`azimuth_deg`、`valid` 和 Unix 毫秒 `timestamp_ms`。没有置信度和俯仰角。角度按机身方向解释，连续发送相同角度表示每次测量相对于当时机身的方向。
2. XYZ 模式使用机身坐标 `body`，X 向前、Y 向左、Z 向上，向量从阵列指向声源。若方向还在麦克风坐标系，发送 `frame_id="mic_array"`，并传入 `--mic-rotation-file 文件名`，文件为标定得到的 3×3 JSON 旋转矩阵，按 `v_body = R @ v_mic` 转换。缺少标定时拒收阵列方向。

发送端示例，初始化一次，之后每获得一帧方向调用一次。用真实采集时间，不能给旧测量反复刷新时间戳。

```python
import json, socket, uuid

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
session = uuid.uuid4().hex

def send(receiver_ip, seq, capture_unix_s, xyz, confidence):
    msg = dict(kind="direction", source_id="acoustic", session_id=session,
               seq=int(seq), stamp_sec=float(capture_unix_s), frame_id="body",
               vector=None if xyz is None else list(map(float, xyz)),
               valid=xyz is not None, confidence=float(confidence))
    sock.sendto(json.dumps(msg, allow_nan=False).encode(), (receiver_ip, 5005))
```

同一会话内序号和采集时间严格递增。无声源时传 `xyz=None`。XYZ 置信度低于 0.6 时清除。两种协议目前均使用 0.50 秒有效期，超前超过 50 ms 时拒绝。256 ms 周期下丢一帧可能触发清除，下一帧有效方向可恢复预览。

## 坐标和更新逻辑

按声学时间戳估算本机单调时钟下的采集时刻，选择接收时刻最接近的有效里程计，允许差 120 ms。原厂里程计源时钟与笔记本时钟可能有偏移，接收时刻匹配只是一种近似，未补偿传输延迟。使用四元数旋转到 odom 后水平投影，接近竖直时不生成目标。

方向向量按 0.4 新值和 0.6 历史值平滑。小于 5° 时维持目标，5° 到 10° 继续观察。偏离已提交方向至少 10° 时，需要两个不同时间的读数彼此相差不超过 5° 才考虑改变目标。默认前视目标 4 米，朝原目标前进 2 米后根据新测量滚动更新，未达原目标也可选择已观测的局部终点。该接口不知道声源距离，无法判断是否已经到达声源。
