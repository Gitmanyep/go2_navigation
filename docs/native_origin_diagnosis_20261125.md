# 原厂雷达体素出流与扫描间断排查

2026-11-25，用户确认机器狗趴姿、原厂旋转雷达正在转动。实测仅订阅 `rt/utlidar/*`，报文采集仅筛选控制器 192.168.123.161 的 DDS/RTPS 头；外接 Livox 未接入本次链路。发布源通过 DDS discovery 对应控制器 `unitree_lidar_server` 和 `voxel_height_mapping_dds_node`；SDK 版本线偏向 L1，但未读取硬件铭牌，型号未最终确认。

此前原厂体素两路 DDS 订阅均已匹配，重复传感器 ON、on 未产生体素帧。此次 55 秒只读采样：原厂 cloud、cloud_deskewed 各 312 帧，位姿 1032 帧，状态 275 帧；压缩体素、未压缩体素、高度地图、距离地图均为 0 帧。无压缩体素 writer 的 RTPS 数据报文。发现体素进程订阅去畸变点云和 robot_pose，但仅凭订阅端点无法判断其内部是否收到样本或达到出图条件。官方 ServiceList 返回 unitree_lidar、voxel_height_mapping、unitree_lidar_slam 的 status 均为 0；值的确切语义未核实，不能据此推断运行/停止。此前尝试 ON 不成功，原厂 App 暂时无法打开，因此出流条件尚未查明。

延长采样中，原厂点云出现 5 次约 3.415–3.425 秒间隔。网卡捕获到控制器对应的 cloud 和 cloud_deskewed writer 的序号在间隔前后均连续（各自 314 和 313 个相邻序号差全部为 1），并且 writer 时间戳也跨越相同间隔。去畸变云的源 header 同步跨越间隔。这支持控制器点云发布端在这些区间没有发出新样本，而不是本机 ROS/RViz 造成的断续；不能排除控制器内部的传感器过滤、缓存、驱动、调度等原因，也不能据此断定物理故障。

间隔期间 robot_pose、lidar_state 持续到达，状态中的 serial_recv_stamp 亦持续推进；这表明状态报告的串口接收时间仍在变化，但不能证明接收到有效激光测距数据。55 秒期间接收端 UDP InErrors/RcvbufErrors 均无增量、DDS SampleLost 无报告；这只适用于本次机载接收点。污染指标 71–72 是检查窗口、保护膜、支架、线缆和近地遮挡的线索，趴姿可能影响观察，不能单凭该数值确认脏污或雷达损坏。

下一步优先检查原厂雷达整圈光学窗口及安装遮挡；在用户方便时同步打开原厂 App 雷达画面并记录 DDS 原厂 switch、mapping_cmd 和体素数据，确定 App 动作与出流的关系。若条件允许，保持场景相同进行短时趴姿与站姿对照，观察污染指标与发布间隔；需要用户自行操作，避免推断站姿安全。若 App 仍无地图或断流持续，应向宇树提供固件/软件版本、状态、writer 序号及时间段，请其检查控制器端 `unitree_lidar_server` 和 `voxel_height_mapping_dds_node` 的日志/配置。不要用体素图或当前地形预览作为自主运动授权。

原始记录：`logs/native_origin_diagnosis_20261125/stream_trace_long.json`、`packet_trace_long.json`、30 秒对照及采样脚本；另有 `logs/native_origin_service_list_20261125.json`。采样脚本不创建 DDS 发布器，也不发送运动命令。报文记录不包含点云负载；原始日志受 Git 忽略。
