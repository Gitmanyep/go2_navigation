# 原厂雷达电脑可视化

在机载仓库执行 `./bin/go2-native`，通过 NoMachine 查看 RViz。Ctrl+C 退出。短时检查可用 `./bin/go2-native --seconds 30`，无窗口用 `--no-rviz`。

每次启动在仓库 `logs/native_lidar_时间/` 保存来源路径、提交号、配置、SDK 副本路径、子进程日志和接收状态。代码、启动配置、DDS 消息与 SDK 源码都从本仓库加载。修改 `native/` 和 `config/native_lidar.*` 后再启动。

SDK 来源和逐文件校验在 `vendor/unitree_sdk2_python/snapshot.json`，许可证在该目录 `LICENSE`。编译后的 CycloneDDS 运行库沿用机载安装位置，路径可在 JSON 配置中修改。

启动发送一次原厂 `rt/utlidar/switch ON` 雷达开关，然后订阅已有数据。电脑 ROS 话题在 `/go2/native/`，桥接沿用原厂时间戳和坐标帧。TF 来自原厂里程计。点云帧若没有原厂 TF，在 RViz 中先将 Fixed Frame 改成点云消息实际的 frame_id。

Native cloud: waiting for data 表示尚未收到点云，原厂端点存在并不保证此刻在出数据。原厂 SLAM 建图保存、重定位和导航接口仍需单独验证。


用 `native/check.py --seconds 8`（先 source Noetic）可以在仓库中采样并保存原厂点云、定位和近地覆盖报告。时间统计中的 header-to-wall 差值包含机器人控制侧与机载电脑的时钟偏移，只有核实时间基准后才可作为处理延迟。桥接保留原始时间戳，和其他雷达融合前需先验证同步。位置变化统计要结合采样时是否发生站起、趴下或搬动来解释。


原厂建图服务状态可用 `./bin/go2-native-slam status` 查询，反馈原文保存在 `logs/native_slam_status_时间.json`。命令字符串参考已有客户端协议实现 https://github.com/legion1581/unitree_ui/blob/main/docs/slam.md ，以实机反馈为准。此命令只查询前端、建图、定位、导航、巡检状态和地图 ID。


确认原厂地图可被替换并留档后，使用 `./bin/go2-native-slam mapping-start` 开始建图，`./bin/go2-native-slam mapping-stop` 停止并保存。新建地图可能覆盖机器人的单个地图槽。应先检查状态并导出现有地图，原始点云备份无法代替完整导航配置备份。实时建图点云发布到 `/go2/native/mapping_cloud`，保存后的地图发布到 `/go2/native/slam_cloud`。命令成功与否需核对原厂反馈的 success/failed 和 get_status。


## 原生雷达滚动局部地图（当前项目入口）

在机载仓库运行 `./bin/go2-native --rolling`。这一入口读取原生去畸变点云和原生里程计，打开越肩跟随视角 RViz，同时显示地形通行代价与三维障碍；可选打开高程或原始回波图层。无需建立全局地图，不发送运动命令、控制权切换或原厂建图命令。原厂遥控器控制另行操作。

地图处理目标频率为 10 Hz，显示 2 Hz；融合窗口 1.2 秒，逐点证据保留原始年龄，实时输入超时仍为 0.5 秒。范围和更新参数集中在 `config/native_rolling.json`：前向 130°、最远 4 米，近处 1.5 米保留全向回波；这不是“只能看 1.5 米”。高程历史最多 10 秒，障碍证据单独保留 3 秒。地图窗口随原生里程计位置滚动，新区域保持未知。

这是**真实数据的未标定预览**。输入点已经在 `odom`，不套用 Livox 外参，也不再次变换点云。`base_link` 仅沿用原厂消息定义，其实物位置、轴向、头架和机身碰撞范围仍待验收。初始近水平场景地面由连续回波估计，不能代替外参测量；初次启动应在平整地面保持静止。当前虚拟地面参考与原生机身高度分离，避免站起/趴下直接把平地判为障碍。斜坡、台阶和移动一致性需后续实测。

颜色：绿色为暂定模型下低代价，黄/橙为更高代价，红色为暂定模型下禁止通行；灰色和未绘制区域都不能当作可走。未知边缘会保守膨胀。**绿色尚不能作为自主行走授权**，状态明确输出 `traversability_suitable_for_control=false`。三维障碍层是有地面支撑的非地面回波，其余回波可在 Native deskewed 图层查看，缺少地面支撑时保持未知。

原始时间戳保持不变。机器人与机载时钟偏移不当作处理延迟；接入会预热检查原生时间是否推进，并按固定初始锚点检查后续积压、按本机单调时钟检查断流。不能证明启动前传输延迟或硬件同步。检测到积压、重复时间、异常帧或超时会隐藏地图，定位跳变超过 1 米后清空并要求重启。

每次 `logs/native_lidar_时间/` 记录启动提交、命令、参数、`rolling_inputs.jsonl` 和 `rolling_status.jsonl`，包括点云/位姿配对误差、处理耗时、丢帧与有效性。Ctrl+C 关闭本入口创建的进程。`--seconds 20 --no-rviz` 可做限时后台检查。

原生点云中的精确零向量按无效/填充回波剔除（即便真实原点上恰好有一个点，也保守丢弃该点），不把它融合成地面；剔除数记录在状态中。较低趴姿地面初始化需连续三次拟合一致，估计不出时保持未知。


## 原生去畸变点云的零点修复

`native/runner.py` 单独启动并监管 `native/deskewed_bridge.py`，后者在发布 `/go2/native/cloud_deskewed` 前，使用 `native/pointcloud.py` 剔除 XYZ 精确零向量和 NaN/Inf。有效点的完整记录（含强度等字段）、顺序、原始时间戳、坐标帧均保留；删除点后同步更新 width、height、row_step。兼容行尾填充、大小端和 XYZ float32/float64。原始 `/go2/native/cloud` 保持透传；原厂 DDS 发布器未改动。

按需订阅 `/go2/native/cloud_deskewed_unfiltered` 可取得清理前的同帧副本；无订阅者时不额外发布。`/go2/native/status` 的 `details.cloud_deskewed.cleanup` 与 `cloud_deskewed_cleanup_totals` 记录前后点数、字节数、剔除数量及清理耗时。地图入口的检查仍保留。

这是对原厂消息中无效记录的接入修复，不能增加真实回波，也不代表已经修复了原厂控制器内部的点云生产逻辑。不要直接删除“前10000点”；本实现检查坐标，后续原厂消除占位点后，有效数据仍能正常透传。

在本仓库、已 source Noetic 的终端运行 `.venv/bin/python3 native/verify_padding.py`，可采样 5 秒并对同时间戳的清理前后点云逐字节核对；报告写入 `logs/native_zero_cleanup_acceptance_时间.json`。该检查只读 ROS 数据，不向机器狗发命令。


## 雷达状态消息兼容性

当前原生发布器使用含 `dirty_percentage` 的18字段 LidarState。保存的原有 Python SDK 定义缺少此字段，无法与当前发布器正常匹配；因此桥接使用本仓库 `native/state_message.py`，按机载 C++ SDK 定义匹配，不修改 `vendor/` 快照或原有 SDK。状态中可查看固件、SDK、错误码、污染指标和采样统计。不同固件若改变消息定义，需要重新核对，不把“端点存在”当成已收到有效状态。

`dirty_percentage` 与消息里固定10000个零点是不同指标；其升高可能与窗口污染、遮挡及近距离安装环境有关，需结合实际安装检查，不能只凭数值认定镜片脏了。

## 原厂 App 体素地图接入

2026-11-26 用户反馈狗趴着时体素不出流、站立后恢复更新；同日 RViz 已显示体素。以下零帧描述保留为 11 月 25 日当轮采样记录，不能代表之后的测试。该关联是现场观察，原厂内部触发条件仍未确认。

新增独立入口，读取原厂地图并按高度显示立方体：

```bash
./bin/go2-native --voxel
```

本轮已同步到机载 `/home/unitree/go2_physical_20261124`，新增测试在机载通过，RViz 配置可正常打开。**实际压缩/未压缩体素发布端均匹配成功，但多轮采样都没有收到地图帧**；同期间原始扫描、去畸变点云和里程计有数据。一次 ON、五次 ON 与一次小写 on 均未观察到体素出流。本入口目前不能宣称复现 App 效果。后续复测先运行限时后台采样，再打开显示：

```bash
./bin/go2-native --voxel --seconds 15 --no-rviz --no-radar-on
./bin/go2-native --voxel
```

`--no-radar-on` 完全不发雷达 ON，只订阅现有输出；如果原厂雷达没有出流，这次采样可能收不到数据。普通启动沿用已有入口的一次传感器 ON，不启动原厂 SLAM 建图，也不发送控制或运动命令。`--voxel` 和 `--rolling` 互斥，避免把高度颜色误当通行代价。

输入/输出：

| 输入 | 本地 ROS 输出 | 内容 |
|---|---|---|
| `rt/utlidar/voxel_map_compressed` | `/go2/native/voxel_decoded` | LZ4 解码后的完整占据体素坐标 |
| 同上 | `/go2/native/voxel_cubes` | 按高度着色的立方体，尺寸使用原厂 resolution |
| `rt/utlidar/voxel_map` | `/go2/native/voxel_cloud` | 未压缩原厂地图，可在 RViz 手动打开用于对照 |

保留源坐标帧和时间，不叠加 Livox 外参，不额外累积旧地图。默认 Fixed Frame 是 `odom`；如果实机消息使用其他帧，先核实 TF 并选择实际帧，不能为了出图改写源 frame_id。体素数量代表地图占据单元，不能与单帧雷达回波数量直接比较。

解码采用开源客户端记录的 128×128×Z、X 位序 MSB-first、LZ4 block 格式。新增的 `native/voxel_message.py` 根据宇树官方 C++ SDK 定义字段，保留 `vendor/` 快照。先前本地 SDK 快照实际缺少这个 Python 类型；本轮真实 DDS 订阅匹配回调已确认原厂发布端可匹配，但具体数据内容和实际 width 值仍待原厂地图出流后采样。遇到其他维度会明确报错，不猜测解码。

只依赖已有 NumPy、ROS Noetic 和系统 `liblz4`（Ubuntu 包 `liblz4-1`）。桥接先发布完整解码点云，独立线程读取里程计并发布 TF。独立显示进程以最高 2.5 Hz 绘制立方体，超过 100000 个时仅对显示数据等间隔抽样。显示队列满时跳过该次绘图，不等待 RViz。原厂地图按世界 Z=0..2 米固定色带着色，颜色不表示可走。

`voxel_samples.jsonl` 的 `processing_ms` 从读取压缩帧后计到完整点云发布调用返回，不包含绘图、磁盘记录和后续 ROS 传输。`display_candidate_voxels` 是抽样后供显示的数量。查看 `status.jsonl` 中 `voxel_display.worker_alive` 和 `queue_drops` 可以区分显示进程故障和体素源断流。

断流超过 1 秒、时间重复、明显积压或解码失败后清空体素层；每个立方体 Marker 另有 1 秒寿命，桥接退出后不会永久挂着旧地图。源时钟或坐标帧跳变要求重启入口。初次收到数据时的历史延迟、硬件同步和定位精度仍未经验证。

每次运行目录保存 `voxel_samples.jsonl`、首帧压缩 `voxel_first_frame.bin` 与元数据、`voxel_report.json`，以及已有桥接状态。报告包含实际接收频率、占据体素数、解码/构造消息耗时、源帧、错误和污染指标；成功启动不等于收到有效体素。

测试结果与其他项目适配范围见 [体素接入与实机验证](../docs/native_voxel_integration_20261125.md)。
