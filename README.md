# Go2 原厂雷达与手动控制

**[TAMAGO 鸟鸣导航启动指南](TAMAGO_START.md)** · 机载环境检查、方向预览、A+B 实机授权、停车与日志。

本工程接入 Go2 原厂雷达、原厂体素和里程计，可选 TAMAGO-03 鸟鸣方向输入。背部 Livox 与 Point-LIO 已归档至同级的 `another livox` 目录。两个目录分别保留所需的共用算法，可以独立复制。更新 Git 仓库不会更新同级目录。

**路径规划默认只输出预览。** 显式使用 [遥控器授权模式](startup.md#5-可选的遥控器授权模式) 后，A+B 可以授权实际运动，尚未实机验收。原厂雷达入口默认可能发送雷达开启请求，纯订阅时按 [原厂雷达说明](native/README.md) 使用 `--no-radar-on`。雷达开启和运动控制是不同的操作。

## 入口与依赖

| 用途 | 入口 |
|---|---|
| 环境检查 | `./bin/go2-nav doctor` |
| 原厂点云、滚动地形、体素 | [原厂雷达与 RViz](native/README.md) |
| 静态障碍路径预览 | [原厂体素和里程计](docs/obstacle_only_preview.md) |
| 方向输入 | `scripts/physical_keypad.py`，供原厂路径预览订阅 |
| TAMAGO 鸟鸣寻向 | [采集、预览与可选遥控授权](docs/tamago.md) · `./bin/go2-acoustic --check` 只检查环境和模型 |
| 声学方向和路径预览 | [UDP 接口与 RViz](docs/acoustic_preview.md) · `./bin/go2-obstacle-preview --acoustic` |
| 手动面板和只读监测 | `./bin/go2-nav manual-preview`、`manual-live` 和 `monitor` |
| 离线 PCD 分析 | `python3 -m navigation.inspect_pcd /path/to/map.pcd --output logs/pcd-review` |

原厂入口使用 `config/native_*.json` 和同名 RViz 配置。滚动地形使用 `navigation/` 的共用算法、`config/navigation.json` 的默认值及 `config/native_rolling.json` 的覆盖项。`perception/` 只提供时间配对、空间选取和 ROS 消息转换。已在 `odom` 的原厂点云不叠加背部雷达外参。

`./bin/go2-nav test` 包含软件单元测试和假客户端检查，不能替代现场验收。运行日志保存在 `logs/`，历史来源见 `provenance/` 和 `CHANGELOG.md`。请按当前部署目录调整下方机载路径。

笔记本仓库：`/media/leon/新加卷/dog_project/go2_navigation`。
机载仓库：`/home/unitree/go2_navigation`。
从 GitHub 新克隆并运行的机载仓库：`/home/unitree/go2_navigation_github`；前一个路径保留首次部署版本，不会随 GitHub 自动更新。以下手动实机测试使用带 `_github` 的新目录。
共享仓库：[Gitmanyep/go2_navigation](https://github.com/Gitmanyep/go2_navigation)。

## NoMachine 手动面板

在 NoMachine 的机载终端启动：

```bash
/home/unitree/go2_navigation_github/bin/go2-nav manual-preview
```

这是预览。明确需要实际短动作时使用：

```bash
/home/unitree/go2_navigation_github/bin/go2-nav manual-live --iface eth0
```

启动只查询 mcf 模式、服务版本、原厂避障开关，并订阅机身反馈。若原厂避障开启，短动作使用 `obstacles_avoid` 通道；若关闭，使用 `sport` 通道。面板不修改原厂避障开关，不自动站起或切换腿控模式。

先由操作者确认站稳，再点击“接管本次短动作”，5 秒内点击一个方向。避障通道仅在明确接管时切换 API 指令源；到期、停止、失焦和关闭会请求零速度、Sport 停止，并尝试交还 API 指令源。每次短动作后需重新接管。接管失败或停止/交还失败会锁定方向按钮，不自动解除或重复非零指令。实物遥控接管、制动和原厂避障效果仍需现场验收，不能把 API 交还应答当成物理停止证明。

界面显示实际机身速度、接收年龄和原始状态字段。`Move` 的 0 返回值仅表示本地发送无即时错误；它不是服务端执行确认，也不能据此宣布狗已移动。SDK 返回的未知状态值不推断为健康或就绪。详细诊断见 [MANUAL_HARDWARE.md](docs/MANUAL_HARDWARE.md)。

实机入口明确使用 `/home/unitree/miniforge3/envs/rl/bin/python` 和 `/home/unitree/unitree_sdk2_python`，并记录 SDK 提交和修改状态。面板未接入本仓库的导航避障，导航候选速度不会自动送给它。

手动面板按钮事件另存在 `~/go2_logs/manual_panel_*/`。程序仅防止自身副本的重复实例，无法排除其它旧工具或其它电脑的控制程序。

## 只读速度监测

监测窗口与手动面板独立，只订阅 `rt/sportmodestate`，不接管或发送控制指令。

机载更新到包含监测工具的提交后，在 NoMachine 的另一个终端运行：

```bash
/home/unitree/go2_navigation_github/bin/go2-nav monitor --iface eth0
```

测试前点击“重置统计起点”，切回手动面板进行一次动作，完成后回监测窗口点击“保存当前统计”。手动面板失去焦点会请求停止，因此应在动作之前切回它，动作过程中不要切换窗口。也可让队友使用原厂遥控器控制，监测窗口一直只读。

显示平面速度、原始速度分量、转向角速度、速度峰值、相对起点直线位移、累计航向变化及历史曲线。位移与航向均来自机内估计，可能漂移或重置，不是独立地面真值；未标定坐标系时不把原始 vx 当作机身前向速度。缺少的字段显示不可用，接收超过 0.3s 未更新时当前速度显示过期，不显示为零。接收新鲜也不能证明源状态未缓存。

原始状态按约 20Hz 保存到本次 `logs/.../telemetry/feedback.csv`，统计在 `segments.jsonl`，峰值是采样峰值。重置只开始新统计段，不删除旧数据。首轮仍应以已知距离或录像检查估计是否可信。本窗口不自动计算制动距离，也不保证记录每次 DDS 更新；它不改变运动时长、速度、原厂避障或关节参数。

无桌面时可以限定时长只记录：`./bin/go2-nav monitor --iface eth0 --headless --seconds 30`。

## 退出

启动器在前台运行，通常用 Ctrl+C 退出。不要将终端断开视为实物已经停止的证明。没有设置常驻服务或后台自主运动。

## 部署与 Git 留档

笔记本 `origin` 连接上述 GitHub 仓库，提交后使用 `git push` 共享代码。机载 `origin` 目前仍指向首次部署用的离线 bundle；向 GitHub 推送不会自动更新机载文件。两边修改都需要在各自仓库提交，再通过 Git 同步和合并。

首轮部署工具只接受干净的 `main` 分支，目标目录必须不存在；遇到已有目录会停止，避免覆盖。离线 wheel 安装只写新仓库的 `.venv`。

```bash
python3 scripts/deploy.py --host unitree@当前IP \
  --socket /home/leon/.ssh/go2_deploy_20261122.sock \
  --wheels /tmp/go2_nav_wheels_py38_aarch64_20261122
```

部署生成 `artifacts/提交号/deployment.json`，核对双方 Git 提交及所有跟踪文件 SHA256，并保留源 bundle 和依赖 wheel SHA256。机载发布材料保留在 `/home/unitree/go2_deployments/提交号/`。

以后修改在笔记本仓库做 `git diff`、`./bin/go2-nav test`、`git add`、`git commit`。更新机载前先记录当前提交、检查 `git status`；使用 bundle 的 `git fetch` 和 `git merge --ff-only`，禁止直接覆盖目录。若更新改变依赖，先使用独立新环境验证。回到历史版本使用 `git switch --detach 提交号`，先停止该仓库的运行程序，且只在工作区干净时切换；不使用 `reset --hard`。

依赖参考及未完成项目见 [DEPENDENCIES.md](docs/DEPENDENCIES.md)，本次范围见 [CHANGELOG.md](CHANGELOG.md)。
