# Go2 鸟鸣导航启动指南

适用于已配置好 ROS 1、原厂 SDK 和声学环境的机载电脑。用 NoMachine 打开机载桌面终端，便于查看 RViz。新电脑克隆仓库后还需按 [README](README.md) 和 [声学依赖与标定](docs/tamago.md) 配置环境。以下路径适用于当前机器，换目录时请替换所有 `cd` 行。

**初次使用先预览。实机模式下按一次 A+B 后，机器人可能在稍后听到鸟鸣或路径恢复时自行起步。新版自动恢复尚未完成实机验收。**

## 1. 终端一检查环境

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
pgrep -af '[n]ative/runner.py|[n]ative/obstacle_runner.py|[p]lanner_handoff.py|[a]coustic.listener|[m]anual_panel.py'
arecord -l
./bin/go2-acoustic --check
```

- 确认能看到 TAMAGO03，模型和八通道阵列加载成功。`--check` 不会录音。
- 已有带 `--voxel` 的 `native/runner.py` 可直接复用，跳到第 3 步。
- 如有旧声控、预览或手动控制程序，先按第 5 步退出并重新检查。同步代码不会更新正在运行的程序。找不到原窗口时先联系启动人，避免重复接管。

## 2. 终端一启动原厂雷达桥

仅在没有桥接进程时运行，保持终端打开。

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
./bin/go2-native --voxel --no-radar-on --no-rviz
```

这条命令只订阅原厂数据，需要原厂雷达已经开启。等待里程计、点云和体素持续更新。

## 3. 终端二预览方向和路径

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
./bin/go2-tamago-preview
```

保持安静约 3 秒，再分别从狗头正前、左侧、右侧播放鸟鸣。RViz 箭头应分别朝前、左、右。当前脚本使用 `hw:TAMAGO03,0` 和安装角 `-179°`，更换阵列或安装方向后需重新标定。若只有方向没有路径，检查体素、里程计和地面初始化。方向异常时保持预览。

只看预览到此即可。预览最长 600 秒。切换实机前在终端二按 Ctrl+C，等预览退出，保留雷达桥。

## 4. 终端二启动真实运动模式

仅在隔离空旷的平地使用。确认狗已站稳、原厂避障开启、有人持遥控器并有独立停机手段。无需数字键盘。

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
./bin/go2-tamago-live
```

1. 留出约 3 秒重新校准底噪。等待 RViz 显示 `LIVE | MANUAL`，确认地面初始化完成、遥控器在线，狗周围半径 0.8 米整圈地面空旷。
2. 摇杆归中，松开所有按键，同时短按 A+B 再完全松开。出现 `bird_session_armed` 或 `ARMED` 后即可播放鸟鸣。无需在按键瞬间播放。
3. 目标确认且路径通过检查后可进入 `TRACKING`。鸟鸣停止后仍会向已确认的局部终点行走，到达后等待下一次鸟鸣。**停止播放不能用来停车。**
4. 路径过期或正在重新规划时会停车。只要授权仍有效，新路径通过检查后可自动恢复，无需再按 A+B。授权没有固定倒计时。明确的碰撞否决、关键传感器故障或通信超时会撤销授权。麦克风断开后需等重连校准完成，再重新授权。

## 5. 取消授权与退出

先按任意键或拨动摇杆撤销授权，确认狗停稳、`ARMED` 消失且控制权回到手动。**仅看到 MANUAL 仍可能处于 bird_session_armed 待命。** 确认撤销后再靠近机器。终端二按 Ctrl+C 退出声控。若其他程序不再使用自己启动的雷达桥，再到终端一按 Ctrl+C。

## 有路径却没有走时

在工程根目录查看最近一次会话。预览没有接管日志。

```bash
cd /home/unitree/go2_session_20261220_zC4CA1
d=$(ls -dt logs/tamago_20*/ | head -n 1)
echo "$d"
tail -n 10 "${d}handoff.log"
tail -n 3 "${d}tamago.log"
tail -n 1 "${d}obstacle_status.jsonl"
```

| 状态 | 含义与处理 |
|---|---|
| `preview_waiting_for_ab` | 尚未授权，先核对启动模式和场地 |
| `tamago_no_bird` | 未识别到鸟鸣，查看声学日志 |
| `route_pending` / `plan_expired` | 等待新路径，查看授权是否仍有效 |
| `manual_input` | 遥控器输入撤销了授权 |
| `searching` | 地面尚未建立，检查原厂体素和站立状态 |
