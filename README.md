<div align="center">

# FrontArcFly · Jetson Orin NX 实机部署

**ROS 2 Humble · MicoVIO 定位 · RealSense D455 深度感知 · FrontArc 规划 · RViz2 指点**

![JetPack 6.2.3](https://img.shields.io/badge/JetPack-6.2.3-76B900?logo=nvidia&logoColor=white) ![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white) ![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white) ![TensorRT 10](https://img.shields.io/badge/TensorRT-10-76B900?logo=nvidia&logoColor=white) ![Anaconda](https://img.shields.io/badge/Anaconda-frontarc-44A833?logo=anaconda&logoColor=white) ![Python 3.10](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)

</div>

<p align="center">
  <a href="docs/setup.md">⚡ 首次部署</a> ·
  <a href="docs/checks.md#sitl">🐳 PX4 + Gazebo 仿真</a> ·
  <a href="docs/checks.md">🔧 无桨联调与排障</a> ·
  <a href="#flight">🛩️ 飞行操作</a> ·
  <a href="#reboot">🔄 重启飞控</a>
</p>

MicoVIO 直连 MicoAir743v3，由 PX4 融合。Jetson 通过 `/dev/ttyACM0` 读取里程计。沿用现有飞控配置，无需调整 QGC。

**第一次部署**　已刷完 JetPack 6.2.3，从[安装 Jetson 依赖](docs/setup.md#jetson)开始。还没刷机则从[刷写系统](docs/setup.md#step-1)开始。完成[无桨联调](docs/checks.md)后再使用下方步骤。

> [!CAUTION]
> 当前版本尚未实飞验证。先完成[拆桨联调](docs/checks.md)和仿真或硬件在环验证，确认起降、遥控接管和断流处置。实飞时保持场地净空，异常时优先遥控接管。

<a id="flight"></a>

## 1. 📷 一键启动 MAVROS、D455 和设定值转发

在 Jetson 上打开 **3 个 Bash 终端**。地面未解锁，遥控器保持 Position 档。

**终端 1** 运行[联合启动文件](src/front_arc_fly/launch/bringup.launch.xml)，整轮保持运行。飞行中在此终端按 `Ctrl+C` 会同时中断飞控通信、相机和设定值转发。

```bash
ros2 launch front_arc_fly bringup.launch.xml
```

**终端 2** 查看 PX4 融合位置，后续也在这里运行起飞和降落命令。

```bash
ros2 topic echo /mavros/local_position/odom nav_msgs/msg/Odometry --field pose.pose.position --qos-reliability best_effort
```

仅在拆桨、未解锁时拿起机体检查定位。放平后确认位置稳定，按 `Ctrl+C` 结束终端 2 的监听。位置跳变或方向异常时暂停飞行。

## 2. 🎮 遥控切入 Offboard

确认 D455 深度流正常。等终端 1 的 `setpoint_bridge` 显示 `READY`，再用遥控器 **SC** 切入 [Offboard](https://docs.px4.io/v1.16/en/flight_modes/offboard)。地面移动后需重新等到 `READY`。

看到 `HOLD` 和 `mode=OFFBOARD armed=False landed=1` 后再起飞。若显示 `STOP`，不要起飞。联合启动不会切模式、解锁或启动任何飞行任务。

## 3. 🛫 自动起飞

**终端 2** 单独运行起飞程序。程序会请求解锁，默认起飞到起飞点上方 1 米。

```bash
ros2 run front_arc_fly takeoff.py --arm
```

等程序退出、机体稳定悬停，确认终端 1 显示 `HOLD` 和 `armed=True landed=2`。

## 4. 🧭 在 RViz2 中指点飞行

**终端 3** 在 Jetson 图形桌面启动 FrontArc，RViz2 会自动打开并加载[点云配置](src/front_arc_fly/config/frontarc.rviz)。

```bash
ros2 launch front_arc_fly orin.launch.py live:=true
```

1. 确认深度图和点云正常，青色箭头与机头同向，旁边显示 `HOLD` 和 `depth=ok`。网格每格 0.5 米。
2. 确认前方净空，点击工具栏的 **2D Goal Pose**。在机头前方的目标位置按下左键，拖出箭头后松开。**松开即发送**。
3. 黄色球是已接受的目标，红色点列是当前规划轨迹。等回到 `HOLD`、机体稳定后再点下一处。

**每次给点的默认目标高度都是起飞点上方 1 米**。RViz 只指定 `map` 中的 X、Y，拖动方向不指定最终航向。规划器按该高度水平绕行。目标距离须大于 0.30 米，水平范围为接管点周围 3 米。

点云只显示最近 2 秒。规划器在本次给点期间保留 D455 检出的障碍，空白区域仍可能有障碍。若因净空不足进入 `HOLD`，先检查周围环境，等待悬停稳定后再给点。

## 5. 🛬 自动降落与上锁

**终端 2** 操作。若未启动规划器，直接跳到降落命令。

目标仍在执行时，先取消并等待稳定悬停。已在 `HOLD` 可跳过。

```bash
ros2 service call /frontarc/hold std_srvs/srv/Trigger '{}'
```

释放规划器，确认返回 `success=True`。

```bash
ros2 service call /frontarc/release std_srvs/srv/Trigger '{}'
```

确认**终端 1** 回到 `HOLD`、`armed=True landed=2`，且正下方适合降落，再单独运行降落程序。

```bash
ros2 run front_arc_fly land.py --disarm-on-ground
```

确认实际落地、桨叶停转，终端 1 显示 `armed=False landed=1` 后，用遥控器 **SC** 退出 Offboard。先结束终端 3 的规划器，再结束终端 1 的联合启动。下一轮从第 1 步重新开始。

<a id="reboot"></a>

## 🔄 可选 · 手动重启 PX4

仅限地面维护。拆桨、上锁、退出 Offboard，结束规划器和联合启动，在终端 1 单独运行 `ros2 launch mavros px4.launch`。[核实飞控状态](docs/checks.md#reboot-check)，确认 `armed: false`、`landed_state: 1` 后，在终端 2 执行一次。

```bash
ros2 service call /mavros/cmd/command mavros_msgs/srv/CommandLong \
  '{broadcast: false, command: 246, confirmation: 0, param1: 1.0, param2: 0.0, param3: 0.0, param4: 0.0, param5: 0.0, param6: 0.0, param7: 0.0}'
```

[重启命令](https://mavlink.io/en/messages/common.html#MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN)只针对飞控。等 USB 重连后复查位置，必要时重启 MAVROS。更换起点无需重启，重启也不保证 MicoVIO 坐标归零。
