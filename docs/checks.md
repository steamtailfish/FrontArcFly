# FrontArcFly · 无桨联调与排障

[返回实机操作](../README.md) · [首次部署](setup.md)

全程拆桨，飞控保持上锁。完成[首次部署](setup.md#step-3)后新开 Bash 终端。只运行下面的预览节点，关闭设定值转发程序和其他实控节点。

## 1. 检查飞控、D455 和定位

### 1.1 🔌 终端 1 · 飞控与相机

MicoVIO 直连飞控 TELEM 3，由 PX4 融合。飞控 USB 接 Jetson 的 `/dev/ttyACM0`，D455 接 USB 3。先关闭已运行的 MAVROS、相机和转发程序。

```bash
ros2 launch front_arc_fly bringup.launch.xml bridge:=false
```

`bridge:=false` 只启动 MAVROS 和 D455。无桨预览期间保持此设置。实控前先退出预览和此 launch，按 [README](../README.md#flight) 重新启动。

若设备无法连接，检查串口权限和 USB 速度。

```bash
ls -l /dev/serial/by-id/ /dev/ttyACM*
lsusb -t
```

[联合启动文件](../src/front_arc_fly/launch/bringup.launch.xml) 使用 `/dev/ttyACM0:921600` 和 `/mavros` 命名空间。若设备编号变化，在文件中把 `fcu_url` 改成对应飞控的 `/dev/serial/by-id/…:921600` 后重新编译。

### 1.2 🧭 终端 2 · 确认方向、频率与深度

**拆桨、未解锁**，先连续查看 PX4 融合的位置。轻轻拿起机体，分别沿各轴平移、抬高、放回原处，观察方向、尺度、延迟和静止漂移。完成后放平静置，按 `Ctrl+C` 结束监听。

```bash
ros2 topic echo /mavros/local_position/odom nav_msgs/msg/Odometry --field pose.pose.position --qos-reliability best_effort
```

再检查状态与完整消息。

```bash
ros2 topic echo /mavros/state --once
ros2 topic echo /mavros/extended_state --once
ros2 topic echo /mavros/local_position/odom --qos-reliability best_effort --once
ros2 topic echo /camera/camera/depth/image_rect_raw --qos-reliability best_effort --once --no-arr
ros2 topic echo /camera/camera/depth/camera_info --qos-reliability best_effort --once
```

> [!NOTE]
> 上述命令只读取 ROS 话题。里程计有输出可以确认 PX4 到 Jetson 的数据通路，单凭这条话题无法判断 MicoVIO 是否持续参与融合。位置漂移、跳变或方向不符时，暂停在无桨联调阶段。

依次检查频率，每条命令用 `Ctrl+C` 退出。移动和旋转拆桨机体时也要观察里程计数值。

```bash
ros2 topic hz /mavros/local_position/odom
ros2 topic hz /camera/camera/depth/image_rect_raw
ros2 topic hz /mavros/extended_state
```

| 检查项 | 预期 |
| --- | --- |
| `state` 与 `extended_state` | `connected: true`，地面未解锁，着陆状态正确，两路更新间隔均显著短于 2.5 s |
| 里程计 | `map → base_link`，水平平移尺度正确，上抬 z 增大，原地转向无明显位置跳变。建议 ≥20 Hz，持续检查延迟 |
| 速度与航向 | [MAVROS 里程计](https://github.com/mavlink/mavros/blob/ros2/mavros/src/plugins/local_position.cpp) 给出 ENU 位姿和 FLU 机体速度。代码按四元数将速度转到 ENU，航向由机头方向确定。无 GPS 时需实测本地轴向 |
| 深度 | USB 3、约 30 Hz，`16UC1` 毫米或 `32FC1` 米。镜头无遮挡，核对已知距离物体和无效区域 |
| 安装角 | [orin_nx.yaml](../src/front_arc_fly/config/orin_nx.yaml) 中 `pitch_angle_deg` 向下为正。相机有明显横滚、偏航、位置偏移或视场不符时，先校正安装或外参再验证 |

FrontArc 使用 160×96 输入、训练视场 90°×60°。代码对原始深度做最近邻缩放，沿用模型的 20 m 归一化和空洞插值。推理输入不做内参重投影。根据实际 `width`、`height`、`K` 检查视场和主点，确认直行时障碍物方位与相机一致。

## 2. 🧠 终端 3 · 默认预览

在 Jetson 图形桌面启动。RViz2 的 `Fixed Frame` 保持 `map`，`frontarc_center` 仅让视图居中，飞控坐标保持不变。

```bash
ros2 launch front_arc_fly orin.launch.py
```

**先核对点云**　深度图和局部点云在 `IDLE` 就应显示。把物体放在镜头前方已知距离处，沿机体左右方向移动，核对点云与青色箭头的相对位置。若点云缺失、镜像或偏移，先排查，暂停给点。

| RViz2 图层 | 数据 |
| --- | --- |
| D455 depth | `/camera/camera/depth/image_rect_raw` 原始深度图 |
| D455 local cloud | `/frontarc/depth_points`，按高度着色，保留 2 秒。每隔 8 像素取样，显示 0.15 至 8 米的有效深度 |
| Heading and goal | `/frontarc/markers`，显示机头、状态和已接受的目标 |
| Best trajectory | `/frontarc/best_traj_visual`，红色点列，仅在规划器跟踪时显示 |

点云和规划器的净空检查共用深度相机 `CameraInfo.P`、相机外参和 PX4 融合位姿，允许的图像与里程计时间差为 100 ms。驱动的 `pointcloud.enable` 保持关闭。在 [orin_nx.yaml](../src/front_arc_fly/config/orin_nx.yaml) 中按实际安装填写 `pitch_angle_deg`（向下为正）及 `camera_offset_flu`（机体原点到深度光心的前、左、上偏移，单位为米）。改动后重新编译。

`obstacle_clearance` 默认 0.60 米，指机体中心到障碍表面的水平距离，需覆盖机身、桨盘和制动余量。规划器从原始深度提取飞行高度附近的障碍，检查预测轨迹，必要时先转向再绕行。找不到足够空间或前方深度不足会转入 `HOLD`。每次给点重新记录障碍，仍需留意镜头盲区、细线、反光物和移动物体。

回到终端 2，先看状态。期望 `TensorRT self-test PASS`、`IDLE`、`depth=ok`，输出为 `/frontarc/preview`。以下两条检查命令中的持续监听可用 `Ctrl+C` 结束。

```bash
ros2 topic echo /frontarc/status std_msgs/msg/String
ros2 topic info /mavros/setpoint_raw/local -v
```

确认实控话题没有发布者，保持拆桨，机头前方留出空间。用稳固支架使相机接近预计飞行高度，避免将近处桌面或地面识别为障碍。在同一终端按顺序执行。

```bash
ros2 service call /frontarc/start std_srvs/srv/Trigger '{}'
ros2 topic echo /frontarc/preview --once
ros2 topic echo /frontarc/status
```

无桨预览没有起飞过程，给点高度沿用启动预览时的高度。实飞时转发程序在解锁前记录起飞点，连续给点始终使用 `起飞点 Z + 1.0 m`，不随上次到达高度变化。

**✅ 验证**　`start` 返回 `HOLD` 后，点击 RViz2 工具栏的 **2D Goal Pose**，在青色箭头前方约两格处按下左键、拖动并松开。应看到黄色目标和红色轨迹，状态切换到 `PLAN` 或 `TRACK`，预览参考沿相应方向变化。拆桨静放时无人机不会跟随，超过跟踪误差后回到 `IDLE` 属于预期。恢复输入不会自动继续旧目标。

- 用 `ros2 topic hz /frontarc/preview` 测量输出，目标频率 50 Hz。另开终端执行 `ros2 topic echo /frontarc/preview`，核对 ENU 位置、速度和偏航。
- 在预览期间结束终端 1 的联合启动，确认规划器回到 `IDLE`、停止输出。
- 观察 `image_to_result`，它包含采集、传输、推理和定时器等待。确认里程计与图像时间戳差不超过 100 ms，延迟稳定且有余量。检查 USB 供电、散热和持续运行表现。

完成后退出预览节点。实飞前须验证当前固件的 Offboard 切换、起降、上锁、遥控接管和断流处置。

## 3. ⚠️ 通道交接与异常

- 终端 1 的 `READY` 只表示设定值转发已准备好，不代表 D455 已就绪。未解锁、仍在地面 Position 档时，检测到移动会暂停发送，静止 1 秒后从当前位置重新预发送 2 秒。进入 Offboard 后移动保护和故障停发保持生效。

- [MAVROS](https://github.com/mavlink/mavros/blob/ros2/mavros/src/plugins/setpoint_raw.cpp) 负责 ENU 到 NED 转换。跟踪使用位置、速度前馈和偏航（掩码 2496），地面等待和下降使用水平位置、竖直速度和偏航（掩码 2500）。必须在所用 PX4 固件上验证混合轴控制与[落地检测](https://docs.px4.io/v1.16/en/advanced_config/land_detector)。
- 转发程序每次只接受一个独立程序的输入。正常空中交接时，输入结束超过 0.16 秒且定位和空中状态健康，转发程序以实测位置保持。起飞完成且稳定在目标高度附近时保留起飞高度设定值。起降过渡阶段失去输入、遥控切出、定位突跳或超时等情况可触发 `STOP`，不会自动恢复。
- 深度断流、预测失败或参考越限时，规划器在定位健康时转 `HOLD`。里程计失效、跟踪误差过大等会导致规划器停发。若转发程序也停发，飞控按现有失联配置处置，不能假设会自动悬停。

<a id="reboot-check"></a>

### 地面重启前的状态检查

```bash
ros2 topic echo /mavros/state --once
ros2 topic echo /mavros/extended_state --once
ros2 service type /mavros/cmd/command
```

仅在 `connected: true`、`armed: false`、`mode: POSCTL`、`landed_state: 1` 且服务类型为 `mavros_msgs/srv/CommandLong` 时使用[手动重启命令](../README.md#reboot)。若服务超时，先检查 USB 与 MAVROS 是否重连，避免重复发送。重连后重新确认位置与方向，勿沿用重启前的绝对目标。

## 🔧 常见部署问题

| 现象 | 排查步骤 |
| --- | --- |
| `colcon` 扫描到其他工作区的包 | 回到 `~/FrontArcFly`，执行 `bash scripts/deploy_jetson.sh`。脚本只编译 `src` 下的 `front_arc_fly` |
| MAVROS 报 geoid 缺失 | 执行 `sudo geographiclib-get-geoids egm96-5`，若下载失败，确认 Jetson 能访问 SourceForge。文件应位于 `/usr/share/GeographicLib/geoids/egm96-5.pgm` |
| D455 没图或话题名不同 | 检查 USB 3 与设备权限。用 `ros2 launch realsense2_camera rs_launch.py --show-args` 和 `ros2 topic list -t` 核实版本及命名空间。若驱动缺少 udev 规则，按 [RealSense Jetson 安装说明](https://github.com/realsenseai/librealsense/blob/master/doc/installation_jetson.md) 排查。改动 `depth_topic` 时同步调整 `camera_info_topic` 和 RViz 深度图话题，重新编译 |
| `depth=stale` 或 `check camera/odom stamps` | 比对两路 header 时间、MAVROS TIMESYNC、系统时钟和话题频率。联合启动为相机加载 [8 MiB 的 Fast DDS 共享内存配置](../src/front_arc_fly/config/depth_fastdds.xml)，避免大帧在[较小的共享内存段](https://fast-dds.docs.eprosima.com/en/v2.6.11/fastdds/transport/shared_memory/shared_memory.html)中被覆盖 |
| `start` 被拒绝 | `/frontarc/start` 仅供预览。实控按 [README](../README.md) 分别启动。检查 `/mavros/extended_state`、`/mavros/state`、`/frontarc/status` 和实控话题订阅者。若收不到着陆状态，检查 Jetson 上的 MAVROS 日志、连接和话题频率，保持预览模式 |
| 有深度图但没有点云 | 确认 `frontarc_view.py` 正常运行，深度图与内参的尺寸和 `frame_id` 相同，时间戳与里程计匹配。点云订阅使用 `Best Effort` |
| Conda 环境报导入错误 | 在干净的 `frontarc` Python 3.10 环境重跑 `bash scripts/setup_bashrc.sh`。[Humble 二进制包](https://docs.ros.org/en/humble/How-To-Guides/Using-Python-Packages.html)依赖编译时的 Python 和动态库，版本不匹配时先解决导入问题 |
| 前方目标方向不对 | 停留在预览模式，核对机头、相机安装和 `map/base_link`。自定义里程计必须满足相同的位姿和速度约定 |
| TensorRT 引擎加载失败 | 检查 `/usr/src/tensorrt/bin/trtexec`、`libcudart.so.12` 和 `frontarc` 环境加载的 JetPack TensorRT 版本，重新[生成引擎](setup.md#step-3) |

## 4. 从旧系统迁移时保留哪些步骤

| 旧部署步骤 | FrontArcFly 的做法 |
| --- | --- |
| CUDA、cuDNN、NVIDIA 源 | 使用 JetPack 6.2.3 的软件源和软件包。跳过 R35.6 源、CUDA 11.4 和旧环境变量 |
| ROS 与编译 | 使用 Humble、colcon 和 `install/local_setup.bash`。跳过 Noetic、catkin 和 `devel/setup.bash` |
| OpenCV、Eigen、Ceres、glog | 使用软件包提供的 OpenCV。跳过旧版源码编译、卸载系统库和修改 `cv_bridge` |
| D455 | 保留深度驱动、USB 权限和相机安装角检查。权限规则匹配 [D455](https://github.com/realsenseai/librealsense/blob/v2.59.2/src/ds/d400/d400-private.h#L37) 的 `8086:0b5c`，重启后生效。跳过旧定位程序的双目与 IMU 标定、建图和调参 |
| MAVROS | 保留 `mavros`、`mavros_msgs` 和 [EGM96 高程数据](https://github.com/mavlink/mavros/blob/2.17.0/mavros/src/lib/uas_data.cpp#L51-L66)。当前接口由核心插件提供，无需 `mavros_extras` 和额外的重力场、磁场数据 |
| 串口权限和波特率 | 加入 `dialout` 组，联合启动已指定 `/dev/ttyACM0:921600`。单独运行 MAVROS 时使用[首次部署第 2.2 节](setup.md#step-2)设置的默认值 |
| 飞控和定位 | 保留现有 PX4 与 MicoVIO 配置，验证融合里程计、深度、遥控接管和起降。旧控制器参数与 IMU 高频输出脚本不需要重新配置 |

## 代码与模型来源

保留[原论文](https://ieeexplore.ieee.org/document/10528860)的学习式规划方法和[上游许可](../src/front_arc_fly/THIRD_PARTY_LICENSES)。[FrontArc 模型](../src/front_arc_fly/models/frontarc.onnx) 使用原权重导出，保留格点顺序、评分选优、深度解码和偏航算法。RViz2 指点按目标高度规划。

直达受阻时，规划器可在悬停位置先朝向目标，用 D455 检查两侧开口。相机视野外的区域不能作为开口依据。常规弧线绕不开相邻障碍时，规划器可在出发前尝试更早绕出、稍晚回收的宽弧线。每次重规划都从当前参考位置、速度和加速度接续，检查 D455 净空、飞行范围、速度和加速度，再结合模型首选方向、路径长度和前一条曲线选择轨迹。机头朝弯道前方转动，目标处的参考速度和加速度为零。若没有可行曲线，规划器转入 `HOLD`。

## 📚 参考资料

- [学习式局部规划原论文](https://ieeexplore.ieee.org/document/10528860)
- [微空 MicoAir743v3 用户手册](https://micoair.com/zh/docs/flight-controller/micoair743/micoair743v3-flight-controller)
- [ROS 2 MAVROS](https://github.com/mavlink/mavros/blob/ros2/mavros/README.md)
- [PX4 Offboard 模式](https://docs.px4.io/main/en/flight_modes/offboard)
