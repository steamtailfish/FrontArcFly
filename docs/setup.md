# FrontArcFly · Jetson 首次部署

[返回实机操作](../README.md) · [无桨联调与排障](checks.md)

<a id="step-1"></a>

## 1. ⚡ 刷写 JetPack 6.2.3 Super

### 1.1 在 Ubuntu 22.04 主机上安装 SDK Manager

下载 [SDK Manager](https://developer.nvidia.com/sdk-manager) 的 Ubuntu 安装包，在下载目录执行。

```bash
sudo apt install ./sdkmanager_*_amd64.deb
sdkmanager
```

登录 NVIDIA 账号，选择 **Jetson → Jetson Orin NX module → JetPack 6.2.3**。仅勾选 **Jetson Linux**，点击 **Continue**。下载解包完成后，在刷机窗口点击 **Skip**，退出 SDK Manager。

### 1.2 进入 Recovery 模式

1. Jetson 断电，装好 NVMe，断开飞控和 D455。
2. 按住载板的 [REC 键](https://i-blog.csdnimg.cn/direct/4f06c5f574b04f92aff94c93e3f0da78.jpeg) 上电，约 2 秒后松开。
3. 用 USB 数据线将 Jetson 的 OTG 接口连接到刷机主机。

### 1.3 刷写 NVMe

**下方命令会清空目标盘，请先备份。** 仅用于支持 [NVIDIA Super 配置](https://docs.nvidia.com/jetson/archives/r36.5.2/DeveloperGuide/IN/QuickStart.html) 的载板。在刷机主机上执行。

```bash
cd ~/nvidia/nvidia_sdk/JetPack_6.2.3*ORIN_NX*/Linux_for_Tegra

sudo ./tools/l4t_flash_prerequisites.sh

sudo ./tools/kernel_flash/l4t_initrd_flash.sh \
  --external-device nvme0n1p1 \
  -c tools/kernel_flash/flash_l4t_t234_nvme.xml \
  -p "-c bootloader/generic/cfg/flash_t234_qspi.xml" \
  --showlogs --network usb0 --erase-all jetson-orin-nano-devkit-super internal
```

<a id="jetson"></a>

### 1.4 在 Jetson 上安装 CUDA 12.6 和 TensorRT 10.3

刷机完成后，设置用户名、密码并联网。**以下命令都在 Jetson 上执行。**

```bash
sudo apt update
sudo apt-get install -y --no-remove software-properties-common systemd udev git wget ca-certificates gnupg
sudo add-apt-repository -y universe
sudo apt-get install -y --no-remove nvidia-jetpack=6.2.3+b81 python3-libnvinfer libnvinfer-bin
```

按 [Humble 安装说明](https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/Ubuntu-Install-Debs.rst)先更新 `systemd` 和 `udev`。CUDA、cuDNN 和 TensorRT 由 [JetPack 6.2.3](https://developer.nvidia.com/embedded/jetpack-sdk-623) 的 NVIDIA 软件源提供。

### 1.5 克隆 FrontArcFly

```bash
cd ~
git clone https://github.com/steamtailfish/FrontArcFly.git
```

<a id="step-2"></a>

## 2. 🐟 安装 ROS 2 Humble 和依赖

### 2.1 使用鱼香 ROS 换源并安装 Humble

```bash
wget https://fishros.com/install -O fishros && bash fishros
```

1. 选择 **一键安装 ROS → 高手模式**。
2. Ubuntu 系统源选择 **更换系统源再继续安装 → 仅更换系统源 → 自动测速选择最快的源**。保留 NVIDIA 和载板厂商的第三方源。
3. ROS 软件源选择 **华为镜像源**，再选择 **Humble（ROS 2）→ 桌面版**。

### 2.2 安装 MAVROS 并设置默认串口

安装 Humble 后打开新终端。即使只用 MicoVIO 做本地定位，MAVROS 启动时也会加载 [egm96-5](https://github.com/mavlink/mavros/blob/2.17.0/mavros/src/lib/uas_data.cpp#L51-L66)。

```bash
sudo apt update
sudo apt install -y ros-humble-mavros ros-humble-mavros-msgs geographiclib-tools bzip2
sudo geographiclib-get-geoids egm96-5
sudo usermod -aG dialout "$USER"
```

联合启动已指定 `/dev/ttyACM0:921600` 和 `/mavros` 命名空间。以下命令让单独启动的 [MAVROS](https://github.com/mavlink/mavros/blob/2.17.0/mavros/launch/px4.launch) 使用相同设置。

```bash
sudo sed -i \
  -e '/name="fcu_url"/s|default="[^"]*"|default="/dev/ttyACM0:921600"|' \
  -e '/name="namespace"/s|default="[^"]*"|default="/mavros"|' \
  /opt/ros/humble/share/mavros/launch/px4.launch
```

### 2.3 安装 RealSense D455 驱动并配置 USB 权限

```bash
sudo apt install -y usbutils ros-humble-librealsense2 ros-humble-realsense2-camera
sudo usermod -aG video "$USER"
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="8086", ATTR{idProduct}=="0b5c", GROUP="video", MODE="0660"' | \
  sudo tee /etc/udev/rules.d/99-frontarc-d455.rules
```

### 2.4 安装 RViz2、编译工具和 Python 依赖，重启 Jetson

```bash
sudo apt install -y build-essential cmake python3-colcon-common-extensions \
  ros-humble-ament-cmake ros-humble-ros-core ros-humble-ros2launch \
  ros-humble-rviz2 ros-humble-rviz-default-plugins ros-humble-visualization-msgs ros-humble-tf2-ros-py \
  python3-numpy python3-scipy python3-opencv python3-yaml
sudo reboot
```

### 2.5 安装 Anaconda 并创建 Python 3.10 环境

重启后安装 [Anaconda Linux aarch64](https://repo.anaconda.com/archive/)，使用默认目录 `~/anaconda3`。已有 Anaconda 可跳过下载和安装。

```bash
cd ~
wget https://repo.anaconda.com/archive/Anaconda3-2025.12-2-Linux-aarch64.sh
bash Anaconda3-2025.12-2-Linux-aarch64.sh
```

```bash
source ~/anaconda3/etc/profile.d/conda.sh
conda create -n frontarc python=3.10 "setuptools<80"
```

<a id="step-3"></a>

## 3. 🧠 编译 FrontArcFly 并生成 TensorRT 引擎

在 [orin_nx.yaml](../src/front_arc_fly/config/orin_nx.yaml) 填写相机俯角（向下为正，单位为度）和光心偏移（前、左、上，单位为米），然后执行。

```bash
cd ~/FrontArcFly
bash scripts/deploy_jetson.sh
```

[部署脚本](../scripts/deploy_jetson.sh) 用系统 Python 编译，再用 Conda Python 3.10 加载实飞依赖、生成 TensorRT 引擎并跑参考样本。出现 `TensorRT self-test PASS` 和 `Configured FrontArcFly` 后，新开的 Bash 终端自动激活 `frontarc`，加载 Humble、FrontArcFly 和 CUDA 12.6，ROS 域为本机 `42`。

实飞节点沿用 Ubuntu 的 OpenCV、NumPy、SciPy 和 JetPack 的 TensorRT，无需在 Conda 中重复安装。`setuptools<80` 与 Humble 的 `colcon-core` 兼容。

新开终端继续[无桨联调](checks.md)。
