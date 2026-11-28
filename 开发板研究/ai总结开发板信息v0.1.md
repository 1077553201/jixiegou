# 智身科技钢镚系列机器狗主控板（Core-3588SJD4）技术档案与二次开发指南

本档案基于实机系统探测数据整理，涵盖主控板硬件规格、接口映射、系统服务架构、避坑红线及 ROS 2 二次开发接入方式，可直接作为长期开发参考手册留存。

---

## 一、 核心硬件与系统规格

该主控采用 **“Firefly 商用核心板 + 智身科技定制四足载板”** 架构，系统沿用 Firefly 官方设备树模板。

| 模块 | 实测参数 | 说明 |
| --- | --- | --- |
| **核心板 / 芯片** | **Firefly Core-3588SJD4** / **Rockchip RK3588S** | 8 核 64 位 ARM（4×Cortex-A76 @2.35GHz + 4×Cortex-A55 @1.8GHz） |
| **AI 算力 (NPU)** | **6 TOPS** | 内置 RKNN 推理引擎（`rknn_server` 已自启） |
| **内存 (RAM)** | **8GB**（系统可用 `7.7Gi`，无 Swap） | 满载运行出厂运控与视觉后，仍剩余约 **6.4GB** 可用空间 |
| **存储 (eMMC)** | **64GB**（`mmcblk0`，实际 `58.3G`） | 采用 **OverlayFS** 保护机制，用户可写空间约 **28GB** |
| **操作系统** | **Ubuntu 22.04.4 LTS**（aarch64） | 预装 **ROS 2 Humble**（`/opt/ros/humble`） |
| **内核版本** | `Linux 5.10.160-rt78-preempt` | **PREEMPT_RT 硬实时内核**，专为低延迟运动控制优化 |
| **默认网络** | 热点 `ap0`：`192.168.234.1/24` | 板载 MT7663 无线网卡放出热点；有线网口为 `eth0` |
| **登录凭据** | 主机名 `firefly` / 用户名 `firefly` | 后台核心服务均以 `root` 权限运行 |

### 关键分区与内核机制

* **防变砖双层存储（OverlayFS）**：
* `/dev/mmcblk0p6`（`/root-ro`）：出厂只读系统镜像。
* `/dev/mmcblk0p7`（`/userdata`）：可写数据层，通过 `overlayroot` 叠加挂载至根目录 `/`。所有日常修改与日志（`/userdata/log`）均落盘于此。


* **硬实时 CPU 隔离**：
* 内核启动参数包含 `isolcpus=7 nohz_full=7`，将 **CPU 核心 7**（大核）从 Linux 通用调度器中完全剥离，专供底层运控闭环独占。
* 开机脚本将 CPU 簇（`policy0/4/6`）全部锁定为 `performance` 最高性能模式。



---

## 二、 物理接口与 Linux 设备节点映射

### 1. 机身外部 7 大标准扩展接口

| 物理外观 | 官方接口定义 | 电气规格与推荐用途 |
| --- | --- | --- |
| **蓝色 USB 口** (×1) | **USB 3.0** | 5V / 900mA。接深度相机（RealSense 等）、高速存储或外置网卡 |
| **白色 USB 口** (×1) | **USB 2.0** | 5V / 500mA。接键鼠、USB 转串口模块等低速外设 |
| **RJ45 网口** (×1) | **千兆以太网 (`eth0`)** | 1000Mbps。接网口激光雷达、外挂算力板（Jetson/树莓派）或有线 SSH |
| **双电源输出口** (×2) | **12V 输出 / 24V 输出** | 为机背雷达、云台、算力板供电（**两路总功率上限 36W**） |
| **4Pin 卡扣口** (×2) | **UART 串口 / SBUS 总线** | 防震动卡扣端子。UART 接 GPS/单片机；SBUS 接第三方航模遥控接收机 |

### 2. Linux 内部总线与设备节点占用表

通过 `lsof` 与 `lsusb -t` 确认的底层硬件占用情况如下：

| Linux 设备节点 | 当前占用进程 | 实际对应硬件 | 二次开发权限 |
| --- | --- | --- | --- |
| `/dev/spidev0.0`<br>

<br>`/dev/spidev0.1` | `spline_daemon` | 双路 SPI 总线，直连下位机 MCU 控制 12 个关节电机 | **禁止触碰** |
| `/dev/ttyS1` | `imu_daemon` | 机载 IMU（16550A 高速串口，1.5M） | **禁止占用**（走 ROS 2 读取） |
| `/dev/ttyS3` | `dog_task` | 内部通信模块（SBUS 遥控接收机或 BMS） | **禁止占用** |
| `/dev/ttyUSB0` | `dog_task` | 板载 CH340（`1a86:7523`，挂于板载 Hub 下） | **禁止占用** |
| **`/dev/ttyS8`**<br>

<br>**`/dev/ttyS9`** | **空闲（未占用）** | 外部 4Pin UART 扩展串口（16550A，1.5M） | **可自由使用** |
| `/dev/ttyFIQ0` | `serial-getty` | 系统底层调试串口控制台 | 仅用于救砖调试 |
| `/dev/video11` | `video_stream` | MIPI-CSI 摄像头主视频源（1920×1080 NV12） | 建议走 ROS 2 或 RTSP 读取 |
| `/dev/i2c-0,2,6,7,9,10` | 系统驱动 | 板载 I2C 总线 | 按需使用 |

---

## 三、 系统服务与软件栈架构

整套系统由底层 **eCAL / LCM** 驱动硬件，通过桥接层接入 **ROS 2 Humble** 与 **Nav2 自主导航框架**，并由 **Zenoh** 提供跨机路由支持。

### 1. 核心 Systemd 服务

* **`robot-start.service`**：执行 `/usr/local/bin/robot_auto_run.sh`，负责锁 CPU 满血频率并拉起 `v4l2loopback` 视频虚拟复用设备。
* **`robot-launch.service`**：执行 `robot-launch server`，读取 `/opt/app_launch/` 下的配置，统一拉起运控、感知、导航与推流进程。
* **`rkaiq_3A.service` & `rknn_server.service**`：瑞芯微 ISP 图像调优引擎与 NPU 推理服务。
* **`robot-ap.service` / `hostapd` / `isc-dhcp-server**`：机载 Wi-Fi 热点与 DHCP 分配。
* **`ssh` / `vsftpd` / `adbd**`：远程终端、FTP 文件传输与 ADB 调试服务。

### 2. 核心后台进程

* **运控层**：`mc_ctrl`（实时优先级 NI `-19`，核心步态控制）、`dog_task`（主状态机）、`imu_daemon`、`spline_daemon`。
* **感知与图传层**：`detection_2d_node`（NI `-19`，NPU 2D 目标检测）、`video_stream`（读取 `/dev/video11` 推流）、`mediamtx`（RTSP 端口 `8554` / RTSPS `8322` / RTP `8000`）。
* **导航层**：`component_container`（Nav2 容器）、`tf_manager`、`navigo_error_agent`。

### 3. 重要目录索引

* `/opt/app_launch/`：所有模块启动脚本（`start_*.sh`）、环境变量（`*.env`）、`mediamtx.yml` 及各型号配置（`.robot_egg_launch*.yaml`）。
* `/userdata/log/`：机器狗运行日志目录。

---

## 四、 开发注意事项与避坑红线

* **解决 ROS 2 权限报错**：由于 `robot-launch` 以 `root` 运行且指向 `/home/firefly`，普通用户直接跑 `ros2` 会报 `.ros/log/python3.log Permission denied`。**不要**随意 `chown` 更改 `/home/firefly/.ros` 归属（以免影响后台服务），只需将日志重定向到 `/tmp` 即可。
* **保护只读根分区**：切勿强行 `remount` 修改 `/root-ro`，也不要删除 `/userdata` 下的系统覆盖层目录。

---

## 五、 二次开发快速上手指南

### 1. 配置开发环境

将以下两行写入 `~/.bashrc`，解决 ROS 2 环境变量与日志权限问题：

```bash
echo 'export ROS_LOG_DIR=/tmp' >> ~/.bashrc
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
source ~/.bashrc

```

### 2. 核心 ROS 2 话题速查（均为标准消息，无需私有 SDK）

| 分类 | 话题名称 | 消息类型 | 用途说明 |
| --- | --- | --- | --- |
| **速度控制** | `/cmd_vel` | `geometry_msgs/msg/Twist` | 控制前后（`linear.x`）、横移（`linear.y`）、转向（`angular.z`） |
| **模式切换** | `/mode_switch_cmd` | `std_msgs/msg/Int32` | 整数指令切换状态（站立、趴下、行走、阻尼等） |
| **关节反馈** | `/joint_states/mc` | `sensor_msgs/msg/JointState` | 实时获取 12 关节名称、角度、转速、力矩 |
| **位姿里程计** | `/odom/current_pose` | 里程计/位姿消息 | 机身当前位置与姿态 |
| **原始图像** | `/perception/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | 机载摄像头压缩图像流（推荐本机 OpenCV 直接订阅） |
| **检测结果** | `/perception/detection2d` / `3d` | 检测结果消息 | 机载 NPU 实时输出的 2D/3D 目标检测框 |
| **导航与地图** | `/map`、`/laser_scan`、`/start_navigation` | Nav2 标准话题 | 建图、激光雷达数据与自主导航触发 |

### 3. 常用验证命令与代码思路

**① 零风险读取关节状态与排查模式编号：**

```bash
# 读取一帧 12 关节实时数据
ros2 topic echo /joint_states/mc --once

# 监听遥控器操作时的模式切换指令（操作遥控器时运行，可反推出每个动作对应的整数）
ros2 topic echo /mode_switch_cmd

```

**② 获取视频流的两种方式：**

* **本机算法处理（最稳妥）**：在 Python 中使用 `rclpy` 订阅 `/perception/image_raw/compressed`，用 `cv2.imdecode` 解码即可直接送入 YOLO/OpenCV，无需折腾 RTSP 路径。
* **远程电脑拉流**：`mediamtx` 监听在 `8554` 端口。若日志未打印流路径，可直接查看 `/opt/app_launch/start_media_server.sh` 或在 `mediamtx.yml` 中确认 API 端口（通常为 `9997`）并查询活跃路径：
```bash
cat /opt/app_launch/start_media_server.sh

```



**③ 启用外置 4Pin 串口（`/dev/ttyS8` / `/dev/ttyS9`）：**

1. 断电状态下用万用表蜂鸣档测出与 USB 外壳导通的引脚（确定 **GND**），通电测出 3.3V/5V 引脚（确定 **VCC**）。
2. 将外设接入后，使用 `pyserial` 分别测试打开 `/dev/ttyS8` 和 `/dev/ttyS9`（或将 TX/RX 短接做自发自收环回测试），即可唯一锁定外壳 4Pin 口对应的设备号。