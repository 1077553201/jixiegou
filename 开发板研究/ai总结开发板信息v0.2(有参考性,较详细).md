# 智身科技钢镚系列机器狗主控板（Core-3588SJD4）完整技术档案与二次开发手册

## 一、 硬件与底层系统总览

该机器狗主控采用 **“Firefly（天启科技）商用核心板 + 智身科技自研四足载板”** 架构。系统底层沿用了 Firefly 官方设备树模板（`/proc/device-tree/model` 显示为 `Firefly AIO-3588SJD4 HDMI(Linux)`），但载板接口已针对四足机器人场景深度定制。

### 1. 核心硬件参数

| 项目 | 实测规格 | 备注 |
| --- | --- | --- |
| **核心板 / SoC** | Firefly **Core-3588SJD4** / **Rockchip RK3588S** | 8 核 64 位 ARM（`aarch64`） |
| **CPU 架构与频率** | **4×Cortex-A76**（408MHz ~ 2.352GHz）

**4×Cortex-A55**（408MHz ~ 1.800GHz） | L1d 384KiB / L1i 384KiB / L2 2.5MiB / L3 3MiB |
| **AI 算力 (NPU)** | **6 TOPS**（内置 RKNN NPU） | 系统已自启 `rknn_server.service` |
| **内存 (RAM)** | **8GB**（系统可用 `7.7Gi`，无 Swap） | 满载运行运控+视觉+导航后仅占用约 `1.0Gi`，**剩余约 `6.4Gi**` |
| **板载存储 (eMMC)** | **64GB**（`mmcblk0`，总容量 `58.3G`） | 用户可写空间约 **28GB** |
| **操作系统** | **Ubuntu 22.04.4 LTS**（arm64） | 预装 **ROS 2 Humble**（`/opt/ros/humble`） |
| **内核版本** | `Linux 5.10.160-rt78-preempt` | **PREEMPT_RT 硬实时内核** |
| **默认登录信息** | 主机名 `firefly` / 用户名 `firefly` | 后台核心服务均以 `root` 身份运行 |

### 2. 存储分区与防变砖机制（OverlayFS）

系统采用 **只读根分区 + 可写覆盖层** 的工业级防变砖设计（内核参数 `overlayroot=device:dev=PARTLABEL=userdata,fstype=ext4,mkfs=1`）：

| 分区 | 大小 | 挂载点 | 作用 |
| --- | --- | --- | --- |
| `mmcblk0p3` | 256M | `/boot` | 内核镜像与设备树 |
| `mmcblk0p6` | 24G（文件系统 6.9G） | `/root-ro` | **只读出厂系统镜像**（已用 95%） |
| `mmcblk0p7` | 33.8G（可用 28G） | `/userdata` | **可写数据层**，与 `/root-ro` 叠加为根目录 `/`，所有用户修改和日志（`/userdata/log`）均落盘于此 |

> **工程价值**：日常开发装包、改配置均不会破坏底层只读镜像；若系统被改坏，理论上清空 `/userdata` 的覆盖层即可恢复出厂状态。

### 3. 硬实时内核调优细节

从内核启动参数（`dmesg`）和自启脚本中提取的关键性能配置：

* **CPU 核心隔离**：`isolcpus=7 nohz_full=7` —— 将 **CPU 7**（其中一个 2.35GHz A76 大核）从 Linux 通用调度器中彻底隔离，并关闭周期性时钟中断，专供底层运控闭环独占。
* **满血频率锁定**：`/usr/local/bin/robot_auto_run.sh` 开机强制将三个 CPU 簇（`policy0`、`policy4`、`policy6`）的调频策略锁定为 `performance`。
* **网卡命名**：`net.ifnames=0` —— 强制使用传统的 `eth0`、`wlan0` 命名方式。

---

## 二、 物理接口与 Linux 设备节点映射

### 1. 机身外部 7 大扩展接口

| 物理外观 | 官方接口定义 | 电气规格与典型用途 |
| --- | --- | --- |
| **蓝色 USB 口** (×1) | **USB 3.0** | 5V / 最大 900mA（`xhci-hcd 5000M`）。接深度相机（RealSense 等）、高速存储、外置网卡 |
| **白色 USB 口** (×1) | **USB 2.0** | 5V / 最大 500mA（`480M`）。接键鼠、USB 转串口、无线接收器 |
| **RJ45 网口** (×1) | **千兆以太网 (`eth0`)** | 1000Mbps。接网口激光雷达、外挂算力板（Jetson/树莓派）或有线 SSH 调试 |
| **双电源输出口** (×2) | **12V 输出 / 24V 输出** | 给机背加装的雷达、云台、图传或算力板供电。**⚠️ 两路总功率上限 36W** |
| **4Pin 卡扣口** (×2) | **UART 串口 / SBUS 总线** | 防松脱卡扣端子。UART 接 GPS/RTK/单片机；SBUS 接第三方航模遥控器接收机 |

### 2. 内部硬件拓扑与设备节点占用表（实测 `lsof` + `lsusb -t`）

通过进程占用追踪，已完全摸清内部硬件连线与空闲扩展口：

| Linux 设备节点 | 硬件总线/芯片 | 当前占用进程 | 实际对应硬件 | 二次开发权限 |
| --- | --- | --- | --- | --- |
| **`/dev/spidev0.0`**

**`/dev/spidev0.1`** | 片上双路 SPI | `spline_daemon` | 直连下位机 MCU，驱动 12 个关节电机（系统未启用原生 SocketCAN） | **严禁触碰** |
| **`/dev/ttyS1`** | 16550A 串口 (`0xfeb40000`, 1.5M) | `imu_daemon` | 机载 IMU 惯性测量单元 | **严禁占用** |
| **`/dev/ttyS3`** | 16550A 串口 (`0xfeb60000`, 1.5M) | `dog_task` | 内部通信模块（大概率为 SBUS 遥控接收机或 BMS） | **严禁占用** |
| **`/dev/ttyUSB0`** | 沁恒 CH340 (`1a86:7523`) | `dog_task` | 焊在板载 USB Hub (`1a86:8091`) 下，连接另一路内部模块（如 BMS/灯控/语音） | **严禁占用** |
| **`/dev/ttyS8`**

**`/dev/ttyS9`** | 16550A 串口 (`0xfebb0000`/`0xfebc0000`, 1.5M) | **空闲（未占用）** | **外部 4Pin UART 扩展串口** | **可自由开发** |
| **`/dev/ttyFIQ0`** | UART (`0xfeb50000`) | `serial-getty` | 瑞芯微 FIQ 底层调试串口控制台 | 仅用于救砖 |
| **`/dev/video11`** | MIPI-CSI + ISP (`video0`~`19`) | `video_stream` | 机载摄像头主视频源（1920×1080 NV12） | 建议走 ROS 2 或 RTSP |
| **`/dev/i2c-0,2,6,7,9,10`** | 片上 I2C | 系统驱动 | 板载 I2C 总线 | 按需使用 |

* **内部无线网卡**：板载 USB Hub (`1a86:8091`) 下挂接 **联发科 MT7663**（`0e8d:7663`），负责放出热点 `ap0`（`192.168.234.1/24`），同时支持 `wlan0` 和 `p2p0`。

---

## 三、 软件架构、自启链路与视频流

### 1. 开机自启与 Systemd 服务

系统通过两个核心服务拉起全部机器人软件：

* **`robot-start.service`**
* 启动脚本：`/usr/local/bin/robot_auto_run.sh`（停止脚本：`robot_auto_run_stop.sh`）
* 核心动作：设置 Wi-Fi 区域为 `CN` → 锁定 CPU 满血模式 → 执行 `/opt/app_launch/start_v4l2loopback.sh` 创建虚拟视频设备。


* **`robot-launch.service`**
* 启动命令：`robot-launch server`（停止脚本：`/usr/local/bin/robot_launch_stop.sh`）
* 环境变量：`User=root`，`ROBOT_HOME=/home/firefly`，`ROBOT_LOG_DIR=/userdata/log`。


* **其他已运行辅助服务**：`rkaiq_3A.service`（ISP 3A 调优）、`rknn_server.service`（NPU 推理）、`robot-ap.service` + `hostapd` + `isc-dhcp-server`（热点）、`ssh`、`vsftpd`（FTP 传文件）、`adbd`（ADB 调试）、`avahi-daemon`（mDNS）。

### 2. 核心后台进程与实时优先级

系统底层采用 **eCAL / LCM** 进行低延迟通信，通过 `start_ecal2ros.sh` 桥接到 **ROS 2 Humble**，并内置 **Zenoh**（`start_zenoh_route.sh`）支持跨机通信。

| 进程名 | 优先级 (PR/NI) | 典型 CPU 占用 | 职责 |
| --- | --- | --- | --- |
| `dog_task` | 20 / 0 | ~52% | 机器狗主状态机与任务调度（占用 `ttyS3`、`ttyUSB0`） |
| `component_container` | 20 / 0 | ~42% | ROS 2 Nav2 导航与感知组件容器 |
| `detection_2d_node` | **1 / -19** | ~21% | 基于 NPU 的实时 2D 目标检测 |
| `mc_ctrl` (`./mc_ctrl r`) | **1 / -19** | ~10.5% | **核心运动控制器**（步态与平衡闭环） |
| `spline_daemon` | 20 / 0 | ~10.5% | 底层电机 SPI 通信守护进程 |
| `imu_daemon` | 20 / 0 | ~10.5% | IMU 数据采集守护进程 |
| `video_stream` | **-21 / 0** | ~10.5% | 摄像头采图与推流 |
| `mediamtx` | 20 / 0 | ~5.3% | 流媒体服务器（RTSP `:8554` / RTSPS `:8322` / RTP `:8000`） |
| `tf_manager` / `navigo_error_agent` | 20 / 0 | ~5–10% | 坐标变换管理与导航故障监控 |

### 3. 核心脚本目录（`/opt/app_launch/`）

厂商所有模块启动脚本和配置文件均集中在此目录：

* **启动配置**：`.robot_egg_launch*.yaml`（包含标准版、`nav` 导航版、`roamerx`、`xgw`/`xgwheavy`/`xgwhspd`、`zgws` 等不同机型配置）。
* **环境变量**：`launch_dog_task.env`、`launch_monitor.env`、`launch_ros.env`。
* **功能脚本**：`start_motion_control.sh`、`start_navigation.sh`、`start_det_inference.sh`、`start_ecal2ros.sh`、`start_lcm.sh`、`start_zenoh_route.sh`、`start_bag_record.sh`、`start_gpsd_chrony.sh`（时间同步）、`start_linuxptp.sh`（PTP 精密授时）、`start_zero_calibration.sh`（关节零点标定）。
* **视频推流**：
* 当前运行 `start_push_video.sh`：等待 `/dev/video11` 就绪后启动 `video_stream`。
* 备用脚本 `start_push_ffmedia.sh`：将 `/dev/video11` 设为 `1920x1080 NV12`，通过 `ffmedia_stream` 硬编码 H.264 推送至本机 `mediamtx` 的 TCP `8554` 端口。



---

## 四、 ROS 2 Humble 话题全景图

所有核心控制与状态话题均采用 **ROS 2 原生标准消息类型**，无需厂商私有 `.msg` 即可直接开发。

### 1. 已验证消息类型的核心接口

| 话题 | 消息类型 | 当前发布/订阅数 | 说明 |
| --- | --- | --- | --- |
| **`/cmd_vel`** | `geometry_msgs/msg/Twist` | 1 Pub / 1 Sub | 速度控制：`linear.x`（前后）、`linear.y`（横移）、`angular.z`（转向） |
| **`/mode_switch_cmd`** | `std_msgs/msg/Int32` | 0 Pub / 1 Sub | 整数指令切换机器狗模式（站立、趴下、行走、阻尼等） |
| **`/joint_states/mc`** | `sensor_msgs/msg/JointState` | 1 Pub / 0 Sub | 12 关节电机实时位置、速度、力矩反馈 |

### 2. 其他已开放的完整功能话题分类

* **运动与控制扩展**：`/motor_cmd`（底层电机直控，慎用）、`/cmd_vel_nav`、`/cmd_vel_smoothed`、`/cmd_vel_with_mc_trajectory`、`/set_desired_linear_vel_x`、`/set_desired_linear_vel_y`、`/set_desired_angular_vel_z`、`/speed_limit`。
* **状态、位姿与诊断**：`/odom/current_pose`、`/tf`、`/tf_static`、`/fault_info`、`/monitor`、`/uwb_id`、`/diagnostics`、`/diagnostics/nav_error*`、`/diagnostics/nav_lifecycle/*/state`。
* **视觉与感知**：
* `/perception/image_raw/compressed`（原始压缩图像，**推荐本机 OpenCV 直接订阅**）
* `/perception/image_vis/compressed`（带检测框的可视化图像）
* `/perception/detection2d`、`/perception/detection3d`、`/perception/target3d`
* `/laser_scan`（激光雷达数据）


* **Nav2 自主导航与探索**：`/map`、`/electronic_map`、`/electronic_fence`、`/exploration_map`、`/global_costmap/*`、`/local_costmap/*`、`/start_navigation`、`/navigation_state`、`/received_global_plan`、`/optimal_trajectory`、`/safe_drive_corridor`、`/topo_graph`。

---

## 五、 开发注意事项与避坑红线

1. **严禁向 CPU 7 绑核**
CPU 7 已被 `isolcpus=7` 隔离给实时运控。自己写 C++/Python 多线程或 AI 推理程序做绑核优化时，**只能使用 CPU 0–6**，否则会导致狗步态抖动甚至摔倒。
2. **解决 `ros2` 命令 `Permission denied` 报错（切勿乱改权限）**
* **原因**：`robot-launch.service` 以 `root` 运行且设置了 `ROBOT_HOME=/home/firefly`，导致 `/home/firefly/.ros/log/` 归属 `root`，普通用户 `firefly` 无法写入。
* **正确解法**：不要 `chown` 更改 `.ros` 目录权限，直接将日志目录重定向到 `/tmp`：
```bash
echo 'export ROS_LOG_DIR=/tmp' >> ~/.bashrc
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
source ~/.bashrc

```




3. **12V / 24V 电源输出口防烧板**
* 两路输出**总功率严禁超过 36W**。
* 接线前必须用万用表确认 12V/24V 对应接口及正负极，严禁误作充电口反向供电。


4. **控制权冲突与实机测试安全**
* `/cmd_vel` 默认已有 1 个发布者（导航或遥控桥接），发速度指令时注意不要与实体遥控器或 Nav2 冲突。
* 首次测试 `/cmd_vel` 或 `/mode_switch_cmd` 前，务必将机器狗架空（四脚离地）或置于空旷场地，手握遥控器随时准备急停。


5. **保护系统分区**
切勿强行 `remount` 修改 `/root-ro`，切勿误删 `/userdata` 下的系统覆盖层目录。

---

## 六、 二次开发实用技巧

### 1. 零风险摸清动作模式编号与关节数据

```bash
# 1. 读取一帧 12 关节的实时位置/速度/力矩（确认关节名称顺序）
ros2 topic echo /joint_states/mc --once

# 2. 反推 /mode_switch_cmd 的整数定义：运行此命令后，依次按遥控器站立/趴下/行走键观察输出
ros2 topic echo /mode_switch_cmd

```

### 2. 快速锁定外置 4Pin UART 对应 `/dev/ttyS8` 还是 `/dev/ttyS9`

1. **测线序**：断电状态下，用万用表蜂鸣档测出与 USB 金属外壳导通的引脚为 **GND**；通电测出有 3.3V/5V 电压的引脚为 **VCC**；其余两根为 TX/RX。
2. **环回测试**：用杜邦线短接 TX 和 RX，用 `pyserial` 分别向 `/dev/ttyS8` 和 `/dev/ttyS9` 发测试字符串，能原样收到的那个节点就是外壳 4Pin 串口。

### 3. 机载视觉开发推荐路线

* **本机跑算法（最推荐）**：直接用 Python `rclpy` 订阅 `/perception/image_raw/compressed`，用 `cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)` 解码，即可零折腾送入 OpenCV 或自己的 RKNN 模型（可复用 6 TOPS NPU，注意错开与 `detection_2d_node` 的资源争抢，必要时可在 `/opt/app_launch/` 中关闭默认检测节点）。
* **远程电脑看图传**：通过 `mediamtx`（端口 `8554`）拉流，具体流路径可通过查看 `/opt/app_launch/start_media_server.sh` 或排查 `mediamtx.yml` 中的 API 端口（默认通常为 `9997`）获取。

### 4. 常用维护命令速查

```bash
# 查看机器狗服务运行状态
sudo systemctl status robot-launch.service robot-start.service

# 临时重启机器人业务栈（调试配置后使用）
sudo systemctl restart robot-launch.service

# 查看实时运控与系统日志
ls -lt /userdata/log/

```