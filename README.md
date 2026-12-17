# MindVision Zero-Copy ROS 2 Workspace

基于 **CycloneDDS + Eclipse Iceoryx（RMW Loaned Messages）** 的 MindVision 工业相机零拷贝驱动工程，采用 **Raw Bayer 传输**、**不等待慢消费者策略** 与 **四层自愈机制**，并严格遵守单一职责原则（SRP）划分功能包与模块。

---

## 目录架构（SRP 分层）

```text
MindVision_Ros/
├── config/
│   ├── cyclonedds.xml                  # 开启 CycloneDDS SharedMemory (Iceoryx)
│   ├── roudi_config.toml               # Iceoryx MemPool 预分配（含 2.5MiB Raw Bayer 专用池）
│   └── run_env.sh                      # 虚拟机环境检查与变量加载脚本
└── ros2_ws/src/
    ├── mindvision_msgs/                # [职责1] 纯 POD 定长消息接口（has_fixed_size == true）
    │   └── msg/RawBayerImage.msg
    ├── mindvision_camera/              # [职责2] 相机驱动节点
    │   ├── include/mindvision_camera/
    │   │   ├── camera_types.hpp        # 状态/配置/非持有帧视图定义
    │   │   ├── sdk_raii.hpp            # RAII 守卫（自动 CameraReleaseImageBuffer）
    │   │   ├── mindvision_device.hpp   # 纯 SDK 硬件封装（零 ROS 依赖）
    │   │   ├── loaned_image_publisher.hpp # RMW 租借共享发布与池耗尽恢复（零 SDK 依赖）
    │   │   └── mindvision_node.hpp     # 节点编排层（参数、线程调度、状态机自愈）
    │   ├── config/camera_params.yaml
    │   └── launch/mindvision_camera.launch.py
    └── mindvision_consumer_example/    # [职责3] 跨进程 1 对 N 零拷贝订阅示例
        ├── include/mindvision_consumer_example/
        │   ├── bayer_zero_copy_decoder.hpp # 零拷贝 cv::Mat 视图封装 & ROI-first Debayer
        │   └── consumer_node.hpp       # const RawBayerImage& 零拷贝回调 + 延迟/丢帧统计
```

---

## 虚拟机（Ubuntu Linux）编译与运行指南

### 1. 安装依赖（以 ROS 2 Humble 为例，Jazzy 将 `humble` 替换为 `jazzy`）

```bash
sudo apt update
sudo apt install -y \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-iceoryx-posh \
  libopencv-dev \
  python3-colcon-common-extensions
```

同时安装 MindVision Linux SDK（确保 `CameraApi.h` 与 `libMVSDK.so` 在系统目录，或设置 `export MVSDK_ROOT=/path/to/mvsdk`，并确认已配置 USB 相机 `udev` 权限规则）。

> 若使用 Docker 容器运行，请务必在 `docker run` 时添加 `--shm-size=512m`（默认 64MB 不足以容纳 `roudi_config.toml` 共享内存池）；普通虚拟机可通过 `df -h /dev/shm` 确认可用空间。

### 2. 编译工作空间

```bash
cd /home/xh/RM/MD_Ros2_package/ros2_ws   # 替换为你的仓库路径
source /opt/ros/humble/setup.bash
colcon build --symlink-install
# 如 MindVision SDK 不在默认系统路径，显式传入：
# colcon build --symlink-install --cmake-args -DMVSDK_ROOT=/opt/MindVision
```

### 3. 启动顺序（在仓库根目录下依次开启 3 个终端）

> 若当前环境之前用默认 FastDDS 启动过 `ros2` 命令，切换 RMW 前请先执行一次 `ros2 daemon stop` 清理旧守护进程。

**终端 1：启动 Eclipse Iceoryx RouDi 守护进程**
```bash
cd /home/xh/RM/MD_Ros2_package
source /opt/ros/humble/setup.bash
iox-roudi -c config/roudi_config.toml
```

**终端 2：启动 MindVision 零拷贝相机节点**
```bash
cd /home/xh/RM/MD_Ros2_package
source config/run_env.sh
ros2 launch mindvision_camera mindvision_camera.launch.py
```

**终端 3：启动零拷贝订阅消费示例（可同时启动多个验证 1 对 N）**
```bash
cd /home/xh/RM/MD_Ros2_package
source config/run_env.sh
ros2 run mindvision_consumer_example raw_bayer_consumer_node --ros-args -p debayer_center_roi:=true
```

---

## 关键自愈与防阻塞机制说明

1. **先借 RMW Chunk，再锁 SDK 缓冲**：`LoanedImagePublisher::acquire_loan()` 发生在 `MindVisionDevice::grab_frame()` 之前；RMW 池异常时绝不锁定 SDK Ring Buffer，且正常拷贝后由 `SdkFrameGuard` 在 `publish()` 前立即归还 SDK 槽位。
2. **不等待慢消费者**：QoS 强制 `BestEffort + KeepLast(1) + Volatile`，配合 Iceoryx 默认 `DISCARD_OLDEST_DATA` 策略，慢消费进程只覆盖自身最旧数据而不拖慢发布端。
3. **RMW 卡顿恢复清旧帧**：`acquire_loan()` 一旦触发过 `RCLError` 退避，下一次取图前会自动调用 `CameraClearBuffer()` 清空积压旧帧。
4. **SDK 掉线/异常指数退避重连**：启动无相机或运行期连续超时/报错（含 `-1`），状态机自动进入 `RECOVERING` 执行 `CameraStop -> CameraUnInit -> 指数退避 -> 重新初始化开流`。

---

## 按实际相机分辨率裁剪内存

`RawBayerImage.msg` 默认固定容量为 `uint8[2304000]`（支持最大 `1920x1200` 8-bit Raw Bayer）。若相机最大分辨率为 `1280x1024`（`1310720` 字节）：
1. 将 `ros2_ws/src/mindvision_msgs/msg/RawBayerImage.msg` 中的 `uint8[2304000]` 改为 `uint8[1310720]`；
2. 将 `config/roudi_config.toml` 中最后一段 MemPool 的 `size` 改为 `1572864`（1.5 MiB）以节省 `/dev/shm` 空间。

