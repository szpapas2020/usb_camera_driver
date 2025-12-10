# USB Camera Driver

基于 V4L2 API 的 USB 摄像头 ROS 驱动，参考 `mvs_ros_driver` 的结构设计。

## 功能特性

- 使用 V4L2 API 直接访问 USB 摄像头设备
- **通过设备序列号/bus_info 识别设备**：即使设备路径变化，也能通过唯一标识符找到正确设备
- **自动检测可用设备**：当指定设备不存在时，自动查找并切换到可用设备
- **运行时设备恢复**：当设备在运行时断开或路径变化时，自动检测并重新连接设备
- 支持通过参数设置设备路径（默认 `/dev/video2`）
- 支持通过设备索引选择设备（如 `device_index:=2` 对应 `/dev/video2`）
- 支持 MJPEG 和 YUYV 格式
- 发布图像到 ROS topic
- 可选发布相机信息（CameraInfo）

## 编译

```bash
cd ~/ros_ws
catkin_make
source devel/setup.bash
```

## 使用方法

### 基本使用（使用默认设备 /dev/video2）

```bash
roslaunch usb_camera_driver usb_camera.launch
```

### 指定设备路径

```bash
roslaunch usb_camera_driver usb_camera.launch device:=/dev/video0
```

### 使用设备序列号/bus_info/设备名称（最推荐，最稳定）

首先查看设备信息：
```bash
v4l2-ctl --list-devices
```

输出示例：
```
DECXIN Camera: DECXIN Camera (usb-0000:00:14.0-1):
	/dev/video3
	/dev/video4
```

然后使用设备名称、bus_info 或序列号来选择设备：
```bash
# 方法1: 使用设备名称（最简单，推荐）
roslaunch usb_camera_driver usb_camera.launch device_serial:="DECXIN"

# 方法2: 使用 bus_info 的一部分来匹配设备
roslaunch usb_camera_driver usb_camera.launch device_serial:="usb-0000:00:14.0-1"

# 方法3: 使用部分匹配（只要 bus_info 包含该字符串即可）
roslaunch usb_camera_driver usb_camera.launch device_serial:="1.4"
```

**匹配规则**：`device_serial` 参数会在以下字段中查找匹配：
- 设备名称（card）：如 "DECXIN Camera"
- 总线信息（bus_info）：如 "usb-0000:00:14.0-1"
- 序列号（serial）

**优点**：即使设备路径从 `/dev/video3` 变成 `/dev/video4`，只要设备名称或 bus_info 包含指定字符串，就能找到正确的设备。

### 使用设备索引

```bash
# 使用设备索引 2（对应 /dev/video2）
roslaunch usb_camera_driver usb_camera.launch device_index:=2

# 使用设备索引 3（对应 /dev/video3）
roslaunch usb_camera_driver usb_camera.launch device_index:=3
```

### 自动检测设备（默认启用）

当指定设备不存在时，驱动会自动查找可用设备：
- 优先选择 `/dev/video2`
- 如果不存在，使用第一个可用的设备

```bash
# 自动检测模式（默认）
roslaunch usb_camera_driver usb_camera.launch auto_detect_device:=true

# 禁用自动检测（如果设备不存在则失败）
roslaunch usb_camera_driver usb_camera.launch auto_detect_device:=false
```

### 自定义参数

```bash
roslaunch usb_camera_driver usb_camera.launch \
    device_index:=2 \
    width:=1280 \
    height:=720 \
    fps:=30 \
    image_topic:=/camera/image_raw \
    frame_id:=camera_frame
```

## 参数说明

- `device_serial`: 设备序列号、bus_info 或设备名称（优先级最高，默认: `""`）
  - 通过 `v4l2-ctl --list-devices` 查看设备信息
  - 支持部分匹配，会在设备名称（card）、bus_info 和序列号中查找
  - 即使设备路径变化，也能通过设备名称或 bus_info 找到正确设备
  - 例如：`device_serial:="DECXIN"`（匹配设备名称）或 `device_serial:="usb-0000:00:14.0-1"`（匹配 bus_info）
- `device_index`: 设备索引（默认: `-1`，表示不使用索引）
  - 例如：`device_index:=2` 对应 `/dev/video2`
- `device`: 摄像头设备路径（默认: `/dev/video2`）
- `auto_detect_device`: 是否自动检测设备（默认: `true`）
  - 当指定设备不存在时，自动查找并切换到可用设备
- `width`: 图像宽度（默认: 640）
- `height`: 图像高度（默认: 480）
- `fps`: 帧率（默认: 30）
- `image_topic`: 图像话题名称（默认: `image_raw`）
- `frame_id`: 坐标系名称（默认: `camera_frame`）
- `publish_camera_info`: 是否发布相机信息（默认: `true`）

## 发布的话题

- `image_raw` (sensor_msgs/Image): 图像数据
- `image_raw/camera_info` (sensor_msgs/CameraInfo): 相机标定信息（如果启用）

## 查看图像

```bash
# 使用 image_view
rosrun image_view image_view image:=/image_raw

# 或使用 rviz
rviz
# 添加 Image display，设置 Image Topic 为 /image_raw
```

## 注意事项

1. 确保有权限访问 `/dev/video*` 设备（可能需要将用户添加到 `video` 组）
2. 设备路径可以通过 `v4l2-ctl --list-devices` 查看
3. **设备路径变化处理**：
   - **初始化时**：如果 `/dev/video2` 突然变成 `/dev/video3`，启用 `auto_detect_device`（默认启用）后会自动找到新设备
   - **运行时**：当设备在运行时断开或路径变化时，驱动会自动检测并尝试重新连接：
     - 如果配置了 `device_serial`，会优先通过序列号/设备名称查找设备
     - 如果配置了 `device_index`，会尝试使用索引查找设备
     - 最后会尝试自动检测可用设备
     - 重新连接成功后会自动恢复图像流
   - **推荐配置**：使用 `device_serial` 参数指定设备名称（如 `"DECXIN"`），这样即使设备路径变化也能稳定找到设备
4. 支持的像素格式：MJPEG、YUYV
5. 相机标定参数需要根据实际相机进行修改（在代码中 `initCameraInfo()` 函数）

## 设备路径变化问题

如果遇到设备路径从 `/dev/video2` 变成 `/dev/video3` 的情况：

**解决方案 1：使用设备名称/bus_info（最推荐，最稳定）**
```bash
# 1. 首先查看设备信息
v4l2-ctl --list-devices

# 2. 使用设备名称来选择设备（最简单，推荐）
roslaunch usb_camera_driver usb_camera.launch device_serial:="DECXIN"

# 或使用 bus_info 来选择设备（即使路径变化也能找到）
roslaunch usb_camera_driver usb_camera.launch device_serial:="usb-0000:00:14.0-1"
```

**解决方案 2：使用自动检测（默认启用）**
```bash
# 默认已启用自动检测，驱动会自动找到可用设备
roslaunch usb_camera_driver usb_camera.launch
```

**解决方案 3：使用设备索引**
```bash
# 如果知道设备索引，直接指定
roslaunch usb_camera_driver usb_camera.launch device_index:=3
```

**查看当前可用设备**
```bash
# 方法1: 使用 v4l2-ctl
v4l2-ctl --list-devices

# 方法2: 驱动启动时会列出所有可用设备及其 bus_info
roslaunch usb_camera_driver usb_camera.launch
# 查看日志输出中的 "Found video device" 信息，包含 bus_info
```

## 运行时设备恢复功能

当 USB 设备在运行时断开连接或设备路径发生变化时（例如从 `/dev/video2` 变成 `/dev/video3`），驱动会自动检测并尝试重新连接：

### 工作原理

1. **错误检测**：当 `grabFrame()` 返回设备错误（`ENODEV` 或 `EINVAL`）时，驱动会检测设备是否仍然可用
2. **自动重连**：如果设备不可用，驱动会：
   - 关闭当前设备连接
   - 等待 0.5 秒让设备稳定
   - 按照优先级尝试重新连接：
     - **优先级1**：如果配置了 `device_serial`，通过设备序列号/名称查找设备
     - **优先级2**：如果配置了 `device_index`，尝试使用索引查找设备
     - **优先级3**：自动检测所有可用设备
   - 重新打开设备并恢复图像流
3. **连续失败保护**：如果连续失败次数超过 10 次，会触发额外的重连尝试

### 日志示例

当设备恢复时，你会看到类似以下的日志：
```
[WARN] Device error detected (errno=19: No such device), checking device availability...
[WARN] Device is no longer available, attempting to reconnect...
[WARN] Device lost, attempting to reconnect...
[INFO] Trying to reconnect using device serial: DECXIN
[INFO] Found device by serial/card: /dev/video3 - DECXIN Camera (bus: usb-0000:00:14.0-1)
[INFO] Successfully reconnected to device: /dev/video3
[INFO] Streaming started
```

### 最佳实践

为了确保设备恢复功能正常工作，建议：

1. **使用设备序列号/名称**：在配置文件中设置 `device_serial: "DECXIN"`，这样即使设备路径变化也能找到正确设备
2. **监控日志**：注意观察日志中的设备恢复信息
3. **检查权限**：确保有权限访问所有可能的设备路径（`/dev/video*`）

