#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/SetCameraInfo.h>
#include <opencv2/opencv.hpp>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <errno.h>
#include <dirent.h>
#include <string>
#include <cstring>
#include <signal.h>
#include <vector>
#include <algorithm>
#include <cctype>
#include <sstream>
#include <iomanip>
#include <thread>
#include <memory>

class USBCameraDriver {
private:
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    image_transport::ImageTransport it_;
    image_transport::Publisher image_pub_;
    ros::Publisher camera_info_pub_;
    ros::ServiceServer set_camera_info_srv_;
    
    std::string device_path_;
    int device_index_;  // 设备索引（如 0, 1, 2 对应 video0, video1, video2）
    std::string device_serial_;  // 设备序列号或唯一标识符
    int camera_fd_;
    int width_;
    int height_;
    int fps_;
    std::string frame_id_;
    std::string image_topic_;
    bool publish_camera_info_;
    bool auto_detect_device_;  // 是否自动检测设备
    
    // 设备信息结构
    struct DeviceInfo {
        std::string path;
        std::string card;      // 设备名称
        std::string driver;   // 驱动名称
        std::string bus_info; // 总线信息（可能包含序列号）
        std::string serial;   // 序列号（从 bus_info 或其他方式获取）
    };
    
    // 分辨率信息结构
    struct Resolution {
        int width;
        int height;
        std::vector<int> fps_list;  // 支持的帧率列表
    };
    
    cv::Mat frame_;
    bool exit_flag_;
    bool streaming_started_;
    uint32_t pixel_format_;
    int trigger_mode_;  // 0: 连续输出, 1: 软件触发, 2: 外部触发
    ros::Time last_trigger_time_;  // 上次触发时间（用于软件触发模式）
    bool use_spin_once_;  // 多实例时由外部 spinner 处理回调
    
    // V4L2 buffers
    struct Buffer {
        void* start;
        size_t length;
    };
    std::vector<Buffer> buffers_;
    int n_buffers_;
    
    // Camera info
    sensor_msgs::CameraInfo camera_info_msg_;

public:
    USBCameraDriver()
        : USBCameraDriver(ros::NodeHandle(), ros::NodeHandle("~")) {}

    USBCameraDriver(const ros::NodeHandle& nh, const ros::NodeHandle& private_nh) 
        : nh_(nh),
          private_nh_(private_nh),
          it_(nh_),
          camera_fd_(-1),
          exit_flag_(false),
          streaming_started_(false),
          n_buffers_(0),
          device_index_(-1),
          use_spin_once_(true) {
        
        // 从参数服务器读取配置
        std::string device_param;
        private_nh_.param<std::string>("device", device_param, "/dev/video0");
        private_nh_.param<int>("device_index", device_index_, -1);  // 设备索引
        
        // 调试：检查参数是否存在
        std::string param_name = private_nh_.resolveName("device_serial");
        bool param_exists = private_nh_.hasParam("device_serial");
        ROS_INFO("Parameter 'device_serial' exists: %d, full name: %s", param_exists, param_name.c_str());
        
        // 尝试多种方式读取参数（可能是字符串或数字类型）
        XmlRpc::XmlRpcValue xml_value;
        if (private_nh_.getParam("device_serial", xml_value)) {
            // 参数存在，尝试转换为字符串
            if (xml_value.getType() == XmlRpc::XmlRpcValue::TypeString) {
                device_serial_ = static_cast<std::string>(xml_value);
                ROS_INFO("Read device_serial as string: '%s'", device_serial_.c_str());
            } else if (xml_value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
                // 如果是数字类型，转换为字符串（去掉不必要的零）
                double num_value = static_cast<double>(xml_value);
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(10) << num_value;
                device_serial_ = oss.str();
                // 去掉末尾的零和小数点
                device_serial_.erase(device_serial_.find_last_not_of('0') + 1, std::string::npos);
                device_serial_.erase(device_serial_.find_last_not_of('.') + 1, std::string::npos);
                ROS_INFO("Read device_serial as number, converted to string: '%s'", device_serial_.c_str());
            } else if (xml_value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
                // 如果是整数类型，转换为字符串
                int int_value = static_cast<int>(xml_value);
                device_serial_ = std::to_string(int_value);
                ROS_INFO("Read device_serial as int, converted to string: '%s'", device_serial_.c_str());
            } else {
                ROS_WARN("device_serial parameter exists but has unexpected type: %d", xml_value.getType());
                private_nh_.param<std::string>("device_serial", device_serial_, "");
            }
        } else {
            // 如果 getParam 失败，使用 param 带默认值
            private_nh_.param<std::string>("device_serial", device_serial_, "");
            ROS_INFO("Read device_serial using param (with default): '%s' (length: %zu)", device_serial_.c_str(), device_serial_.length());
        }
        
        // 调试：列出所有包含 device_serial 的参数
        std::vector<std::string> param_names;
        if (private_nh_.getParamNames(param_names)) {
            ROS_INFO("Searching for device_serial in %zu parameters...", param_names.size());
            for (const auto& param_key : param_names) {
                if (param_key.find("device_serial") != std::string::npos) {
                    std::string param_value;
                    if (private_nh_.getParam(param_key, param_value)) {
                        ROS_INFO("  Found: %s = '%s'", param_key.c_str(), param_value.c_str());
                    } else {
                        ROS_INFO("  Found but cannot read: %s", param_key.c_str());
                    }
                }
            }
        }
        
        // 尝试从全局命名空间读取
        ros::NodeHandle global_nh;
        std::string global_param_name = "/usb_camera_node/device_serial";
        std::string global_value;
        if (global_nh.getParam(global_param_name, global_value)) {
            ROS_INFO("Read from global namespace: %s = '%s'", global_param_name.c_str(), global_value.c_str());
            device_serial_ = global_value;  // 使用全局命名空间的值
        }
        
        private_nh_.param<bool>("auto_detect_device", auto_detect_device_, false);
        private_nh_.param<int>("width", width_, 640);
        private_nh_.param<int>("height", height_, 480);
        private_nh_.param<int>("fps", fps_, 30);
        private_nh_.param<std::string>("frame_id", frame_id_, "camera_frame");
        // 支持从 TopicName 或 image_topic 读取话题名称（兼容 YAML 配置文件）
        if (!private_nh_.getParam("TopicName", image_topic_)) {
            private_nh_.param<std::string>("image_topic", image_topic_, "image_raw");
        }
        private_nh_.param<bool>("publish_camera_info", publish_camera_info_, true);
        // 支持从 TriggerMode 或 trigger_mode 读取触发模式（兼容 YAML 配置文件）
        if (!private_nh_.getParam("TriggerMode", trigger_mode_)) {
            private_nh_.param<int>("trigger_mode", trigger_mode_, 2);  // 0: 连续输出, 1: 软件触发, 2: 外部触发（默认）
        }
        
        // 如果指定了设备索引，使用索引；否则使用设备路径
        if (device_index_ >= 0) {
            device_path_ = "/dev/video" + std::to_string(device_index_);
            ROS_INFO("Using device index: %d -> %s", device_index_, device_path_.c_str());
        } else {
            device_path_ = device_param;
            // 从路径中提取索引（如果路径是 /dev/videoX 格式）
            if (device_path_.find("/dev/video") == 0) {
                std::string index_str = device_path_.substr(10);
                try {
                    device_index_ = std::stoi(index_str);
                } catch (...) {
                    device_index_ = -1;
                }
            }
        }
        
        ROS_INFO("USB Camera Driver initialized");
        ROS_INFO("Device: %s", device_path_.c_str());
        ROS_INFO("Device serial: '%s' (empty: %d)", device_serial_.c_str(), device_serial_.empty());
        ROS_INFO("Device index: %d", device_index_);
        ROS_INFO("Auto detect device: %d", auto_detect_device_);
        ROS_INFO("Resolution: %dx%d", width_, height_);
        ROS_INFO("FPS: %d", fps_);
        const char* trigger_mode_str[] = {"Continuous", "Software trigger", "External trigger"};
        ROS_INFO("Trigger mode: %d (%s)", trigger_mode_, 
                trigger_mode_ >= 0 && trigger_mode_ <= 2 ? trigger_mode_str[trigger_mode_] : "Unknown");
        
        // 初始化相机信息
        initCameraInfo();
    }
    
    ~USBCameraDriver() {
        closeCamera();
    }
    
    void initCameraInfo() {
        camera_info_msg_.header.frame_id = frame_id_;
        camera_info_msg_.width = width_;
        camera_info_msg_.height = height_;
        camera_info_msg_.distortion_model = "plumb_bob";
        
        // 设置默认相机内参（需要根据实际相机标定结果修改）
        camera_info_msg_.D.resize(5, 0.0);
        camera_info_msg_.K.fill(0.0);
        camera_info_msg_.K[0] = width_;  // fx
        camera_info_msg_.K[2] = width_ / 2.0;  // cx
        camera_info_msg_.K[4] = height_;  // fy
        camera_info_msg_.K[5] = height_ / 2.0;  // cy
        camera_info_msg_.K[8] = 1.0;
        
        camera_info_msg_.R.fill(0.0);
        camera_info_msg_.R[0] = 1.0;
        camera_info_msg_.R[4] = 1.0;
        camera_info_msg_.R[8] = 1.0;
        
        camera_info_msg_.P.fill(0.0);
        camera_info_msg_.P[0] = width_;  // fx
        camera_info_msg_.P[2] = width_ / 2.0;  // cx
        camera_info_msg_.P[5] = height_;  // fy
        camera_info_msg_.P[6] = height_ / 2.0;  // cy
        camera_info_msg_.P[10] = 1.0;
    }
    
    // 获取设备的详细信息
    DeviceInfo getDeviceInfo(const std::string& device_path) {
        DeviceInfo info;
        info.path = device_path;
        
        int fd = open(device_path.c_str(), O_RDWR);
        if (fd >= 0) {
            struct v4l2_capability cap;
            memset(&cap, 0, sizeof(cap));
            if (ioctl(fd, VIDIOC_QUERYCAP, &cap) >= 0) {
                info.card = std::string((char*)cap.card);
                info.driver = std::string((char*)cap.driver);
                info.bus_info = std::string((char*)cap.bus_info);
                
                // 尝试从 bus_info 中提取序列号
                // bus_info 格式可能是: "usb-0000:00:14.0-1.4" 或包含序列号
                // 也可以尝试通过 udev 或其他方式获取
                info.serial = info.bus_info;  // 暂时使用 bus_info 作为唯一标识
                
                // 尝试通过 v4l2-ctl 获取序列号（如果可用）
                // 或者解析 bus_info 中的信息
            }
            close(fd);
        }
        return info;
    }
    
    // 枚举所有可用的视频设备及其信息
    std::vector<DeviceInfo> enumerateVideoDevices() {
        std::vector<DeviceInfo> devices;
        DIR* dir = opendir("/dev");
        if (dir == NULL) {
            ROS_ERROR("Failed to open /dev directory");
            return devices;
        }
        
        struct dirent* entry;
        while ((entry = readdir(dir)) != NULL) {
            std::string name = entry->d_name;
            if (name.find("video") == 0) {
                std::string device_path = "/dev/" + name;
                // 检查设备是否可访问且支持视频捕获
                int fd = open(device_path.c_str(), O_RDWR);
                if (fd >= 0) {
                    struct v4l2_capability cap;
                    memset(&cap, 0, sizeof(cap));
                    if (ioctl(fd, VIDIOC_QUERYCAP, &cap) >= 0) {
                        if (cap.capabilities & V4L2_CAP_VIDEO_CAPTURE) {
                            DeviceInfo info = getDeviceInfo(device_path);
                            devices.push_back(info);
                            ROS_INFO("Found video device: %s - %s (bus: %s)", 
                                    device_path.c_str(), info.card.c_str(), info.bus_info.c_str());
                        }
                    }
                    close(fd);
                }
            }
        }
        closedir(dir);
        
        // 按设备路径排序
        std::sort(devices.begin(), devices.end(), 
                 [](const DeviceInfo& a, const DeviceInfo& b) { return a.path < b.path; });
        return devices;
    }
    
    // 查找可用的设备
    bool findAvailableDevice() {
        std::vector<DeviceInfo> devices = enumerateVideoDevices();
        
        if (devices.empty()) {
            ROS_ERROR("No video capture devices found");
            return false;
        }
        
        ROS_INFO("Found %zu video device(s):", devices.size());
        for (size_t i = 0; i < devices.size(); ++i) {
            ROS_INFO("  [%zu] %s - %s (bus: %s)", 
                    i, devices[i].path.c_str(), devices[i].card.c_str(), devices[i].bus_info.c_str());
        }
        
        // 优先级1: 如果指定了设备序列号，通过序列号/名称匹配
        if (!device_serial_.empty()) {
            ROS_INFO("Searching for device with serial/bus_info/card containing: %s", device_serial_.c_str());
            for (const auto& dev : devices) {
                // 匹配 card（设备名称）、bus_info 或 serial（可能包含序列号）
                // 使用部分匹配，只要包含指定字符串即可
                ROS_DEBUG("Checking device: %s - %s (bus: %s)", 
                         dev.path.c_str(), dev.card.c_str(), dev.bus_info.c_str());
                if (dev.card.find(device_serial_) != std::string::npos ||
                    dev.bus_info.find(device_serial_) != std::string::npos ||
                    dev.serial.find(device_serial_) != std::string::npos ||
                    dev.bus_info == device_serial_ ||
                    dev.serial == device_serial_ ||
                    dev.card == device_serial_) {
                    device_path_ = dev.path;
                    ROS_INFO("Found device by serial/card: %s - %s (bus: %s)", 
                            device_path_.c_str(), dev.card.c_str(), dev.bus_info.c_str());
                    return true;
                }
            }
            ROS_ERROR("Device with serial/bus_info/card containing '%s' not found!", device_serial_.c_str());
            ROS_ERROR("Available devices:");
            for (const auto& dev : devices) {
                ROS_ERROR("  %s - %s (bus: %s)", dev.path.c_str(), dev.card.c_str(), dev.bus_info.c_str());
            }
            // 如果明确指定了device_serial但没找到，返回false，不继续查找其他设备
            return false;
        }
        
        // 优先级2: 如果指定了设备索引，尝试使用该索引
        if (device_index_ >= 0) {
            std::string expected_path = "/dev/video" + std::to_string(device_index_);
            for (const auto& dev : devices) {
                if (dev.path == expected_path) {
                    device_path_ = dev.path;
                    ROS_INFO("Using specified device index: %s - %s", 
                            device_path_.c_str(), dev.card.c_str());
                    return true;
                }
            }
            ROS_WARN("Specified device %s not found, trying alternatives", expected_path.c_str());
        }
        
        // 优先级3: 如果指定了设备路径，尝试使用该路径
        if (device_index_ < 0 && device_serial_.empty()) {
            for (const auto& dev : devices) {
                if (dev.path == device_path_) {
                    ROS_INFO("Using specified device: %s - %s", 
                            device_path_.c_str(), dev.card.c_str());
                    return true;
                }
            }
            ROS_WARN("Specified device %s not found, trying alternatives", device_path_.c_str());
        }
        
        // 优先级4: 自动选择：优先选择 video0，如果不存在则查找包含常见关键词的设备
        std::string preferred = "/dev/video0";
        for (const auto& dev : devices) {
            if (dev.path == preferred) {
                device_path_ = dev.path;
                ROS_INFO("Using preferred device: %s - %s", 
                        device_path_.c_str(), dev.card.c_str());
                return true;
            }
        }
        
        // 优先级5: 查找包含常见摄像头品牌/型号关键词的设备
        // 优先选择包含这些关键词的设备（按优先级排序）
        std::vector<std::string> preferred_keywords = {"DECXIN", "USB", "Camera", "Webcam"};
        for (const auto& keyword : preferred_keywords) {
            for (const auto& dev : devices) {
                // 检查设备名称是否包含关键词（不区分大小写）
                std::string card_lower = dev.card;
                std::transform(card_lower.begin(), card_lower.end(), card_lower.begin(), ::tolower);
                std::string keyword_lower = keyword;
                std::transform(keyword_lower.begin(), keyword_lower.end(), keyword_lower.begin(), ::tolower);
                
                if (card_lower.find(keyword_lower) != std::string::npos) {
                    device_path_ = dev.path;
                    ROS_INFO("Using device with keyword '%s': %s - %s", 
                            keyword.c_str(), device_path_.c_str(), dev.card.c_str());
                    return true;
                }
            }
        }
        
        // 使用第一个可用设备
        device_path_ = devices[0].path;
        ROS_WARN("Using first available device: %s - %s", 
                device_path_.c_str(), devices[0].card.c_str());
        return true;
    }
    
    bool openCamera() {
        // 检查设备是否存在
        int device_exists = access(device_path_.c_str(), F_OK);
        ROS_INFO("openCamera() called - device_path: '%s', exists: %d, device_serial: '%s' (empty: %d), auto_detect: %d", 
                device_path_.c_str(), device_exists == 0, device_serial_.c_str(), device_serial_.empty(), auto_detect_device_);
        
        // 如果指定了device_serial，或者启用自动检测，或者设备不存在，尝试查找可用设备
        bool should_find_device = !device_serial_.empty() || auto_detect_device_ || device_exists != 0;
        ROS_INFO("Should find device: %d (serial_empty: %d, auto_detect: %d, device_exists: %d)", 
                should_find_device, device_serial_.empty(), auto_detect_device_, device_exists == 0);
        
        if (should_find_device) {
            ROS_INFO("Calling findAvailableDevice() - device_serial: '%s', auto_detect: %d, device_path: '%s'", 
                    device_serial_.c_str(), auto_detect_device_, device_path_.c_str());
            if (!findAvailableDevice()) {
                ROS_ERROR("findAvailableDevice() failed, cannot continue");
                return false;
            }
            ROS_INFO("findAvailableDevice() succeeded, selected device: %s", device_path_.c_str());
        } else {
            ROS_INFO("Skipping device search, using configured device: %s", device_path_.c_str());
        }
        
        // 打开设备
        camera_fd_ = open(device_path_.c_str(), O_RDWR);
        if (camera_fd_ < 0) {
            ROS_ERROR("Failed to open camera device: %s (%s)", device_path_.c_str(), strerror(errno));
            // 如果自动检测未启用，尝试自动查找
            if (!auto_detect_device_) {
                ROS_INFO("Trying to find alternative device...");
                if (findAvailableDevice()) {
                    camera_fd_ = open(device_path_.c_str(), O_RDWR);
                    if (camera_fd_ < 0) {
                        ROS_ERROR("Failed to open alternative device: %s", device_path_.c_str());
                        return false;
                    }
                } else {
                    return false;
                }
            } else {
                return false;
            }
        }
        
        // 查询设备能力
        struct v4l2_capability cap;
        if (ioctl(camera_fd_, VIDIOC_QUERYCAP, &cap) < 0) {
            ROS_ERROR("Failed to query device capabilities");
            closeCamera();
            return false;
        }
        
        if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE)) {
            ROS_ERROR("Device does not support video capture");
            closeCamera();
            return false;
        }
        
        // 查询并验证分辨率
        if (!validateAndSetResolution()) {
            ROS_ERROR("Failed to set resolution");
            closeCamera();
            return false;
        }
        
        // 设置触发模式（通过 backlight_compensation 控制项）
        struct v4l2_control ctrl;
        memset(&ctrl, 0, sizeof(ctrl));
        ctrl.id = V4L2_CID_BACKLIGHT_COMPENSATION;
        ctrl.value = trigger_mode_;  // 0: 连续输出, 1: 软件触发, 2: 外部触发
        if (ioctl(camera_fd_, VIDIOC_S_CTRL, &ctrl) < 0) {
            ROS_WARN("Failed to set trigger mode (backlight_compensation): %s", strerror(errno));
        } else {
            ROS_INFO("Trigger mode set to %d via backlight_compensation", trigger_mode_);
            // 验证触发模式是否设置成功
            memset(&ctrl, 0, sizeof(ctrl));
            ctrl.id = V4L2_CID_BACKLIGHT_COMPENSATION;
            if (ioctl(camera_fd_, VIDIOC_G_CTRL, &ctrl) >= 0) {
                if (ctrl.value != trigger_mode_) {
                    ROS_WARN("Trigger mode verification failed: expected %d, got %d", trigger_mode_, ctrl.value);
                } else {
                    ROS_INFO("Trigger mode verified: %d", ctrl.value);
                }
            }
        }
        
        // 外部触发模式下，等待一小段时间让硬件稳定
        if (trigger_mode_ == 2) {
            usleep(100000);  // 等待 100ms
            ROS_INFO("External trigger mode: waiting for hardware to stabilize...");
        }
        
        // 如果软件触发模式（trigger_mode_ == 1），通过色调（hue）指定fps
        // 外部触发模式（trigger_mode_ == 2）不需要设置 fps，完全由外部触发信号控制
        if (trigger_mode_ == 1) {
            memset(&ctrl, 0, sizeof(ctrl));
            ctrl.id = V4L2_CID_HUE;
            // 色调范围通常是 1-200，将 fps 映射到这个范围
            // 例如：fps 1-200 映射到 hue 1-200
            int hue_value = fps_;
            if (hue_value < 1) hue_value = 1;
            if (hue_value > 200) hue_value = 200;
            ctrl.value = hue_value;
            if (ioctl(camera_fd_, VIDIOC_S_CTRL, &ctrl) < 0) {
                ROS_WARN("Failed to set fps via hue control: %s", strerror(errno));
            } else {
                ROS_INFO("Software trigger fps set to %d via hue control", fps_);
            }
        }
        
        // 设置帧率
        // 注意：外部触发模式下不设置帧率，完全由外部触发信号控制
        // 连续输出模式和软件触发模式需要设置帧率
        if (trigger_mode_ != 2) {
            struct v4l2_streamparm streamparm;
            memset(&streamparm, 0, sizeof(streamparm));
            streamparm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            streamparm.parm.capture.timeperframe.numerator = 1;
            streamparm.parm.capture.timeperframe.denominator = fps_;
            if (ioctl(camera_fd_, VIDIOC_S_PARM, &streamparm) < 0) {
                ROS_WARN("Failed to set frame rate");
            }
        } else {
            ROS_INFO("External trigger mode: fps controlled by external trigger signal, no fps setting needed");
        }
        
        // 初始化内存映射缓冲区
        if (!initBuffers()) {
            closeCamera();
            return false;
        }
        
        ROS_INFO("Camera opened successfully");
        ROS_INFO("Actual resolution: %dx%d", width_, height_);
        
        return true;
    }
    
    // 枚举设备支持的分辨率
    std::vector<Resolution> enumerateResolutions(uint32_t pixel_format) {
        std::vector<Resolution> resolutions;
        
        struct v4l2_fmtdesc fmt_desc;
        memset(&fmt_desc, 0, sizeof(fmt_desc));
        fmt_desc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt_desc.index = 0;
        
        // 查找指定格式
        bool format_found = false;
        while (ioctl(camera_fd_, VIDIOC_ENUM_FMT, &fmt_desc) == 0) {
            if (fmt_desc.pixelformat == pixel_format) {
                format_found = true;
                break;
            }
            fmt_desc.index++;
        }
        
        if (!format_found) {
            return resolutions;
        }
        
        // 枚举该格式支持的分辨率
        struct v4l2_frmsizeenum frm_size;
        memset(&frm_size, 0, sizeof(frm_size));
        frm_size.pixel_format = pixel_format;
        frm_size.index = 0;
        
        while (ioctl(camera_fd_, VIDIOC_ENUM_FRAMESIZES, &frm_size) == 0) {
            if (frm_size.type == V4L2_FRMSIZE_TYPE_DISCRETE) {
                Resolution res;
                res.width = frm_size.discrete.width;
                res.height = frm_size.discrete.height;
                
                // 枚举该分辨率支持的帧率
                struct v4l2_frmivalenum frm_ival;
                memset(&frm_ival, 0, sizeof(frm_ival));
                frm_ival.pixel_format = pixel_format;
                frm_ival.width = res.width;
                frm_ival.height = res.height;
                frm_ival.index = 0;
                
                while (ioctl(camera_fd_, VIDIOC_ENUM_FRAMEINTERVALS, &frm_ival) == 0) {
                    if (frm_ival.type == V4L2_FRMIVAL_TYPE_DISCRETE) {
                        int fps = frm_ival.discrete.denominator / frm_ival.discrete.numerator;
                        res.fps_list.push_back(fps);
                    }
                    frm_ival.index++;
                }
                
                resolutions.push_back(res);
            }
            frm_size.index++;
        }
        
        return resolutions;
    }
    
    // 查找最接近的支持分辨率
    Resolution findClosestResolution(const std::vector<Resolution>& resolutions, int target_width, int target_height) {
        if (resolutions.empty()) {
            Resolution default_res;
            default_res.width = target_width;
            default_res.height = target_height;
            return default_res;
        }
        
        // 首先尝试精确匹配
        for (const auto& res : resolutions) {
            if (res.width == target_width && res.height == target_height) {
                return res;
            }
        }
        
        // 如果没有精确匹配，选择最接近的（按面积）
        int target_area = target_width * target_height;
        Resolution closest = resolutions[0];
        int min_diff = abs(closest.width * closest.height - target_area);
        
        for (const auto& res : resolutions) {
            int diff = abs(res.width * res.height - target_area);
            if (diff < min_diff) {
                min_diff = diff;
                closest = res;
            }
        }
        
        return closest;
    }
    
    // 验证并设置分辨率
    bool validateAndSetResolution() {
        // 先尝试 MJPEG 格式
        std::vector<Resolution> mjpeg_resolutions = enumerateResolutions(V4L2_PIX_FMT_MJPEG);
        std::vector<Resolution> yuyv_resolutions = enumerateResolutions(V4L2_PIX_FMT_YUYV);
        
        // 打印支持的分辨率（用于调试）
        if (!mjpeg_resolutions.empty() || !yuyv_resolutions.empty()) {
            ROS_INFO("Device supported resolutions:");
            if (!mjpeg_resolutions.empty()) {
                ROS_INFO("  MJPEG format:");
                for (const auto& res : mjpeg_resolutions) {
                    std::string fps_str = "";
                    for (size_t i = 0; i < res.fps_list.size(); ++i) {
                        fps_str += std::to_string(res.fps_list[i]);
                        if (i < res.fps_list.size() - 1) fps_str += ", ";
                    }
                    ROS_INFO("    %dx%d (fps: %s)", res.width, res.height, fps_str.c_str());
                }
            }
            if (!yuyv_resolutions.empty()) {
                ROS_INFO("  YUYV format:");
                for (const auto& res : yuyv_resolutions) {
                    std::string fps_str = "";
                    for (size_t i = 0; i < res.fps_list.size(); ++i) {
                        fps_str += std::to_string(res.fps_list[i]);
                        if (i < res.fps_list.size() - 1) fps_str += ", ";
                    }
                    ROS_INFO("    %dx%d (fps: %s)", res.width, res.height, fps_str.c_str());
                }
            }
        }
        
        // 优先使用 MJPEG，如果支持的话
        Resolution selected_res;
        uint32_t selected_format = V4L2_PIX_FMT_MJPEG;
        
        if (!mjpeg_resolutions.empty()) {
            selected_res = findClosestResolution(mjpeg_resolutions, width_, height_);
            selected_format = V4L2_PIX_FMT_MJPEG;
        } else if (!yuyv_resolutions.empty()) {
            selected_res = findClosestResolution(yuyv_resolutions, width_, height_);
            selected_format = V4L2_PIX_FMT_YUYV;
        } else {
            // 如果无法枚举分辨率，使用默认值
            selected_res.width = width_;
            selected_res.height = height_;
        }
        
        // 如果分辨率不匹配，发出警告并使用最接近的
        if (selected_res.width != width_ || selected_res.height != height_) {
            ROS_WARN("Requested resolution %dx%d not supported, using closest: %dx%d",
                    width_, height_, selected_res.width, selected_res.height);
            width_ = selected_res.width;
            height_ = selected_res.height;
        }
        
        // 设置像素格式和分辨率
        struct v4l2_format fmt;
        memset(&fmt, 0, sizeof(fmt));
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = width_;
        fmt.fmt.pix.height = height_;
        fmt.fmt.pix.pixelformat = selected_format;
        fmt.fmt.pix.field = V4L2_FIELD_ANY;  // 使用 ANY 而不是 INTERLACED，让驱动自动选择
        
        ROS_INFO("Attempting to set format: %c%c%c%c, resolution: %dx%d", 
                (char)(selected_format & 0xFF),
                (char)((selected_format >> 8) & 0xFF),
                (char)((selected_format >> 16) & 0xFF),
                (char)((selected_format >> 24) & 0xFF),
                width_, height_);
        
        if (ioctl(camera_fd_, VIDIOC_S_FMT, &fmt) < 0) {
            ROS_ERROR("Failed to set pixel format and resolution: %s (errno: %d)", strerror(errno), errno);
            // 如果 MJPEG 不支持，尝试 YUYV
            if (selected_format == V4L2_PIX_FMT_MJPEG && !yuyv_resolutions.empty()) {
                selected_res = findClosestResolution(yuyv_resolutions, width_, height_);
                fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
                fmt.fmt.pix.width = selected_res.width;
                fmt.fmt.pix.height = selected_res.height;
                width_ = selected_res.width;
                height_ = selected_res.height;
                fmt.fmt.pix.field = V4L2_FIELD_ANY;
                
                ROS_INFO("Retrying with YUYV format: %dx%d", width_, height_);
                if (ioctl(camera_fd_, VIDIOC_S_FMT, &fmt) < 0) {
                    ROS_ERROR("Failed to set YUYV pixel format and resolution: %s (errno: %d)", strerror(errno), errno);
                    return false;
                }
                ROS_INFO("Using YUYV format at %dx%d", width_, height_);
            } else {
                ROS_ERROR("Failed to set pixel format and resolution: %s (errno: %d)", strerror(errno), errno);
                return false;
            }
        } else {
            ROS_INFO("Using MJPEG format at %dx%d", width_, height_);
        }
        
        // 更新实际的分辨率（设备可能调整了）
        width_ = fmt.fmt.pix.width;
        height_ = fmt.fmt.pix.height;
        pixel_format_ = fmt.fmt.pix.pixelformat;
        camera_info_msg_.width = width_;
        camera_info_msg_.height = height_;
        
        return true;
    }
    
    bool initBuffers() {
        struct v4l2_requestbuffers req;
        memset(&req, 0, sizeof(req));
        req.count = 2;  // 请求2个缓冲区（减少缓冲区数量以避免资源耗尽）
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        
        if (ioctl(camera_fd_, VIDIOC_REQBUFS, &req) < 0) {
            ROS_ERROR("Failed to request buffers");
            return false;
        }
        
        if (req.count < 2) {
            ROS_ERROR("Insufficient buffer memory");
            return false;
        }
        
        buffers_.resize(req.count);
        n_buffers_ = req.count;
        
        for (unsigned int i = 0; i < req.count; ++i) {
            struct v4l2_buffer buf;
            memset(&buf, 0, sizeof(buf));
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = i;
            
            if (ioctl(camera_fd_, VIDIOC_QUERYBUF, &buf) < 0) {
                ROS_ERROR("Failed to query buffer %d", i);
                return false;
            }
            
            buffers_[i].length = buf.length;
            buffers_[i].start = mmap(NULL, buf.length,
                                    PROT_READ | PROT_WRITE,
                                    MAP_SHARED,
                                    camera_fd_, buf.m.offset);
            
            if (buffers_[i].start == MAP_FAILED) {
                ROS_ERROR("Failed to map buffer %d", i);
                return false;
            }
        }
        
        ROS_INFO("Initialized %d buffers", n_buffers_);
        return true;
    }
    
    void uninitBuffers() {
        for (int i = 0; i < n_buffers_; ++i) {
            if (buffers_[i].start != MAP_FAILED && buffers_[i].start != NULL) {
                munmap(buffers_[i].start, buffers_[i].length);
            }
        }
        buffers_.clear();
        n_buffers_ = 0;
    }
    
    bool startStreaming() {
        if (streaming_started_) {
            return true;
        }
        
        for (unsigned int i = 0; i < n_buffers_; ++i) {
            struct v4l2_buffer buf;
            memset(&buf, 0, sizeof(buf));
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = i;
            
            if (ioctl(camera_fd_, VIDIOC_QBUF, &buf) < 0) {
                int err = errno;
                ROS_ERROR("Failed to queue buffer %d: %s (errno=%d)", i, strerror(err), err);
                
                // 如果是 ENOSPC (No space left on device)，可能是设备资源问题
                if (err == ENOSPC) {
                    ROS_ERROR("Device resource exhausted. Possible causes:");
                    ROS_ERROR("  1. Too many buffers allocated");
                    ROS_ERROR("  2. Previous camera instance not properly closed");
                    ROS_ERROR("  3. Device driver issue");
                    ROS_ERROR("  Try: closing all camera nodes and restarting");
                }
                return false;
            }
        }
        
        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (ioctl(camera_fd_, VIDIOC_STREAMON, &type) < 0) {
            int err = errno;
            ROS_ERROR("Failed to start streaming: %s (errno=%d)", strerror(err), err);
            
            // 流启动失败，需要清理已排队的缓冲区
            // 尝试停止流（如果已经部分启动）
            ioctl(camera_fd_, VIDIOC_STREAMOFF, &type);
            
            // 清理已排队的缓冲区
            for (unsigned int i = 0; i < n_buffers_; ++i) {
                struct v4l2_buffer buf;
                memset(&buf, 0, sizeof(buf));
                buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                buf.memory = V4L2_MEMORY_MMAP;
                buf.index = i;
                // 尝试出队缓冲区（忽略错误，因为可能已经出队或无效）
                ioctl(camera_fd_, VIDIOC_DQBUF, &buf);
            }
            
            // ENOSPC (No space left on device) 通常是设备资源问题
            if (err == ENOSPC) {
                ROS_ERROR("Device resource exhausted (ENOSPC). Possible causes:");
                ROS_ERROR("  1. Too many camera instances running simultaneously");
                ROS_ERROR("  2. Previous camera instance not properly closed (buffers not released)");
                ROS_ERROR("  3. Device driver issue or hardware limitation");
                ROS_ERROR("  Solutions:");
                ROS_ERROR("  - Stop all camera nodes: pkill -f usb_camera_node");
                ROS_ERROR("  - Wait a few seconds for resources to be released");
                ROS_ERROR("  - Try reducing buffer count or restart the device");
                streaming_started_ = false;
                return false;
            }
            
            // 外部触发模式下，某些摄像头可能需要先有触发信号才能启动流
            // 尝试检查是否是这种情况
            if (trigger_mode_ == 2) {
                ROS_WARN("External trigger mode: VIDIOC_STREAMON failed. This may be normal if camera requires trigger signal first.");
                ROS_WARN("Will attempt to continue - frames will be captured when external trigger signal arrives.");
                // 对于外部触发模式，允许继续运行，等待触发信号
                // 但标记流未启动，后续在 grabFrame 中会重试
                streaming_started_ = false;
                return false;
            }
            streaming_started_ = false;
            return false;
        }
        
        streaming_started_ = true;
        ROS_INFO("Streaming started");
        return true;
    }
    
    void stopStreaming() {
        if (!streaming_started_) {
            return;
        }
        
        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        ioctl(camera_fd_, VIDIOC_STREAMOFF, &type);
        streaming_started_ = false;
        ROS_INFO("Streaming stopped");
    }
    
    void closeCamera() {
        stopStreaming();
        uninitBuffers();
        if (camera_fd_ >= 0) {
            close(camera_fd_);
            camera_fd_ = -1;
            ROS_INFO("Camera closed");
        }
    }
    
    // 检查设备是否仍然可用
    bool isDeviceAvailable() {
        if (camera_fd_ < 0) {
            return false;
        }
        
        // 尝试查询设备能力来检查设备是否仍然可用
        struct v4l2_capability cap;
        memset(&cap, 0, sizeof(cap));
        if (ioctl(camera_fd_, VIDIOC_QUERYCAP, &cap) < 0) {
            return false;
        }
        
        // 检查设备路径是否仍然存在
        if (access(device_path_.c_str(), F_OK) != 0) {
            return false;
        }
        
        return true;
    }
    
    // 尝试重新连接设备
    bool reconnectDevice() {
        ROS_WARN("Device lost, attempting to reconnect...");
        
        // 关闭当前设备
        closeCamera();
        
        // 等待一小段时间让设备稳定
        ros::Duration(0.5).sleep();
        
        // 如果配置了设备序列号，优先使用序列号查找
        if (!device_serial_.empty()) {
            ROS_INFO("Trying to reconnect using device serial: %s", device_serial_.c_str());
            if (findAvailableDevice()) {
                if (openCamera()) {
                    ROS_INFO("Successfully reconnected to device: %s", device_path_.c_str());
                    return true;
                }
            }
        }
        
        // 如果序列号查找失败，尝试使用原始设备路径或索引
        if (device_index_ >= 0) {
            std::string expected_path = "/dev/video" + std::to_string(device_index_);
            if (access(expected_path.c_str(), F_OK) == 0) {
                device_path_ = expected_path;
                if (openCamera()) {
                    ROS_INFO("Successfully reconnected using device index: %s", device_path_.c_str());
                    return true;
                }
            }
        }
        
        // 最后尝试自动查找设备
        ROS_INFO("Trying to auto-detect device...");
        if (findAvailableDevice()) {
            if (openCamera()) {
                ROS_INFO("Successfully reconnected to auto-detected device: %s", device_path_.c_str());
                return true;
            }
        }
        
        ROS_ERROR("Failed to reconnect device");
        return false;
    }
    
    bool grabFrame() {
        if (camera_fd_ < 0) {
            return false;
        }
        
        // 触发模式控制（通过硬件 backlight_compensation 控制项）
        // 模式0: 连续输出模式 - 硬件自动连续输出
        // 模式1: 软件触发模式 - 硬件根据色调（hue）值指定的fps进行触发
        // 模式2: 外部触发模式 - 硬件等待外部触发信号
        // 注意：触发模式已在 openCamera() 中通过 backlight_compensation 设置
        // 这里不需要额外的软件控制逻辑
        
        // 确保流已启动
        if (!streaming_started_) {
            static int retry_count = 0;
            static ros::Time last_retry_time = ros::Time::now();
            
            if (!startStreaming()) {
                ros::Time now = ros::Time::now();
                
                // 如果是 ENOSPC 错误，等待更长时间后重试
                if ((now - last_retry_time).toSec() > 3.0) {
                    retry_count++;
                    last_retry_time = now;
                    
                    if (retry_count <= 10) {
                        ROS_WARN("Stream start failed, retrying (%d/10)...", retry_count);
                        // 等待资源释放，延迟时间逐渐增加
                        ros::Duration(1.0 + retry_count * 0.5).sleep();
                    } else {
                        ROS_ERROR("Failed to start streaming after 10 retries. Please check device resources.");
                        ROS_ERROR("This camera may need more time or resources. Continuing to wait...");
                        retry_count = 0;  // 重置计数器，避免无限增长
                        // 等待更长时间再重试
                        ros::Duration(5.0).sleep();
                    }
                }
                
                // 外部触发模式下，如果流启动失败，可能是正常的（需要等待触发信号）
                // 允许继续尝试，但降低尝试频率
                if (trigger_mode_ == 2 && retry_count > 10) {
                    // 外部触发模式下，如果多次重试失败，可能是正常的
                    ROS_DEBUG_THROTTLE(10.0, "External trigger mode: waiting for trigger signal or device ready...");
                }
                return false;
            } else {
                // 成功启动，重置重试计数
                retry_count = 0;
            }
        }
        
        // 如果流未启动，不要尝试出队缓冲区（避免大量错误日志）
        if (!streaming_started_) {
            return false;
        }
        
        // 从队列中取出一个缓冲区
        struct v4l2_buffer buf;
        memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        
        if (ioctl(camera_fd_, VIDIOC_DQBUF, &buf) < 0) {
            int err = errno;
            
            // 外部触发模式下，EAGAIN 是正常的（等待触发信号）
            if (trigger_mode_ == 2 && err == EAGAIN) {
                // 这是正常的，表示还没有触发信号，返回 false 但不记录错误
                return false;
            }
            
            // EINVAL 错误通常表示流未启动或缓冲区状态无效
            if (err == EINVAL) {
                // 流可能已经停止，重置状态
                streaming_started_ = false;
                ROS_DEBUG_THROTTLE(2.0, "Stream may have stopped, will retry starting...");
                return false;
            }
            
            ROS_ERROR("Failed to dequeue buffer: %s (errno=%d)", strerror(err), err);
            
            // 如果是设备错误（设备不存在或无效），尝试重新连接
            if (err == ENODEV || err == EINVAL) {
                ROS_WARN("Device error detected (errno=%d: %s), checking device availability...", err, strerror(err));
                if (!isDeviceAvailable()) {
                    ROS_WARN("Device is no longer available, attempting to reconnect...");
                    if (!reconnectDevice()) {
                        ROS_ERROR("Failed to reconnect device, will retry later");
                        return false;
                    }
                    // 重新连接后，需要重新启动流
                    if (!startStreaming()) {
                        ROS_ERROR("Failed to restart streaming after reconnection");
                        return false;
                    }
                    // 重新尝试获取帧
                    return grabFrame();
                }
            }
            
            return false;
        }
        
        // 处理图像数据
        void* buffer_data = buffers_[buf.index].start;
        size_t buffer_length = buf.bytesused;
        
        cv::Mat decoded_frame;
        
        if (pixel_format_ == V4L2_PIX_FMT_MJPEG) {
            // MJPEG 解码
            std::vector<uchar> jpeg_data((unsigned char*)buffer_data, 
                                         (unsigned char*)buffer_data + buffer_length);
            decoded_frame = cv::imdecode(jpeg_data, cv::IMREAD_COLOR);
            if (decoded_frame.empty()) {
                ROS_WARN("Failed to decode MJPEG frame");
                // 将缓冲区重新加入队列
                ioctl(camera_fd_, VIDIOC_QBUF, &buf);
                return false;
            }
        } else if (pixel_format_ == V4L2_PIX_FMT_YUYV) {
            // YUYV 转 BGR
            cv::Mat yuyv_frame(height_, width_, CV_8UC2, buffer_data);
            cv::cvtColor(yuyv_frame, decoded_frame, cv::COLOR_YUV2BGR_YUYV);
        } else {
            ROS_WARN("Unsupported pixel format: 0x%08x", pixel_format_);
            // 将缓冲区重新加入队列
            ioctl(camera_fd_, VIDIOC_QBUF, &buf);
            return false;
        }
        
        frame_ = decoded_frame.clone();
        
        // 将缓冲区重新加入队列
        if (ioctl(camera_fd_, VIDIOC_QBUF, &buf) < 0) {
            ROS_ERROR("Failed to requeue buffer");
            return false;
        }
        
        return true;
    }
    
    bool setCameraInfoCallback(sensor_msgs::SetCameraInfo::Request& req, 
                               sensor_msgs::SetCameraInfo::Response& res) {
        // 更新相机信息
        camera_info_msg_ = req.camera_info;
        camera_info_msg_.header.frame_id = frame_id_;  // 保持frame_id不变
        
        // 设置成功响应
        res.success = true;
        res.status_message = "Camera info updated successfully";
        
        ROS_INFO("Camera info updated via set_camera_info service");
        ROS_INFO("  Resolution: %dx%d", camera_info_msg_.width, camera_info_msg_.height);
        ROS_INFO("  Distortion model: %s", camera_info_msg_.distortion_model.c_str());
        
        return true;
    }
    
    void publishFrame() {
        if (frame_.empty()) {
            return;
        }
        
        ros::Time now = ros::Time::now();
        
        // 发布图像
        sensor_msgs::ImagePtr img_msg = cv_bridge::CvImage(
            std_msgs::Header(), "bgr8", frame_).toImageMsg();
        img_msg->header.stamp = now;
        img_msg->header.frame_id = frame_id_;
        image_pub_.publish(img_msg);
        
        // 发布相机信息
        if (publish_camera_info_) {
            camera_info_msg_.header.stamp = now;
            camera_info_pub_.publish(camera_info_msg_);
        }
    }
    
    bool run() {
        // 打开相机
        if (!openCamera()) {
            return false;
        }
        
        // 创建发布者
        image_pub_ = it_.advertise(image_topic_, 1);
        if (publish_camera_info_) {
            std::string camera_info_topic = image_topic_ + "/camera_info";
            camera_info_pub_ = nh_.advertise<sensor_msgs::CameraInfo>(camera_info_topic, 1);
            ROS_INFO("Camera info publishing enabled on topic: %s", camera_info_topic.c_str());
        }
        
        // 创建 set_camera_info 服务
        // 从 image_topic 提取命名空间（例如：left_camera/image -> left_camera）
        std::string camera_namespace = image_topic_;
        size_t last_slash = camera_namespace.find_last_of('/');
        if (last_slash != std::string::npos) {
            camera_namespace = camera_namespace.substr(0, last_slash);
        } else {
            // 如果没有斜杠，使用默认命名空间
            camera_namespace = "";
        }
        
        // 创建命名空间节点句柄并发布服务
        ros::NodeHandle camera_nh(camera_namespace);
        set_camera_info_srv_ = camera_nh.advertiseService("set_camera_info", &USBCameraDriver::setCameraInfoCallback, this);
        std::string service_name = camera_namespace.empty() ? "/set_camera_info" : "/" + camera_namespace + "/set_camera_info";
        ROS_INFO("set_camera_info service advertised at: %s", service_name.c_str());
        
        // 根据触发模式设置循环频率
        int loop_rate_hz = fps_;
        if (trigger_mode_ == 1) {
            // 软件触发模式：硬件根据色调（hue）指定的fps进行触发
            // 使用更高的循环频率以确保及时获取触发的帧
            loop_rate_hz = fps_ * 2;
            ROS_INFO("Trigger mode: Software trigger (fps controlled by hue: %d)", fps_);
        } else if (trigger_mode_ == 2) {
            // 外部触发模式：硬件等待外部触发信号
            // 使用较高的循环频率以检测外部触发的帧
            loop_rate_hz = 100;  // 100Hz 检测频率
            ROS_INFO("Trigger mode: External trigger (hardware controlled)");
        } else {
            // 连续输出模式：硬件自动连续输出
            ROS_INFO("Trigger mode: Continuous output (hardware controlled)");
        }
        
        ROS_INFO("Starting image capture loop...");
        
        ros::Rate rate(loop_rate_hz);
        
        int consecutive_failures = 0;
        const int MAX_CONSECUTIVE_FAILURES = 10;  // 连续失败次数阈值
        
        while (ros::ok() && !exit_flag_) {
            if (grabFrame()) {
                publishFrame();
                consecutive_failures = 0;  // 重置失败计数
            } else {
                consecutive_failures++;
                
                // 在软件触发模式或外部触发模式下，grabFrame 返回 false 可能是正常的
                // 软件触发：等待触发时间
                // 外部触发：等待外部触发信号
                if (trigger_mode_ == 0) {
                    // 连续输出模式下，失败应该记录警告
                    ROS_WARN_THROTTLE(1.0, "Failed to grab frame (consecutive failures: %d)", consecutive_failures);
                    
                    // 如果连续失败次数过多，尝试重新连接设备
                    if (consecutive_failures >= MAX_CONSECUTIVE_FAILURES) {
                        ROS_WARN("Too many consecutive failures (%d), attempting to reconnect device...", consecutive_failures);
                        if (reconnectDevice()) {
                            if (startStreaming()) {
                                ROS_INFO("Device reconnected and streaming restarted");
                                consecutive_failures = 0;
                            } else {
                                ROS_ERROR("Failed to restart streaming after reconnection");
                            }
                        } else {
                            ROS_ERROR("Failed to reconnect device, will continue retrying...");
                        }
                        // 重置失败计数，避免立即再次尝试
                        consecutive_failures = 0;
                        // 等待一段时间再继续
                        ros::Duration(1.0).sleep();
                    }
                } else if (trigger_mode_ == 2) {
                    // 外部触发模式下，失败是正常的（等待触发信号）
                    // 只在连续失败很多次时才记录（可能是真的问题）
                    if (consecutive_failures >= MAX_CONSECUTIVE_FAILURES * 10) {
                        ROS_WARN_THROTTLE(5.0, "External trigger mode: waiting for trigger signal (consecutive failures: %d)", consecutive_failures);
                    }
                }
                // trigger_mode_ == 1 (软件触发) 的情况已经在注释中说明，不需要额外处理
            }
            
            if (use_spin_once_) {
                ros::spinOnce();
            }
            rate.sleep();
        }
        
        return true;
    }
    
    void setExitFlag() {
        exit_flag_ = true;
    }

    void setUseSpinOnce(bool enable_spin_once) {
        use_spin_once_ = enable_spin_once;
    }
};

std::vector<USBCameraDriver*> g_camera_drivers;

void signalHandler(int sig) {
    for (auto* driver : g_camera_drivers) {
        if (driver) {
            driver->setExitFlag();
        }
    }
    ros::shutdown();
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "usb_camera_node");

    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    // 检查是否提供了 device_list（多相机模式）
    XmlRpc::XmlRpcValue device_list;
    if (pnh.getParam("device_list", device_list) &&
        device_list.getType() == XmlRpc::XmlRpcValue::TypeArray &&
        device_list.size() > 0) {
        std::vector<std::string> devices;
        devices.reserve(device_list.size());
        for (int i = 0; i < device_list.size(); ++i) {
            if (device_list[i].getType() == XmlRpc::XmlRpcValue::TypeString) {
                devices.push_back(static_cast<std::string>(device_list[i]));
            } else {
                ROS_WARN("device_list[%d] is not string, skip", i);
            }
        }

        if (devices.empty()) {
            ROS_ERROR("device_list provided but empty after filtering invalid entries");
            return -1;
        }

        ROS_INFO("Launching multi-camera mode with %zu devices", devices.size());
        ros::AsyncSpinner spinner(std::max<size_t>(2, devices.size()));
        spinner.start();

        std::vector<std::unique_ptr<USBCameraDriver>> drivers;
        std::vector<std::thread> threads;
        drivers.reserve(devices.size());
        threads.reserve(devices.size());
        g_camera_drivers.clear();
        g_camera_drivers.reserve(devices.size());

        // 设置信号处理
        signal(SIGINT, signalHandler);

        for (size_t i = 0; i < devices.size(); ++i) {
            std::string ns = "camera" + std::to_string(i);
            ros::NodeHandle private_ns("~" + ns);

            // 为每个实例写入默认参数，便于现有读取逻辑使用
            private_ns.setParam("device", devices[i]);
            private_ns.setParam("image_topic", ns + "/image_raw");
            private_ns.setParam("frame_id", ns + "_frame");

            // 允许使用同一个配置文件中的通用参数（fps/width/height 等）
            // 如果需要针对单个相机覆盖，可以在对应命名空间下设置

            auto driver = std::make_unique<USBCameraDriver>(nh, private_ns);
            driver->setUseSpinOnce(false);  // 使用 AsyncSpinner 处理回调
            g_camera_drivers.push_back(driver.get());

            threads.emplace_back([driver_ptr = driver.get()]() {
                if (!driver_ptr->run()) {
                    ROS_ERROR("Driver instance failed");
                }
            });

            drivers.push_back(std::move(driver));
        }

        for (auto& th : threads) {
            if (th.joinable()) {
                th.join();
            }
        }

        spinner.stop();
        ROS_INFO("All camera drivers shutdown");
        return 0;
    }

    // 单相机模式（保持兼容）
    USBCameraDriver driver(nh, pnh);
    g_camera_drivers.clear();
    g_camera_drivers.push_back(&driver);

    // 设置信号处理
    signal(SIGINT, signalHandler);

    if (!driver.run()) {
        ROS_ERROR("Failed to run camera driver");
        return -1;
    }

    ROS_INFO("Camera driver shutdown");
    return 0;
}

