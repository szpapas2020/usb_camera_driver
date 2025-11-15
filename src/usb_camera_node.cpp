#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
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

class USBCameraDriver {
private:
    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    image_transport::ImageTransport it_;
    image_transport::Publisher image_pub_;
    ros::Publisher camera_info_pub_;
    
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
        : private_nh_("~"), it_(nh_), camera_fd_(-1), exit_flag_(false), 
          streaming_started_(false), n_buffers_(0), device_index_(-1) {
        
        // 从参数服务器读取配置
        std::string device_param;
        private_nh_.param<std::string>("device", device_param, "/dev/video2");
        private_nh_.param<int>("device_index", device_index_, -1);  // 设备索引
        private_nh_.param<std::string>("device_serial", device_serial_, "");  // 设备序列号，优先级最高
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
            private_nh_.param<int>("trigger_mode", trigger_mode_, 0);  // 0: 连续输出, 1: 软件触发, 2: 外部触发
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
            ROS_WARN("Device with serial/bus_info/card containing '%s' not found, trying alternatives", 
                    device_serial_.c_str());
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
        
        // 优先级4: 自动选择：优先选择 video2，如果不存在则查找包含常见关键词的设备
        std::string preferred = "/dev/video2";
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
        // 如果启用自动检测或设备不存在，尝试查找可用设备
        if (auto_detect_device_ || access(device_path_.c_str(), F_OK) != 0) {
            if (!findAvailableDevice()) {
                return false;
            }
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
        }
        
        // 如果软件触发模式（trigger_mode_ == 1），通过色调（hue）指定fps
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
        struct v4l2_streamparm streamparm;
        memset(&streamparm, 0, sizeof(streamparm));
        streamparm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        streamparm.parm.capture.timeperframe.numerator = 1;
        streamparm.parm.capture.timeperframe.denominator = fps_;
        if (ioctl(camera_fd_, VIDIOC_S_PARM, &streamparm) < 0) {
            ROS_WARN("Failed to set frame rate");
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
        fmt.fmt.pix.field = V4L2_FIELD_INTERLACED;
        
        if (ioctl(camera_fd_, VIDIOC_S_FMT, &fmt) < 0) {
            // 如果 MJPEG 不支持，尝试 YUYV
            if (selected_format == V4L2_PIX_FMT_MJPEG && !yuyv_resolutions.empty()) {
                selected_res = findClosestResolution(yuyv_resolutions, width_, height_);
                fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
                fmt.fmt.pix.width = selected_res.width;
                fmt.fmt.pix.height = selected_res.height;
                width_ = selected_res.width;
                height_ = selected_res.height;
                
                if (ioctl(camera_fd_, VIDIOC_S_FMT, &fmt) < 0) {
                    ROS_ERROR("Failed to set pixel format and resolution");
                    return false;
                }
                ROS_INFO("Using YUYV format at %dx%d", width_, height_);
            } else {
                ROS_ERROR("Failed to set pixel format and resolution");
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
        req.count = 4;  // 请求4个缓冲区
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
                ROS_ERROR("Failed to queue buffer %d", i);
                return false;
            }
        }
        
        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (ioctl(camera_fd_, VIDIOC_STREAMON, &type) < 0) {
            ROS_ERROR("Failed to start streaming");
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
            if (!startStreaming()) {
                return false;
            }
        }
        
        // 从队列中取出一个缓冲区
        struct v4l2_buffer buf;
        memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        
        if (ioctl(camera_fd_, VIDIOC_DQBUF, &buf) < 0) {
            ROS_ERROR("Failed to dequeue buffer: %s", strerror(errno));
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
        
        while (ros::ok() && !exit_flag_) {
            if (grabFrame()) {
                publishFrame();
            } else {
                // 在软件触发模式下，grabFrame 返回 false 是正常的（等待触发时间）
                if (trigger_mode_ != 1) {
                    ROS_WARN_THROTTLE(1.0, "Failed to grab frame");
                }
            }
            
            ros::spinOnce();
            rate.sleep();
        }
        
        return true;
    }
    
    void setExitFlag() {
        exit_flag_ = true;
    }
};

USBCameraDriver* g_camera_driver = nullptr;

void signalHandler(int sig) {
    if (g_camera_driver) {
        g_camera_driver->setExitFlag();
    }
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "usb_camera_node");
    
    USBCameraDriver driver;
    g_camera_driver = &driver;
    
    // 设置信号处理
    signal(SIGINT, signalHandler);
    
    if (!driver.run()) {
        ROS_ERROR("Failed to run camera driver");
        return -1;
    }
    
    ROS_INFO("Camera driver shutdown");
    return 0;
}

