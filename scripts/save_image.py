#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
双摄像头图像保存脚本
订阅 /left_camera2/image_raw 和 /left_camera3/image_raw 话题
按照指定频率保存图像
"""

import rospy
import cv2
import os
import time
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError

class DualCameraRecorder:
    def __init__(self, save_rate=1.0):
        """
        初始化双摄像头记录器
        
        参数:
            save_rate: 保存频率（Hz），默认1Hz（每秒1张）
        """
        # 初始化ROS节点
        rospy.init_node('dual_camera_recorder', anonymous=True)
        
        # 初始化CV Bridge
        self.bridge = CvBridge()
        
        # 保存参数
        self.save_rate = save_rate  # 保存频率（Hz）
        self.save_interval = 1.0 / save_rate  # 保存间隔（秒）
        
        # 图像缓冲区
        self.image2 = None
        self.image3 = None
        self.image2_timestamp = 0
        self.image3_timestamp = 0
        self.image2_received = False
        self.image3_received = False
        
        # 保存计数器
        self.save_counter = 0
        
        # 创建保存目录
        self.create_save_directories()
        
        # 设置订阅者
        self.setup_subscribers()
        
        # 设置定时器
        self.setup_timer()
        
        rospy.loginfo(f"双摄像头记录器初始化完成，保存频率: {save_rate} Hz")
        rospy.loginfo(f"保存目录: {os.path.abspath('saved_images')}")
        
    def create_save_directories(self):
        """创建保存图像的目录"""
        # 主目录
        self.main_dir = "saved_images"
        # 摄像头2目录
        self.camera2_dir = os.path.join(self.main_dir, "left_camera2")
        # 摄像头3目录
        self.camera3_dir = os.path.join(self.main_dir, "left_camera3")
        # 同步图像目录（左右眼配对）
        self.sync_dir = os.path.join(self.main_dir, "synchronized_pairs")
        
        # 创建目录
        for directory in [self.main_dir, self.camera2_dir, self.camera3_dir, self.sync_dir]:
            if not os.path.exists(directory):
                os.makedirs(directory)
                rospy.loginfo(f"创建目录: {directory}")
    
    def setup_subscribers(self):
        """设置图像订阅者"""
        # 订阅摄像头2
        rospy.Subscriber(
            "/left_camera2/image_raw", 
            Image, 
            self.image2_callback,
            queue_size=1
        )
        
        # 订阅摄像头3
        rospy.Subscriber(
            "/left_camera3/image_raw", 
            Image, 
            self.image3_callback,
            queue_size=1
        )
        
        rospy.loginfo("已订阅摄像头话题:")
        rospy.loginfo("  /left_camera2/image_raw")
        rospy.loginfo("  /left_camera3/image_raw")
    
    def setup_timer(self):
        """设置定时保存器"""
        # 定时器，按照指定频率触发保存
        rospy.Timer(rospy.Duration(self.save_interval), self.timer_callback)
    
    def image2_callback(self, msg):
        """摄像头2图像回调函数"""
        try:
            # 转换为OpenCV格式
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.image2 = cv_image
            self.image2_timestamp = msg.header.stamp.to_sec()
            self.image2_received = True
        except CvBridgeError as e:
            rospy.logerr(f"摄像头2图像转换错误: {e}")
    
    def image3_callback(self, msg):
        """摄像头3图像回调函数"""
        try:
            # 转换为OpenCV格式
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.image3 = cv_image
            self.image3_timestamp = msg.header.stamp.to_sec()
            self.image3_received = True
        except CvBridgeError as e:
            rospy.logerr(f"摄像头3图像转换错误: {e}")
    
    def timer_callback(self, event):
        """定时器回调函数 - 保存图像"""
        current_time = rospy.Time.now().to_sec()
        
        # 检查是否有图像数据
        if not self.image2_received or not self.image3_received:
            rospy.logwarn("等待摄像头图像数据...")
            return
        
        # 计算时间差，确保左右图像基本同步（在0.1秒内）
        time_diff = abs(self.image2_timestamp - self.image3_timestamp)
        if time_diff > 0.1:  # 如果时间差超过100ms，警告
            rospy.logwarn(f"左右图像时间差较大: {time_diff:.3f}秒")
        
        # 保存图像
        self.save_images(current_time)
        
        # 重置接收标志
        self.image2_received = False
        self.image3_received = False
    
    def save_images(self, timestamp):
        """保存图像到文件"""
        try:
            # 生成时间戳字符串
            time_str = time.strftime("%Y%m%d_%H%M%S", time.localtime(timestamp))
            ms_str = f"_{int((timestamp - int(timestamp)) * 1000):03d}"
            base_filename = f"{time_str}{ms_str}"
            
            # 保存摄像头2图像
            filename2 = os.path.join(self.camera2_dir, f"cam2_{base_filename}.jpg")
            cv2.imwrite(filename2, self.image2)
            
            # 保存摄像头3图像
            filename3 = os.path.join(self.camera3_dir, f"cam3_{base_filename}.jpg")
            cv2.imwrite(filename3, self.image3)
            
            # 保存同步对（可选）
            sync_filename2 = os.path.join(self.sync_dir, f"pair_{base_filename}_left.jpg")
            sync_filename3 = os.path.join(self.sync_dir, f"pair_{base_filename}_right.jpg")
            cv2.imwrite(sync_filename2, self.image2)
            cv2.imwrite(sync_filename3, self.image3)
            
            self.save_counter += 1
            if self.save_counter % 10 == 0:  # 每保存10次打印一次
                rospy.loginfo(f"已保存 {self.save_counter} 对图像")
                rospy.loginfo(f"最新保存: {base_filename}")
                
        except Exception as e:
            rospy.logerr(f"保存图像时出错: {e}")
    
    def run(self):
        """运行主循环"""
        rospy.loginfo("开始记录图像...")
        rospy.loginfo("按 Ctrl+C 停止")
        
        try:
            rospy.spin()
        except KeyboardInterrupt:
            rospy.loginfo("正在停止记录器...")
        
        # 最终统计
        rospy.loginfo(f"总共保存了 {self.save_counter} 对图像")
        rospy.loginfo(f"图像保存到: {os.path.abspath(self.main_dir)}")


if __name__ == '__main__':
    # 从参数服务器获取保存频率（默认1Hz）
    save_rate = rospy.get_param('~save_rate', 1.0)
    
    # 创建并运行记录器
    recorder = DualCameraRecorder(save_rate=save_rate)
    recorder.run()