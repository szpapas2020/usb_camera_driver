# -*- coding: utf-8 -*-
import cv2
import numpy as np
import os
import glob
from scipy.spatial.transform import Rotation as R_scipy

# ===================== 配置区域 =====================

# 1. 输入路径 
INPUT_DIR = "/home/xm/ros_ws/src/usb_camera_driver/scripts/saved_images/synchronized_pairs/"  
OUTPUT_ROOT = "./rectified_output"      # 结果保存路径

# 2. 文件名后缀匹配规则
SUFFIX_LEFT = "_left.jpg"
SUFFIX_RIGHT = "_right.jpg"

# ===================== 标定参数=====================

# 左目 (Cam0)
K_LEFT = np.array([
    [378.66831937, 0,            309.85908209],
    [0,            378.97812479, 188.15367002],
    [0,            0,            1]
])
# 畸变 D: k1, k2, p1, p2
D_LEFT = np.array([0.02451993, -0.06061154, 0.00004863, 0.00072685])

# 右目 (Cam1)
K_RIGHT = np.array([
    [377.88083364, 0,            313.25860616],
    [0,            377.34844895, 181.39511593],
    [0,            0,            1]
])
# 畸变 D
D_RIGHT = np.array([0.02378041, -0.05634392, -0.00105248, 0.00092937])

# 外参 T_1_0
T = np.array([-0.3623201, -0.00106301, 0.00164831])
QUAT = [0.00686461, -0.00538757, -0.00250427, 0.99995879] # x, y, z, w

# =================================================================

def get_rectify_maps(img_size):
    r = R_scipy.from_quat(QUAT)
    R = r.as_matrix()

    # alpha=0 裁剪黑边; alpha=1 保留全图
    R1, R2, P1, P2, Q, roi1, roi2 = cv2.stereoRectify(
        K_LEFT, D_LEFT, K_RIGHT, D_RIGHT, img_size, R, T,
        flags=cv2.CALIB_ZERO_DISPARITY, alpha=0
    )

    map1_l, map2_l = cv2.initUndistortRectifyMap(K_LEFT, D_LEFT, R1, P1, img_size, cv2.CV_16SC2)
    map1_r, map2_r = cv2.initUndistortRectifyMap(K_RIGHT, D_RIGHT, R2, P2, img_size, cv2.CV_16SC2)

    return map1_l, map2_l, map1_r, map2_r, Q

def main():
    # 准备输出目录
    out_l_dir = os.path.join(OUTPUT_ROOT, "left")
    out_r_dir = os.path.join(OUTPUT_ROOT, "right")
    os.makedirs(out_l_dir, exist_ok=True)
    os.makedirs(out_r_dir, exist_ok=True)

    # 查找所有左图
    search_pattern = os.path.join(INPUT_DIR, "*" + SUFFIX_LEFT)
    left_files = sorted(glob.glob(search_pattern))

    if not left_files:
        print(f"错误：在 {INPUT_DIR} 没找到后缀为 {SUFFIX_LEFT} 的图片！")
        return

    # 读取第一张图获取尺寸
    img_sample = cv2.imread(left_files[0])
    h, w = img_sample.shape[:2]
    print(f"图像尺寸: {w}x{h}")

    # 计算映射表
    print("正在生成校正映射表...")
    map1_l, map2_l, map1_r, map2_r, Q = get_rectify_maps((w, h))
    print(f"Q 矩阵 (视差转深度):\n{Q}")
    
    # 保存 Q 矩阵以备后用
    np.savetxt(os.path.join(OUTPUT_ROOT, "Q.txt"), Q)

    print(f"开始处理 {len(left_files)} 对图像...")
    
    count = 0
    for l_path in left_files:
        # 推导对应的右图文件名
        # 把 _left.jpg 替换成 _right.jpg
        r_path = l_path.replace(SUFFIX_LEFT, SUFFIX_RIGHT)
        
        if not os.path.exists(r_path):
            print(f"跳过：找不到对应的右图 -> {os.path.basename(r_path)}")
            continue

        img_l = cv2.imread(l_path)
        img_r = cv2.imread(r_path)

        if img_l is None or img_r is None:
            continue

        # === 校正 ===
        rect_l = cv2.remap(img_l, map1_l, map2_l, cv2.INTER_LINEAR)
        rect_r = cv2.remap(img_r, map1_r, map2_r, cv2.INTER_LINEAR)

        # === 保存 ===
        # 提取基础文件名，去掉 _left 后缀
        base_name = os.path.basename(l_path).replace(SUFFIX_LEFT, "")
        # 保存为 0001.png 这种格式，或者保持原时间戳
        save_name = base_name + ".png" # 统一转存为png (无损)

        cv2.imwrite(os.path.join(out_l_dir, save_name), rect_l)
        cv2.imwrite(os.path.join(out_r_dir, save_name), rect_r)
        
        count += 1
        if count % 10 == 0:
            print(f"已处理 {count} 张...")

    print(f"\n全部完成！结果已保存在 {OUTPUT_ROOT}")
    print(f"左图目录: {out_l_dir}")
    print(f"右图目录: {out_r_dir}")

    # 显示最后一张验证一下
    vis = np.hstack((rect_l, rect_r))
    for y in range(0, h, 30):
        cv2.line(vis, (0, y), (2*w, y), (0, 255, 0), 1)
    cv2.imshow("Calibration Check (Green Lines should be horizontal)", vis)
    cv2.waitKey(0)
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
