import rosbag
import sys
import numpy as np

# Usage: python3 check_timediff.py <bag_file_path>

def calculate_time_diff(bag_path, topic_left, topic_right):
    print(f"Opening bag: {bag_path}")
    bag = rosbag.Bag(bag_path)
    
    t_left = []
    t_right = []
    
    print("Reading messages...")
    for topic, msg, t in bag.read_messages(topics=[topic_left, topic_right]):
        if topic == topic_left:
            t_left.append(msg.header.stamp.to_sec())
        elif topic == topic_right:
            t_right.append(msg.header.stamp.to_sec())
            
    bag.close()
    
    # Convert to numpy array
    t_left = np.array(t_left)
    t_right = np.array(t_right)
    
    print(f"Left topic ({topic_left}) frames: {len(t_left)}")
    print(f"Right topic ({topic_right}) frames: {len(t_right)}")
    
    if len(t_left) == 0 or len(t_right) == 0:
        print("ERROR: No data found! Check your topic names carefully.")
        return

    # Calculate time difference
    diffs = []
    for tl in t_left:
        # Find nearest timestamp in right camera
        if len(t_right) > 0:
            idx = (np.abs(t_right - tl)).argmin()
            tr_nearest = t_right[idx]
            diffs.append(abs(tl - tr_nearest))
        
    if len(diffs) == 0:
        print("ERROR: Could not calculate differences.")
        return

    diffs_ms = np.array(diffs) * 1000 # Convert to ms
    
    print("\n" + "="*40)
    print("   TIME SYNCHRONIZATION REPORT   ")
    print("="*40)
    print(f"Max Difference : {np.max(diffs_ms):.4f} ms")
    print(f"Avg Difference : {np.mean(diffs_ms):.4f} ms")
    print(f"Std Deviation  : {np.std(diffs_ms):.4f} ms")
    print("="*40)
    
    avg = np.mean(diffs_ms)
    if avg < 1.0:
        print("RESULT: PERFECT (Hardware Sync) - < 1ms")
    elif avg < 20.0:
        print("RESULT: ACCEPTABLE (Software Sync) - < 20ms")
        print("NOTE: Please use --approx-sync in Kalibr")
    else:
        print("RESULT: BAD SYNC - > 20ms")
        print("WARNING: Calibration may fail or be inaccurate.")

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python3 check_timediff.py <bag_file>")
    else:
        # !!! CHECK YOUR TOPICS !!!
        # These match your previous bag recording topics
        topic1 = "/left_camera1/image_raw"
        topic2 = "/left_camera3/image_raw"
        calculate_time_diff(sys.argv[1], topic1, topic2)