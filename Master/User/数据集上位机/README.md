# 数据集上位机
运行 `python dataset_host.py`，通过 DAPLink UART10 接收姿态帧，自动保存 CSV 并绘制底盘、左臂、右臂曲线。文本帧格式为 `POSE,timestamp,radar_x,radar_y,radar_z,yaw,vx,vy,left_root,left_shoulder,left_elbow,left_wrist,left_rotate,right_root,right_shoulder,right_elbow,right_wrist,right_rotate`。二进制帧为 `AA 55 01 02 seq(2) len(1) payload crc(2)`，payload 为 18 个 little-endian int16，单位 0.01。

依赖：`python -m pip install pyserial`