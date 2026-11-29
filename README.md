# BR_code_v1

BR的B3和B5分别控制12V开关和5V开关，B7和B8分别控制两个缓启动电机电源开关

# 网口通信（W5500）

MCU 地址 `192.168.7.100/24`，UDP 端口 5000；BR 侧对应网口 `enp4s0 = 192.168.7.10/24`。
MCU 只收 BR 发来的 `0x03` 车体位姿帧（38 字节），按 `pose_time_us` 拒重/拒乱序，500 ms 没有新帧就置无效。
帧格式、地址与板端状态字段见 [status_udp_protocol.md](Master/User/Communication/ethernet/status_udp_protocol.md)。

# 底盘can小板通信协议

小板间的通信都用CAN1
小端序
主控 to 底盘小板
                   CAN ID 0x81：4个int16，发送目标速度
                   CAN ID 0x82：4个int16，发送目标电流
                   数据按小端序排列
主控 to 大疆小板    1，2： 选择行动模式，前一个字节控制四个3508升降，后一个字节控制上台阶的模式
                   3，4，5，6：float32 发送一个目标速度

底盘小板 to 主控    目前只提供通用发送接口，电机状态上报暂不实现


