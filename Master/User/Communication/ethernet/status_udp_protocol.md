# W5500 UDP 网口协议（MCU 侧）

协议标准以 BR 小电脑仓库的 `docs/MCU_ETHERNET.md` 为准，这里只记 MCU 这端实际收发的部分。

## 帧格式

每个 UDP 数据报一帧，帧长 `14 + N`，多字节字段大端：

| 偏移 | 字节 | 字段 |
| ---: | ---: | --- |
| 0 | 2 | 魔数 `42 52`（'BR'） |
| 2 | 1 | 版本 `01`，双臂 Sky 为 `03` |
| 3 | 1 | 类型见下表 |
| 4 | 4 | 序号，按发送流逐帧加一 |
| 8 | 2 | 载荷长度 N |
| 10 | N | 载荷 |
| 10+N | 4 | CRC-32/ISO-HDLC，覆盖前 `10+N` 字节 |

0x03 载荷：`pose_time_us`(u64, 微秒) + `x_mm`/`y_mm`/`z_mm`(i32, 毫米) + `yaw_urad`(i32, 微弧度)，
整帧 38 字节。

## MCU 这端的行为

- 接收 0x03 时，校验长度/Magic/版本/载荷长度/类型/CRC，任一项不过就分类计数丢弃，不更新位姿。
- 同一段运行里 `pose_time_us` 必须严格递增；重复或乱序只加 `drop_order`，不刷新接收时刻。
- 500 ms 没有新的已接受帧 → `valid=0`，位置保留最后已知值，不清零。
- 收到 0x01 只计数、不自动回包，收到 0x02 忽略。0x04、0x05 交给视觉模块。
- 每 20 ms 向 192.168.7.10:5000 发送链路测试和左右臂反馈，共享原发送序号。状态帧另发往 5002。

| 类型 | 载荷字节 | 方向与用途 |
|---|---:|---|
| 0x01 | 0 | 双向链路测试 |
| 0x02 | 25 | MCU → BR 关节反馈 |
| 0x03 | 24 | BR → MCU 车体位姿 |
| 0x04 | 26 | BR → MCU 双臂 Sky，版本 3 |
| 0x05 | 25 | BR → MCU 红蓝块 |
| 0x06 | 86 | MCU → BR 完整状态，版本 1 |

## 地址

MCU（W5500）：`192.168.7.100/24`，UDP 端口 `5000`，网关 `0.0.0.0`。
BR 侧对应网口 `enp4s0 = 192.168.7.10/24`。不要和 `eno1` 上 MID-360 的 `192.168.1.0/24` 混用。

## 接收状态

在全局 `g_br_pose`（96 字节，字段见 `br_protocol.h`）里，用 SWD 读，不看任何回传协议。
常用字段：`valid`、`x_mm/y_mm/z_mm/yaw_urad`、`accepted`、`drop_crc`、`drop_order`、
`rate_mhz`（Hz×1000）、`stale_ms`。

## 0x06 状态反馈（上位机接收）

`192.168.7.100:5000 → 192.168.7.10:5002`，UDP 单播，目标 50 Hz。首次状态更新完成后开始发送，每周期取最新快照。无确认、无重传。每包 100 字节，前 10 字节按上表解析，前四字节固定为 `42 52 01 06`，长度字段为 `00 56`。

偏移从数据报首字节 0 开始，无填充。f32 为 IEEE 754 单精度，i16 为有符号补码，u8、u32 为无符号整数。所有多字节值均为大端。

| 偏移 | 类型 | 字段 | 含义与单位 |
|---:|---|---|---|
| 10 | f32 | dt35_right | 右测距，当前固定为 0，无有效读数 |
| 14 | f32 | dt35_front | 前测距，当前固定为 0，无有效读数 |
| 18 | i16 | remote.joy_x | 摇杆 X 原始值 |
| 20 | i16 | remote.joy_y | 摇杆 Y 原始值 |
| 22 | u8 | remote.shoulder_left | 左肩键原始值 |
| 23 | u8 | remote.shoulder_right | 右肩键原始值，按 0～3 区分 |
| 24 | u8 | remote.switch_state | 开关位图 |
| 25、26、27 | u8 × 3 | remote.key[0..2] | 按键位图 |
| 28 | u32 | remote.last_update_tick | 最后一次有效遥控帧的 MCU 时刻，ms |
| 32 | u8 | remote.online | 1 在线，0 离线 |
| 33、37、41 | f32 × 3 | target_speed.vx、vy、vw | 目标速度，m/s、m/s、rad/s |
| 45、49、53 | f32 × 3 | current_speed.vx、vy、vw | 当前速度，m/s、m/s、rad/s |
| 57、61、65 | f32 × 3 | pos.x、y、z | 位置，m，对应 0x03 的 X、−Y、Z 换算值，超时保留旧位置 |
| 69 | u8 | chassis_status.path_flag | 0 STOP_ROLL，1 RUN_ROLL，2 DIKUAI_OK |
| 70 | u8 | chassis_status.is_path_finish | 路径枚举，不能作为布尔值解析 |
| 71 | f32 | chassis_status.target_yaw | 底盘反馈的目标航向，rad |
| 75 | f32 | target_yaw | 状态任务目标航向，rad |
| 79 | f32 | current_yaw | 当前航向，rad |
| 83 | f32 | stp23l_up_distance_cm | 上测距，cm |
| 87 | f32 | stp23l_down_distance_cm | 下测距，cm |
| 91 | u32 | sequence | 状态任务采样序号 |
| 95 | u8 | upper_load | PE4 上层负载状态，1 表示按键按下，0 表示未按下 |
| 96 | u32 | CRC32 | 覆盖偏移 0～95，含帧头 |

帧头偏移 4 的序号从 1 开始，每次尝试发送 0x06 加一，按 2³² 回绕，重启后重新计数。偏移 91 的序号随状态更新递增，正常情况下会跳号。判断漏帧使用帧头序号，注意重启、乱序和本地发送失败也可能造成不连续。

### 遥控器位定义

从 bit0 到 bit7 依次排列，未列位忽略。遥控器离线时不依据按键值判断操作。

- switch_state：PA6、PA5、PA4、PA1、PA0、PC3。PA6、PA5、PC3 对应的 low_mode 为 1 表示低电平，0 表示高电平。
- key[0]：PD10、PD11、PD12、PD13、PD14、PD15、PA8、PA11。
- key[1]：PA12、PE6、PE3、PE4、PE5、PE2、PE1、PE0。
- key[2]：PD3、PD4、PD5、PD6、PD7。这里发送原始位图，未应用本地消抖。

### 路径枚举

- 0 `GO_TO_SLOPE`
- 1 `TO_NEAR_L1_PUBLIC_BIG_BLOCK`
- 2 `TO_NEAR_L1_PRIVATE_BIG_BLOCK`
- 3 `TO_NEAR_L1_PRIVATE_SKY_BLOCK`
- 4 `TO_NEAR_L1_PUBLIC_SKY_BLOCK`
- 5 `BACK_TO_HANDOFF_THEN_BALL_PICKUP`
- 6 `BACK_FROM_NEAR_L1_PUBLIC_TO_HANDOFF`
- 7 `BACK_FROM_NEAR_L1_PRIVATE_TO_HANDOFF`
- 8 `TO_FIVE_COLOR_STONE_L2_PREP_POINT`
- 9 `TO_FIVE_COLOR_STONE_PLACE`
- 10 `DUI_KUAI_DADI`
- 11 `SHANG_L2`
- 12 `DUI_KUAI_OK`
- 13 `GO_L2_NEAR`
- 14 `GO_L2_FAR`
- 15 `BACK_L2_NEAR`
- 16 `BACK_L2_FAR`
- 17 `DOWN_L2`
- 18 `L2_N_Tian`
- 19 `L2_F_Tian`
- 20 `TO_L2_Tian`
- 21 `QIU_BACK`
- 22 `L2_OPP_R`
- 23 `L2_OPP_L`
- 24 `PATH_STATE_NO`

### 校验与示例帧

CRC-32/ISO-HDLC，反射多项式 0xEDB88320，初值和最终异或均为 0xFFFFFFFF，输入输出反射。ASCII `123456789` 应得 `0xCBF43926`。以下为构造示例，发送序号 7，摇杆 (−123, 456)，路径 24，采样序号 1000。

```text
42 52 01 06 00 00 00 07 00 56 00 00 00 00 00 00
00 00 FF 85 01 C8 02 03 21 10 80 05 00 01 E2 40
01 3F 80 00 00 C0 00 00 00 3F 00 00 00 BF 80 00
00 40 00 00 00 BF 00 00 00 40 40 00 00 C0 80 00
00 40 A0 00 00 01 18 3F C0 00 00 BF C0 00 00 3E
80 00 00 41 48 00 00 42 34 00 00 00 00 03 E8 01
A7 78 DB 7C
```

### Python 3 接收示例

在上位机运行，使用标准库。返回的元组按上表逐项排列，数组展开为独立元素。

```python
import socket
import struct
import zlib

payload = struct.Struct(">2f2h6BIB9f2B5fIB")


def decode(packet):
    if len(packet) != 100 or packet[:4] != b"BR\x01\x06":
        return None
    seq, size = struct.unpack_from(">IH", packet, 4)
    if size != payload.size or zlib.crc32(packet[:96]) != int.from_bytes(packet[96:], "big"):
        return None
    return seq, payload.unpack_from(packet, 10)


if __name__ == "__main__":
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("192.168.7.10", 5002))
        while True:
            packet, peer = sock.recvfrom(65535)
            if peer != ("192.168.7.100", 5000):
                continue
            result = decode(packet)
            if result is not None:
                seq, fields = result
                print(seq, fields)
```
