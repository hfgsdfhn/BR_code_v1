#ifndef __ETHERNET_H
#define __ETHERNET_H

/* W5500 初始化，以及 UDP 收发任务。
 * 收包任务在 osDelay(2) 里以 500Hz 轮询 socket，把 BR 帧解进 g_br_pose（br_protocol.c）。 */
void W5500_Port_Init(void);
void W5500_UdpInit(void);

#endif
