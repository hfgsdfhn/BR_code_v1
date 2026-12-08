#ifndef __ETHERNET_H
#define __ETHERNET_H

/* W5500 初始化，以及只收不发的 UDP 收包任务。
 * 收包任务在 osDelay(2) 里以 500Hz 轮询 socket，把 BR 帧解进 g_br_pose（br_protocol.c）。 */
void W5500_Port_Init(void);
void W5500_UdpTask(void *argument);

#endif
