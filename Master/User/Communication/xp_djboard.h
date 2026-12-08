#ifndef XP_DJBOARD_H
#define XP_DJBOARD_H
#include "../Peripheral/CAN/bsp_can.h"
#include <stdbool.h>
void XpDjBoard_SendTargets(uint8_t suction_enable);
bool XpDjBoard_OnFrame(const can_frame_t *frame);
void XpDjBoard_SendJ4310Target(uint8_t enable);
#endif
