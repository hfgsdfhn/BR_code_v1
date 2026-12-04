#ifndef XP_DJBOARD_H723_H
#define XP_DJBOARD_H723_H

#include "bsp_can.h"
#include "m2006.h"

void XpDjBoard_H723_OnHostFrame(const can_frame_t *frame, m2006_t motors[2]);
void XpDjBoard_H723_ApplyLocalConfig(m2006_t motors[2]);
void XpDjBoard_H723_SendFeedback(const m2006_t *motor);

#endif
