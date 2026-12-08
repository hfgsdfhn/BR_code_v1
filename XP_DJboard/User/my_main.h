#ifndef CAN_BOARD_MY_MAIN_H
#define CAN_BOARD_MY_MAIN_H
#include "bsp_can.h"
#include "m2006.h"
#include "j4310.h"
#include "main.h"
extern m2006_t board_m2006[2];
extern j4310_t board_j4310;
extern volatile uint8_t board_cup_enable;
void Board_CupTaskInit(void);
void My_Main(void);
void Board_CanHostFrameParsed(void);
void Board_CanFeedbackSent(void);
void Board_CanCommunicationError(void);
void Board_CanStatusStep(void);
#endif


bool Board_CupJ4310StartupLock(void);
void Board_CupStartupStep(void);
