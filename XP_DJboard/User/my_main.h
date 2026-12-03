#ifndef CAN_BOARD_MY_MAIN_H
#define CAN_BOARD_MY_MAIN_H
#include "bsp_can.h"
#include "m2006.h"
#include "main.h"
extern m2006_t board_m2006[2];
extern volatile uint8_t board_cup_enable;
void Board_CupTaskInit(void);
void Board_CupTaskStep(void);
void My_Main(void);
void Board_CanHostFrameParsed(void);
void Board_CanFeedbackSent(void);
void Board_CanCommunicationError(void);
void Board_CanStatusStep(void);
#endif
