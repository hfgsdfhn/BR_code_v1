#ifndef M2006_SIMPLE_H
#define M2006_SIMPLE_H
#include "bsp_can.h"
#include <stdbool.h>
#include <stdint.h>
#define M2006_SIMPLE_ENABLE 1U
#define M2006_SIMPLE_DISABLE 0U
#define M2006_SIMPLE_MODE_STOP 0U
#define M2006_SIMPLE_MODE_POSITION 1U
#define M2006_SIMPLE_CMD_ID 0x300U
#define M2006_SIMPLE_FB_BASE 0x310U
typedef struct
{
    CAN_HandleTypeDef *motor_can;
    CAN_HandleTypeDef *host_can;
    uint8_t id;
    int direction;
    uint16_t encoder;
    int16_t speed_rpm;
    int16_t current_raw;
    uint8_t temperature;
    int32_t total_encoder;
    uint16_t last_encoder;
    bool received;
    bool feedback_online;
    uint8_t mode;
    float target_deg;
    int16_t command_current;
} m2006_simple_t;
HAL_StatusTypeDef M2006_SimpleInit(m2006_simple_t *m, CAN_HandleTypeDef *motor_can,
                                   CAN_HandleTypeDef *host_can, uint8_t id, int direction);
void M2006_SimpleSetTarget(m2006_simple_t *m, uint8_t mode, float target_deg);
void M2006_SimpleSetEnable(m2006_simple_t *m, uint8_t enable);
void M2006_SimpleOnMotorFrame(m2006_simple_t *m, const can_frame_t *f);
void M2006_SimpleService(m2006_simple_t *m, float dt_s);
void M2006_SimpleSendHostFeedback(const m2006_simple_t *m);
#endif
