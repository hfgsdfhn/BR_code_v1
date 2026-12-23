
#ifndef MY_MAIN_H
#define MY_MAIN_H /* 与 MY_MAIN_H 对应的控制或状态参数 */

#include "stm32h7xx_hal.h"

typedef enum
{
    ERROR_CODE_NONE = 0, /* 流程空闲或无动作状态 */
    ERROR_CODE_SYSTEM_CLOCK, /* 对应错误或故障状态 */
    ERROR_CODE_PERIPHERAL_CLOCK, /* 对应错误或故障状态 */
    ERROR_CODE_SPI6_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_FDCAN1_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_FDCAN2_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_FDCAN3_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_M2006_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_M3508_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_RS00_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_RS05_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_AK60_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_J4310_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_RS01_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_VESC_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_CAN_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_USART_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_W25Q128_INIT, /* 对应错误或故障状态 */
    ERROR_CODE_HAL_HANDLER, /* 对应错误或故障状态 */
    ERROR_CODE_ASSERT, /* 对应错误或故障状态 */
    ERROR_CODE_HARDFAULT, /* 对应错误或故障状态 */
    ERROR_CODE_MEMMANAGE, /* 对应错误或故障状态 */
    ERROR_CODE_BUSFAULT, /* 对应错误或故障状态 */
    ERROR_CODE_USAGEFAULT /* 对应错误或故障状态 */
} Error_Code;

extern volatile Error_Code g_error_code; /* 与 g_error_code 对应的控制或状态参数 */
extern volatile const char *g_error_handler_file; /* 与 g_error_handler_file 对应的控制或状态参数 */
extern volatile uint32_t g_error_handler_line; /* 与 g_error_handler_line 对应的控制或状态参数 */
extern volatile uint32_t g_error_handler_return_address; /* 与 g_error_handler_return_address 对应的控制或状态参数 */
extern volatile uint32_t g_error_handler_ipsr; /* 与 g_error_handler_ipsr 对应的控制或状态参数 */
extern volatile uint32_t g_error_handler_cfsr; /* 与 g_error_handler_cfsr 对应的控制或状态参数 */
extern volatile uint32_t g_error_handler_hfsr; /* 与 g_error_handler_hfsr 对应的控制或状态参数 */
extern volatile uint32_t g_error_handler_bfar; /* 与 g_error_handler_bfar 对应的控制或状态参数 */
extern volatile uint32_t g_error_handler_mmfar; /* 与 g_error_handler_mmfar 对应的控制或状态参数 */

void Error_FaultCapture(Error_Code code, uint32_t *stack);

void My_Init(void);

#ifndef MY_IMU_DEVICE_ID
#define MY_IMU_DEVICE_ID 0U /* 与 MY_IMU_DEVICE_ID 对应的控制或状态参数 */

#endif
#define MY_IMU_TIMEOUT_MS 200U /* 执行器轨迹规划时间 */

void My_OnImuRx(const uint8_t *data, uint16_t size);
extern volatile float g_whole_yaw_deg; /* 底盘目标或当前航向角 */
extern volatile uint8_t g_whole_yaw_valid; /* 底盘目标或当前航向角 */

extern volatile uint8_t g_whole_yaw_manual; /* 底盘目标或当前航向角 */


extern volatile uint8_t g_rs_recovery_motion_release; /* 与 g_rs_recovery_motion_release 对应的控制或状态参数 */

#endif

