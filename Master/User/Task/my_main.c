
#include "ethernet.h"
#include "my_main.h"
#include "upper.h"
#include "arm_task.h"
#include "bsp_can.h"
#include "cmsis_os2.h"
#include "flash.h"
#include "usart.h"
#include "spi.h"
#include "chassis.h"
#include "fdcan.h"
#include "remote.h"
#include "status_task.h"
#include "cup_task.h"
#include "../Mechanism/Upper/arm_config.h"
#include "../Mechanism/Upper/cup_config.h"

rs_motor_t rs05_ucup;
m2006_t m2006_ucup[1];
m2006_t m2006_dcup[2];
m3508_t m3508_dcup[1];
m2006_t m2006_larm; 
rs_motor_t rs01_rarm;
rs_motor_t rs00_larm[2], rs00_rarm[2];
rs_motor_t rs05_larm, rs05_rarm;
j4310_t j4310_larm, j4310_rarm, j4310_ucup;

volatile Error_Code g_error_code = ERROR_CODE_NONE; /* 与 ERROR_CODE_NONE 对应的控制或状态参数 */
volatile const char *g_error_handler_file = NULL; /* 与 NULL 对应的控制或状态参数 */
volatile uint32_t g_error_handler_line = 0U; /* 错误处理发生源代码行号 */
volatile uint32_t g_error_handler_return_address = 0U; /* 错误处理返回地址 */
volatile uint32_t g_error_handler_ipsr = 0U; /* 错误处理时的中断状态寄存器值 */
volatile uint32_t g_error_handler_cfsr = 0U; /* 错误处理时的配置故障状态寄存器值 */
volatile uint32_t g_error_handler_hfsr = 0U; /* 错误处理时的硬故障状态寄存器值 */
volatile uint32_t g_error_handler_bfar = 0U; /* 错误处理时的总线故障地址 */
volatile uint32_t g_error_handler_mmfar = 0U; /* 错误处理时的存储管理故障地址 */

void Error_FaultCapture(Error_Code code, uint32_t *stack)
{
    g_error_code = code;
    g_error_handler_file = "CPU Fault";
    g_error_handler_line = 0U;
    g_error_handler_return_address = (stack != NULL) ? stack[6] : 0U;
    g_error_handler_ipsr = __get_IPSR();
    g_error_handler_cfsr = SCB->CFSR;
    g_error_handler_hfsr = SCB->HFSR;
    g_error_handler_bfar = SCB->BFAR;
    g_error_handler_mmfar = SCB->MMFAR;
    __disable_irq();
    while (1)
    {
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    (void)huart;
}


void My_Init(void)
{
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;

    (void)HAL_SPI_Init(&hspi1);

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

    Arm_TaskInit();
    if (BspCan_Init() != HAL_OK)
    {
        g_error_code = ERROR_CODE_CAN_INIT;
    }

    M2006_Init(&m2006_dcup[0], &hfdcan2, 2U, -1);
    M2006_Init(&m2006_dcup[1], &hfdcan2, 3U, 1);
    M3508_Init(&m3508_dcup[0], &hfdcan2, 5U, 1);
    M2006_StartSoftwareZeroCalibration(&m2006_dcup[0]);
    M2006_StartSoftwareZeroCalibration(&m2006_dcup[1]);
    M3508_StartSoftwareZeroCalibration(&m3508_dcup[0]);

    M2006_Init(&m2006_ucup[0], &hfdcan3, 2U, -1);
    m2006_ucup[0].target = M2006_STARTUP_HOLD_DEG;
    RS_Init(&rs05_ucup, RS_MODEL_05, &hfdcan3, 7U, 1);
    suction_target[ucup][1U] = 5.0f;
    RS_SetTargetMIT(&rs05_ucup, RS_MODE_MIT, 0.0f, 5.0f);
    J4310_Init(&j4310_ucup, &hfdcan3, 6U, 0x16U, -1);
    suction_target[ucup][2U] = 0.0f;
    J4310_SetTargetMIT(&j4310_ucup, J4310_MODE_MIT, 0.0f, 0.0f);
    j4310_ucup.set_zero_position_request = 0U;

    M2006_Init(&m2006_larm, &hfdcan2, 1U, -1);
    RS_Init(&rs00_larm[0], RS_MODEL_00, &hfdcan2, 2U, 1);
    RS_Init(&rs00_larm[1], RS_MODEL_00, &hfdcan2, 3U, 1);
    J4310_Init(&j4310_larm, &hfdcan2, 4U, 4U, -1);
    RS_Init(&rs05_larm, RS_MODEL_05, &hfdcan2, 5U, 1);

    RS_Init(&rs01_rarm, RS_MODEL_01, &hfdcan3, 1U, -1);
    RS_Init(&rs00_rarm[0], RS_MODEL_00, &hfdcan3, 2U, -1);
    RS_Init(&rs00_rarm[1], RS_MODEL_00, &hfdcan3, 3U, -1);
    J4310_Init(&j4310_rarm, &hfdcan3, 4U, 4U, 1);
    RS_Init(&rs05_rarm, RS_MODEL_05, &hfdcan3, 5U, 1);
    configure_motor_gains();
    Status_InitGpio();
    Status_ApplyGpio();
    Upper_BindMotors(&upper_state);
    SuctionCup_Init();
    Remote_Init();
    W5500_Port_Init();
    chassis_init();
}

