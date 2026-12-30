#include "dataset_capture.h"
#include "bsp_uart.h"
#include "upper.h"
#include "br_protocol.h"
#include <string.h>
static uint8_t ping_state;
static uint16_t crc16(const uint8_t *p,uint32_t n){uint16_t c=0xffffU;while(n--){c^=*p++;for(uint8_t i=0;i<8;i++)c=(c&1U)?(c>>1)^0xa001U:c>>1;}return c;}
void DatasetCapture_Poll(const remote_t *state, float vx, float vy, float vw)
{
    static uint16_t previous_held;
    const uint8_t switches = state->switch_state;
    /* 保留采集开关组合，只有在该模式内松开按键才记录一帧。 */
    const uint8_t enabled = (switches & 0x23U) == 0x22U;
    const uint16_t held = Remote_UpperHeld(state) & (1U << 4U);
    if (!Remote_Released(&previous_held, held, state->online && enabled))
        return;

    dataset_frame_t f={0};
    f.magic=DATASET_MAGIC;
    f.tick=HAL_GetTick();
    f.radar_x=g_br_pose.x_mm*.001f;
    f.radar_y=g_br_pose.y_mm*.001f;
    f.radar_z=g_br_pose.z_mm*.001f;
    f.yaw=g_br_pose.yaw_urad*1e-6f;
    f.vx=vx;
    f.vy=vy;
    f.vw=vw;
    memcpy(f.left,(const void*)arm_feedback_angle[0],sizeof f.left);
    memcpy(f.right,(const void*)arm_feedback_angle[1],sizeof f.right);
    f.crc=crc16((const uint8_t*)&f,sizeof f-2U);
    (void)BspUart_Send(BSP_UART_COMPUTER,(const uint8_t*)&f,sizeof f);
}
void DatasetCapture_OnRx(const uint8_t *data,uint16_t len){while(len--){uint8_t c=*data++;if((ping_state==0U&&c=='P')||(ping_state==1U&&c=='I')||(ping_state==2U&&c=='N')||(ping_state==3U&&c=='G')){ping_state++;if(ping_state==4U)ping_state=0U;}else{ping_state=(c=='P')?1U:0U;}if(c=='\n'&&ping_state==0U)(void)BspUart_Send(BSP_UART_COMPUTER,(const uint8_t*)"PONG\n",5U);}}
