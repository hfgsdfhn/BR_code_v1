#include "dataset_capture.h"
#include "bsp_uart.h"
#include "upper.h"
#include "br_protocol.h"
#include <string.h>
#define DATASET_MAGIC 0x44535431UL
typedef struct __attribute__((packed)) { uint32_t magic,tick; float radar_x,radar_y,radar_z,yaw,vx,vy,vw,left[5],right[5]; uint16_t crc; } dataset_frame_t;
static uint8_t prev_key;
static uint16_t crc16(const uint8_t *p,uint32_t n){uint16_t c=0xffffU;while(n--){c^=*p++;for(uint8_t i=0;i<8;i++)c=(c&1U)?(c>>1)^0xa001U:c>>1;}return c;}
void DatasetCapture_Poll(uint8_t switch_state,uint8_t key,float vx,float vy,float vw){
/* PC3=0 is the existing manual mode. Within manual mode, PA6 high and
   PA5 low are represented by the same switch bits used in arm_task.c. */
uint8_t manual=(uint8_t)(((switch_state&0x20U)==0U)&&((switch_state&1U)==0U)&&((switch_state&2U)!=0U));
uint8_t fire=(uint8_t)(manual&&(key!=0U));
if(fire&&!prev_key){dataset_frame_t f={0};f.magic=DATASET_MAGIC;f.tick=HAL_GetTick();f.radar_x=g_br_pose.x_mm*.001f;f.radar_y=g_br_pose.y_mm*.001f;f.radar_z=g_br_pose.z_mm*.001f;f.yaw=g_br_pose.yaw_urad*1e-6f;f.vx=vx;f.vy=vy;f.vw=vw;memcpy(f.left,(const void*)arm_feedback_angle[0],sizeof f.left);memcpy(f.right,(const void*)arm_feedback_angle[1],sizeof f.right);f.crc=crc16((const uint8_t*)&f,sizeof f-2U);(void)BspUart_Send(BSP_UART_COMPUTER,(const uint8_t*)&f,sizeof f);}prev_key=fire;}
