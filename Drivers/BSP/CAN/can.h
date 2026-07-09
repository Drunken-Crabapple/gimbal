#ifndef __BSP_CAN_H
#define __BSP_CAN_H

#include "./SYSTEM/sys/sys.h"

/*
        这里将命令和回复基础ID区分开
    主控给电机1发送命令，电机1接收完成之后会给主控发送回复报文，但是发送的时候主控和电机二都在听，如果我们设置命令基础ID为0x400，
    电机2就只用接收0x400-0x40F区间的ID，收到电机1的回复报文后直接滤除
    同样的，主控也只用接收0x500-0x50F区间的ID即可
*/
#define QDRIVE_CAN_CONTROL_BASE_ID   0x400U     //命令报文基础ID
#define QDRIVE_CAN_FEEDBACK_BASE_ID  0x500U     //回复报文基础ID

#define CAN1_RX_GPIO_PORT            GPIOB
#define CAN1_RX_GPIO_PIN             GPIO_PIN_8
#define CAN1_RX_GPIO_AF              GPIO_AF9_CAN1
#define CAN1_RX_GPIO_CLK_ENABLE()    do{ __HAL_RCC_GPIOB_CLK_ENABLE(); }while(0)

#define CAN1_TX_GPIO_PORT            GPIOB
#define CAN1_TX_GPIO_PIN             GPIO_PIN_9
#define CAN1_TX_GPIO_AF              GPIO_AF9_CAN1
#define CAN1_TX_GPIO_CLK_ENABLE()    do{ __HAL_RCC_GPIOB_CLK_ENABLE(); }while(0)

typedef struct
{
    uint8_t motor_id;       
    uint8_t state;          
    uint8_t error;          //保留 固定为0
    float current_a;
    float speed_rpm;
    float angle_rad;        
    uint32_t updated;       //接收次数
} qdrive_feedback_t;

extern CAN_HandleTypeDef g_can1_handle;
extern volatile qdrive_feedback_t g_qdrive_feedback[16];    //保存至多16个电机反馈回来的数据

void can1_init(void);

uint8_t qdrive_send_raw(uint8_t motor_id, uint8_t cmd, int16_t data);
uint8_t qdrive_send_nop(uint8_t motor_id);
uint8_t qdrive_enable(uint8_t motor_id);
uint8_t qdrive_disable(uint8_t motor_id);
uint8_t qdrive_calibrate(uint8_t motor_id);
uint8_t qdrive_set_zero(uint8_t motor_id);
uint8_t qdrive_reboot(uint8_t motor_id);
uint8_t qdrive_current(uint8_t motor_id, float current_a);
uint8_t qdrive_speed(uint8_t motor_id, float speed_rpm);
uint8_t qdrive_low_speed(uint8_t motor_id, float speed_rpm);
uint8_t qdrive_angle(uint8_t motor_id, float angle_rad);
uint8_t qdrive_step_angle(uint8_t motor_id, float step_rad);

#endif
