#include "./BSP/CAN/can.h"
#include "./BSP/CAN/qdrive_can_scale.h"

#define QDRIVE_CMD_NOP          0x00U
#define QDRIVE_CMD_ENABLE       0x01U
#define QDRIVE_CMD_DISABLE      0x02U
#define QDRIVE_CMD_CURRENT      0x03U
#define QDRIVE_CMD_SPEED        0x04U
#define QDRIVE_CMD_ANGLE        0x05U
#define QDRIVE_CMD_LOW_SPEED    0x06U
#define QDRIVE_CMD_STEP_ANGLE   0x07U
#define QDRIVE_CMD_CALIBRATE    0x08U
#define QDRIVE_CMD_REBOOT       0xFFU
#define QDRIVE_CMD_SET_ZERO     0xFEU

CAN_HandleTypeDef g_can1_handle;
volatile qdrive_feedback_t g_qdrive_feedback[16];

void can1_init(void)
{
    CAN_FilterTypeDef filter;

    g_can1_handle.Instance = CAN1;
    g_can1_handle.Init.Prescaler = 3;               //42 / 3 = 14;
    g_can1_handle.Init.Mode = CAN_MODE_NORMAL;      
    g_can1_handle.Init.SyncJumpWidth = CAN_SJW_1TQ; //14 / (1 + 11 + 2)= 1M; 
    g_can1_handle.Init.TimeSeg1 = CAN_BS1_11TQ;     
    g_can1_handle.Init.TimeSeg2 = CAN_BS2_2TQ;
    g_can1_handle.Init.TimeTriggeredMode = DISABLE;
    g_can1_handle.Init.AutoBusOff = ENABLE;
    g_can1_handle.Init.AutoWakeUp = ENABLE;
    g_can1_handle.Init.AutoRetransmission = ENABLE;
    g_can1_handle.Init.ReceiveFifoLocked = DISABLE;
    g_can1_handle.Init.TransmitFifoPriority = DISABLE;

    if (HAL_CAN_Init(&g_can1_handle) != HAL_OK)
    {
        while (1)
        {
        }
    }

    filter.FilterBank = 0;
    filter.FilterMode = CAN_FILTERMODE_IDMASK;                      //收到的ID & mask == filterID & mask，符合就收 不符合就丢，0x500-0x50F,与上MASK都等于0x500
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = (QDRIVE_CAN_FEEDBACK_BASE_ID << 5);       //标准ID在过滤器寄存器里要左移五位
    filter.FilterIdLow = 0x0000;
    filter.FilterMaskIdHigh = (0x7F0U << 5);                        
    filter.FilterMaskIdLow = 0x0000;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;                     //符合过滤器的报文进FIFO0
    filter.FilterActivation = ENABLE;
    filter.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&g_can1_handle, &filter) != HAL_OK)
    {
        while (1)
        {
        }
    }

    if (HAL_CAN_Start(&g_can1_handle) != HAL_OK)
    {
        while (1)
        {
        }
    }

    HAL_CAN_ActivateNotification(&g_can1_handle, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void HAL_CAN_MspInit(CAN_HandleTypeDef *hcan)
{
    GPIO_InitTypeDef gpio_init_struct;

    if (hcan->Instance == CAN1)
    {
        __HAL_RCC_CAN1_CLK_ENABLE();
        CAN1_RX_GPIO_CLK_ENABLE();
        CAN1_TX_GPIO_CLK_ENABLE();

        gpio_init_struct.Pin = CAN1_RX_GPIO_PIN;
        gpio_init_struct.Mode = GPIO_MODE_AF_PP;
        gpio_init_struct.Pull = GPIO_PULLUP;
        gpio_init_struct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        gpio_init_struct.Alternate = CAN1_RX_GPIO_AF;
        HAL_GPIO_Init(CAN1_RX_GPIO_PORT, &gpio_init_struct);

        gpio_init_struct.Pin = CAN1_TX_GPIO_PIN;
        gpio_init_struct.Alternate = CAN1_TX_GPIO_AF;
        HAL_GPIO_Init(CAN1_TX_GPIO_PORT, &gpio_init_struct);

        HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 2, 0);
        HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
        HAL_NVIC_SetPriority(CAN1_SCE_IRQn, 2, 1);
        HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);
    }
}

uint8_t qdrive_send_raw(uint8_t motor_id, uint8_t cmd, int16_t data)
{
    CAN_TxHeaderTypeDef tx_header;      //发送帧头
    uint8_t payload[3];                 //数据区
    uint32_t mailbox;                   //发送走邮箱 不走FIFO  接收走FIFO0
    uint16_t raw_data = (uint16_t)data;

    if (motor_id > 0x0F)        //基础ID:0x500, 最多到0x50F
    {
        return 0;
    }

    tx_header.StdId = QDRIVE_CAN_CONTROL_BASE_ID + motor_id;
    tx_header.ExtId = 0;
    tx_header.IDE = CAN_ID_STD;             //标准帧
    tx_header.RTR = CAN_RTR_DATA;           //11位ID仲裁段后的RTR,表明为数据帧
    tx_header.DLC = 3;
    tx_header.TransmitGlobalTime = DISABLE; //不发送时间戳

    payload[0] = cmd;
    payload[1] = (uint8_t)(raw_data & 0xFF);            //小端优先
    payload[2] = (uint8_t)((raw_data >> 8) & 0xFF);

    return HAL_CAN_AddTxMessage(&g_can1_handle, &tx_header, payload, &mailbox) == HAL_OK;   //把报文放进邮箱
}

uint8_t qdrive_send_nop(uint8_t motor_id)
{
    return qdrive_send_raw(motor_id, QDRIVE_CMD_NOP, 0);
}

uint8_t qdrive_enable(uint8_t motor_id)
{
    return qdrive_send_raw(motor_id, QDRIVE_CMD_ENABLE, 0);
}

uint8_t qdrive_disable(uint8_t motor_id)
{
    return qdrive_send_raw(motor_id, QDRIVE_CMD_DISABLE, 0);
}

uint8_t qdrive_calibrate(uint8_t motor_id)
{
    return qdrive_send_raw(motor_id, QDRIVE_CMD_CALIBRATE, 0);
}

uint8_t qdrive_set_zero(uint8_t motor_id)
{
    return qdrive_send_raw(motor_id, QDRIVE_CMD_SET_ZERO, 0);
}

uint8_t qdrive_reboot(uint8_t motor_id)
{
    return qdrive_send_raw(motor_id, QDRIVE_CMD_REBOOT, 0);
}

uint8_t qdrive_current(uint8_t motor_id, float current_a)
{
    return qdrive_send_raw(motor_id, QDRIVE_CMD_CURRENT, qdrive_current_a_to_i16(current_a));
}

uint8_t qdrive_speed(uint8_t motor_id, float speed_rpm)
{
    return qdrive_send_raw(motor_id, QDRIVE_CMD_SPEED, qdrive_speed_rpm_to_i16(speed_rpm));
}

uint8_t qdrive_low_speed(uint8_t motor_id, float speed_rpm)
{
    return qdrive_send_raw(motor_id, QDRIVE_CMD_LOW_SPEED, qdrive_speed_rpm_to_i16(speed_rpm));
}

uint8_t qdrive_angle(uint8_t motor_id, float angle_rad)
{
    return qdrive_send_raw(motor_id, QDRIVE_CMD_ANGLE, qdrive_angle_rad_to_i16(angle_rad));
}

uint8_t qdrive_step_angle(uint8_t motor_id, float step_rad)
{
    return qdrive_send_raw(motor_id, QDRIVE_CMD_STEP_ANGLE, qdrive_step_rad_to_i16(step_rad));
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;      //接收帧头
    uint8_t data[8];                    
    uint8_t motor_id;
    int16_t raw_current;
    int16_t raw_speed;
    uint16_t raw_angle;

    if (hcan->Instance != CAN1)
    {
        return;
    }
    
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, data) != HAL_OK)
    {
        return;
    }

    if (rx_header.IDE != CAN_ID_STD ||
        rx_header.RTR != CAN_RTR_DATA ||        //显性为数据帧 显示为逻辑0 不为则退出
        rx_header.DLC != 8 ||                   //DLC:数据长度码
        rx_header.StdId < QDRIVE_CAN_FEEDBACK_BASE_ID ||
        rx_header.StdId > (QDRIVE_CAN_FEEDBACK_BASE_ID + 0x0F))
    {
        return;
    }

    motor_id = (uint8_t)(rx_header.StdId - QDRIVE_CAN_FEEDBACK_BASE_ID);
    raw_current = (int16_t)((uint16_t)data[2] | ((uint16_t)data[3] << 8));
    raw_speed = (int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8));
    raw_angle = (uint16_t)data[6] | ((uint16_t)data[7] << 8);

    g_qdrive_feedback[motor_id].motor_id = motor_id;
    g_qdrive_feedback[motor_id].state = data[0];
    g_qdrive_feedback[motor_id].error = data[1];
    g_qdrive_feedback[motor_id].current_a = raw_current * 10.0f / 32767.0f;
    g_qdrive_feedback[motor_id].speed_rpm = raw_speed * 1000.0f / 32767.0f;
    g_qdrive_feedback[motor_id].angle_rad = raw_angle * QDRIVE_TWO_PI / 65535.0f;
    g_qdrive_feedback[motor_id].updated++;
}
