/* Host declarations for exercising the production sys_can receive path. */
#ifndef TEST_CAN_HAL_STUB_H
#define TEST_CAN_HAL_STUB_H

#include <stdint.h>

typedef struct { unsigned bus; } CAN_HandleTypeDef;
typedef struct {
    uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow;
    uint32_t FilterBank, FilterMode, FilterScale, FilterFIFOAssignment;
    uint32_t FilterActivation, SlaveStartFilterBank;
} CAN_FilterTypeDef;
typedef struct { uint32_t StdId, ExtId, IDE, RTR, DLC; } CAN_RxHeaderTypeDef;
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;

#define CAN_RI0R_RTR      0x00000002U
#define CAN_RI0R_IDE      0x00000004U
#define CAN_RI0R_EXID_Pos 3U
#define CAN_RI0R_EXID     0x001FFFF8U
#define CAN_RI0R_STID_Pos 21U
#define CAN_RI0R_STID     0xFFE00000U
#define CAN_ID_EXT        CAN_RI0R_IDE
#define CAN_RTR_DATA      0U
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERSCALE_32BIT 1U
#define CAN_FILTER_FIFO0      0U
#define CAN_RX_FIFO0          0U
#define CAN_RX_FIFO1          1U
#define CAN_IT_RX_FIFO0_MSG_PENDING 2U
#define CAN_IT_RX_FIFO1_MSG_PENDING 16U
#define ENABLE 1U
#define __DMB() ((void)0)

typedef struct { uint32_t counter; } TIM_HandleTypeDef;
#define __HAL_TIM_GET_COUNTER(timer) ((timer)->counter)
uint32_t HAL_GetTick(void);

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, const CAN_FilterTypeDef *filter);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t interrupts);
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *hcan, uint32_t fifo);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t fifo,
                                       CAN_RxHeaderTypeDef *header, uint8_t *bytes);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);

#endif
