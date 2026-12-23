#ifndef HOST_BXCAN_HAL_STUB_H
#define HOST_BXCAN_HAL_STUB_H

/* Test-only subset of the STM32F1 HAL CAN API. */
#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
#define CAN_ESR_BOFF 4U
typedef struct { uint32_t ESR; } CAN_TypeDef;
typedef struct { CAN_TypeDef *Instance; uint32_t ErrorCode; } CAN_HandleTypeDef;
typedef struct {
    uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow;
    uint32_t FilterFIFOAssignment, FilterBank, FilterMode, FilterScale;
    uint32_t FilterActivation, SlaveStartFilterBank;
} CAN_FilterTypeDef;
typedef struct {
    uint32_t StdId, ExtId, IDE, RTR, DLC, Timestamp, FilterMatchIndex;
} CAN_RxHeaderTypeDef;
typedef struct {
    uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime;
} CAN_TxHeaderTypeDef;

#define ENABLE 1U
#define CAN_FILTERMODE_IDLIST 1U
#define CAN_FILTERSCALE_32BIT 1U
#define CAN_FILTER_FIFO0 0U
#define CAN_RX_FIFO0 0U
#define CAN_ID_STD 0U
#define CAN_ID_EXT 4U
#define CAN_RTR_DATA 0U
#define CAN_RTR_REMOTE 2U
#define CAN_IT_RX_FIFO0_MSG_PENDING 2U
#define CAN_IT_RX_FIFO0_OVERRUN 8U
#define __DMB() ((void)0)

uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *, const CAN_FilterTypeDef *);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *, uint32_t,
                                       CAN_RxHeaderTypeDef *, uint8_t *);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *, const CAN_TxHeaderTypeDef *,
                                       const uint8_t *, uint32_t *);
uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *, uint32_t);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *);
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *);


/* Minimal timer registers for the board PWM arithmetic tests. */
typedef struct {
    volatile uint32_t CR1,CCER,PSC,ARR,CCR1,CCR2,CCR3,CCR4,CCMR1,CCMR2,EGR,SR;
} TIM_TypeDef;
extern TIM_TypeDef test_timers[2];
#define TIM2 (&test_timers[0])
#define TIM3 (&test_timers[1])
#define TIM_CR1_ARPE 128U
#define TIM_CR1_CEN 1U
#define TIM_CCMR1_OC1PE 8U
#define TIM_CCMR1_OC2PE 2048U
#define TIM_CCMR2_OC3PE 8U
#define TIM_CCMR2_OC4PE 2048U
#define TIM_EGR_UG 1U
uint32_t HAL_RCC_GetHCLKFreq(void);

#endif
