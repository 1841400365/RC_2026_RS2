#ifndef RC_HOST_CMD_H
#define RC_HOST_CMD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <stdint.h>

typedef enum {
    RC_HOST_CMD_NONE = 0,
    RC_HOST_CMD_ZERO_SAVE_CURRENT,
    RC_HOST_CMD_ZERO_SET_RAD,
    RC_HOST_CMD_ZERO_GET,
    RC_HOST_CMD_ZERO_CLEAR
} RcHostCmdType_t;

typedef struct {
    RcHostCmdType_t type;
    float value_rad;
} RcHostCmd_t;

void rc_host_cmd_init(void);
void rc_host_cmd_process_rx_complete(UART_HandleTypeDef *huart);
void rc_host_cmd_process_uart_error(UART_HandleTypeDef *huart);
uint8_t rc_host_cmd_fetch(RcHostCmd_t *out_cmd);

#ifdef __cplusplus
}
#endif

#endif /* RC_HOST_CMD_H */
