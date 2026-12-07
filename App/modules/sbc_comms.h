#ifndef SBC_COMMS_H
#define SBC_COMMS_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void     sbc_comms_init(UART_HandleTypeDef *huart);
void     sbc_comms_poll(void);
bool     sbc_comms_send(const uint8_t *data, uint16_t len);
uint32_t sbc_comms_last_rx_ms(void);

#ifdef __cplusplus
}
#endif

#endif /* SBC_COMMS_H */
