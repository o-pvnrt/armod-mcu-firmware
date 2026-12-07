#ifndef SBC_COMMS_H
#define SBC_COMMS_H

#include "main.h"
#include "sbc_protocol.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*sbc_frame_cb_t)(const sbc_frame_t *frame);

void     sbc_comms_init(UART_HandleTypeDef *huart, sbc_frame_cb_t rx_cb);
void     sbc_comms_poll(void);
bool     sbc_comms_send(const uint8_t *data, uint16_t len);
bool     sbc_comms_send_frame(uint8_t msg_id, const void *payload, uint8_t len);
bool     sbc_comms_is_connected(uint32_t timeout_ms);
uint32_t sbc_comms_last_rx_ms(void);
uint32_t sbc_comms_crc_errors(void);

#ifdef __cplusplus
}
#endif

#endif /* SBC_COMMS_H */
