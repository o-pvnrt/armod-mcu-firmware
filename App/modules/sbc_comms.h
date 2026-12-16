/**
 * @file sbc_comms.h
 * @brief UART DMA communication between the MCU and the Raspberry Pi.
 */

#ifndef SBC_COMMS_H
#define SBC_COMMS_H

#include "main.h"
#include "sbc_protocol.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Callback function called whenever a valid message arrives from the Pi.
 *
 * @param[in] frame Pointer to the received message frame.
 */
typedef void (*sbc_frame_callback_t)(const sbc_frame_t *frame);



/**
 * @brief Sets up UART communication with the Pi and starts listening via DMA.
 *
 * Saves the UART handle and callback, clears internal buffers and flags,
 * resets the message parser, and starts UART receive-to-idle DMA.
 *
 * @param[in] huart    Pointer to the STM32 HAL UART handle connected to the Pi.
 * @param[in] on_frame Function called from sbc_comms_poll() for each valid frame (may be NULL).
 */
void sbc_comms_init(UART_HandleTypeDef *huart, sbc_frame_callback_t on_frame);



/**
 * @brief Processes newly received bytes and passes valid frames to the callback.
 *
 * Call this often from the main loop. If new bytes arrived from the UART
 * receive interrupt, feeds them into the parser one by one. For each valid
 * frame found, updates the last-seen time and calls the registered callback.
 */
void sbc_comms_poll(void);



/**
 * @brief Sends raw bytes to the Pi over UART DMA without blocking.
 *
 * Copies the bytes into the TX DMA buffer and starts a DMA send. Returns false
 * if the UART is not set up, inputs are invalid, len is larger than the TX
 * buffer, or another send is still running.
 *
 * @param[in] data Pointer to the bytes to send.
 * @param[in] len  Number of bytes to send (1 to ARMOD_SBC_TX_BUF_SIZE).
 * @return true  if the DMA send started.
 * @return false if inputs were invalid, TX is busy, or HAL failed to start.
 */
bool sbc_comms_send_bytes(const uint8_t *data, uint16_t len);



/**
 * @brief Packs and sends a protocol message to the Pi.
 *
 * Wraps msg_id and payload into a full protocol frame using
 * sbc_protocol_encode(), then sends it with sbc_comms_send_bytes().
 *
 * @param[in] msg_id      Message type ID.
 * @param[in] payload     Pointer to payload bytes (may be NULL if payload_len is 0).
 * @param[in] payload_len Number of payload bytes.
 * @return true  if the frame was built and started sending over DMA.
 * @return false if building the frame or starting the send failed.
 */
bool sbc_comms_send_frame(uint8_t msg_id, const void *payload, uint8_t payload_len);



/**
 * @brief Checks if the Pi link is still alive.
 *
 * @param[in] timeout_ms Max time in ms allowed since the last valid frame.
 * @return true  if at least one valid frame was received and the time since
 *               the last one is less than timeout_ms.
 * @return false if no valid frame has arrived yet or the timeout passed.
 */
bool sbc_comms_is_connected(uint32_t timeout_ms);



/**
 * @brief Gets the time of the most recent valid frame from the Pi.
 *
 * @return HAL tick time in ms of the last valid frame, or 0 if none arrived yet.
 */
uint32_t sbc_comms_last_rx_ms(void);



/**
 * @brief Gets the total number of bad frames rejected by the parser.
 *
 * @return Count of CRC or length errors seen since sbc_comms_init().
 */
uint32_t sbc_comms_crc_errors(void);

#ifdef __cplusplus
}
#endif

#endif /* SBC_COMMS_H */
