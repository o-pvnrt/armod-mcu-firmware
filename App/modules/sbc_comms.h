/**
 * @file sbc_comms.h
 * @brief UART DMA communication between the MCU and the SBC.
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
 * @brief Callback function called whenever a valid message frame arrives from the SBC.
 *
 * @param[in] frame Pointer to the received message frame.
 */
typedef void (*sbc_frame_cb_t)(const sbc_frame_t *frame);



/**
 * @brief Sets up UART communication with the SBC and starts listening via DMA.
 *
 * Saves the UART handle and callback, clears internal buffers and flags,
 * resets the frame parser, and starts UART receive-to-idle DMA.
 *
 * @param[in] huart Pointer to the STM32 HAL UART handle connected to the SBC.
 * @param[in] rx_cb Function called from sbc_comms_poll() for each valid frame
 *                  (can be NULL).
 */
void sbc_comms_init(UART_HandleTypeDef *huart, sbc_frame_cb_t rx_cb);



/**
 * @brief Reads received bytes from the interrupt buffer and handles complete frames.
 *
 * Call this often from the main loop. If new bytes arrived from the RX interrupt,
 * feeds them into the parser one by one. For each valid frame found, updates the
 * last-seen timestamp and calls the frame callback.
 */
void sbc_comms_poll(void);



/**
 * @brief Sends raw bytes to the SBC over UART DMA without blocking.
 *
 * Copies @p data into the TX DMA buffer and starts a DMA send. Fails if the
 * UART is not set up, inputs are invalid, @p len is larger than the TX buffer,
 * or another send is still running.
 *
 * @param[in] data Pointer to the bytes to send.
 * @param[in] len  Number of bytes to send (1 to ARMOD_SBC_TX_BUF_SIZE).
 * @return true  if the DMA send started.
 * @return false if inputs were invalid, TX is busy, or HAL failed to start.
 */
bool sbc_comms_send(const uint8_t *data, uint16_t len);



/**
 * @brief Packs and sends a protocol frame to the SBC.
 *
 * Uses sbc_protocol_encode() to wrap @p msg_id and @p payload into a full frame,
 * then sends it with sbc_comms_send().
 *
 * @param[in] msg_id  Message type ID.
 * @param[in] payload Pointer to the payload bytes (can be NULL if @p len is 0).
 * @param[in] len     Number of payload bytes.
 * @return true  if the frame was built and started sending over DMA.
 * @return false if building the frame or starting the send failed.
 */
bool sbc_comms_send_frame(uint8_t msg_id, const void *payload, uint8_t len);



/**
 * @brief Checks if the SBC link is still alive.
 *
 * @param[in] timeout_ms Max time in ms allowed since the last valid frame.
 * @return true  if at least one valid frame was received and the time since
 *               the last one is less than @p timeout_ms.
 * @return false if no valid frame has arrived yet or the timeout passed.
 */
bool sbc_comms_is_connected(uint32_t timeout_ms);



/**
 * @brief Gets the time of the most recent valid frame from the SBC.
 *
 * @return HAL tick time in ms (`HAL_GetTick()`) of the last valid frame,
 *         or 0 if no frame has been received yet.
 */
uint32_t sbc_comms_last_rx_ms(void);



/**
 * @brief Gets the total number of bad frames rejected by the RX parser.
 *
 * @return Count of CRC or length errors seen since sbc_comms_init().
 */
uint32_t sbc_comms_crc_errors(void);

#ifdef __cplusplus
}
#endif

#endif /* SBC_COMMS_H */
