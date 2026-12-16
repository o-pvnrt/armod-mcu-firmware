/**
 * @file app_main.h
 * @brief Main startup and loop entry points for the ARMOD firmware.
 */

#ifndef APP_MAIN_H
#define APP_MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Sets up the application on boot.
 *
 * Turns off the status LED, resets link and fault state, and starts UART
 * communication with the Raspberry Pi. Call this once before the main loop.
 */
void app_init(void);



/**
 * @brief Runs one pass of the main application loop.
 *
 * Checks for new messages from the Pi, watches for link timeouts, and blinks
 * the status LED to show whether the Pi is connected. Call this repeatedly
 * inside the main while(1) loop.
 */
void app_loop(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MAIN_H */
