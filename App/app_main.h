/**
 * @file app_main.h
 * @brief Main entry points for the ARMOD application.
 */

#ifndef APP_MAIN_H
#define APP_MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Sets up the application on startup.
 *
 * Turns off the status LED, resets link and fault state, and starts
 * UART communication with the SBC. Call this once before the main loop.
 */
void app_init(void);



/**
 * @brief Runs one cycle of the main application loop.
 *
 * Checks for new messages from the SBC, watches for link timeouts,
 * and blinks the status LED to show connection state. Call this
 * repeatedly in the main while(1) loop.
 */
void app_loop(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MAIN_H */
