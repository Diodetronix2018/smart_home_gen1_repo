/*
 * board_io.h - relay, digital input and PWM hardware access
 */
#ifndef BOARD_IO_H_
#define BOARD_IO_H_

#include <stdint.h>

/* Must match the number of entries in the board_pins.h maps (checked at compile time) */
#define BOARD_NUM_OF_RELAY     3U
#define BOARD_NUM_OF_INPUT     7U
#define BOARD_NUM_OF_PWM       4U

#define BOARD_PWM_DUTY_MAX     100U   /* percent */

void board_io_init(void);
void board_relay_set(uint8_t p_channel);
void board_relay_clear(uint8_t p_channel);
uint8_t board_relay_read(uint8_t p_channel);
uint8_t board_input_read(uint8_t p_channel);
void board_pwm_set(uint8_t p_channel, uint16_t p_duty);
uint16_t board_pwm_read(uint8_t p_channel);

#endif /* BOARD_IO_H_ */
