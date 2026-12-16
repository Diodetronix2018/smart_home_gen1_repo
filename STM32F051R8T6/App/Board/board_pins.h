/*
 * board_pins.h
 *
 * Pin assignment for Modbus, relays, digital inputs and PWM outputs.
 * Check every pin against the schematic before connecting loads.
 * Already used elsewhere: PA9/PA10 (USART1, Modbus), PA13/PA14 (SWD).
 */
#ifndef BOARD_PINS_H_
#define BOARD_PINS_H_

#include "stm32f0xx_hal.h"

/* Modbus uses USART1 (PA9 = TX, PA10 = RX), configured in CubeMX.
   RS485 transceiver with a DE/RE pin: set BOARD_MODBUS_DIR_USED to 1 and enter the pin.
   USB-TTL adapter, or RS485 module with automatic direction: leave it at 0. */
#define BOARD_MODBUS_DIR_USED      0
#define BOARD_MODBUS_DIR_PORT      GPIOA
#define BOARD_MODBUS_DIR_PIN       GPIO_PIN_1      /* high = transmit */

/* Relay outputs, high = ON. Coil address 0 is the first entry. */
#define BOARD_RELAY_PIN_MAP \
{ \
	{GPIOC, GPIO_PIN_12}, /* relay 1, coil 0 */ \
	{GPIOC, GPIO_PIN_11}, /* relay 2, coil 1 */ \
	{GPIOC, GPIO_PIN_4},  /* relay 3, coil 2 */ \
}

/* Digital inputs, high = 1. Discrete input address 0 is the first entry. */
#define BOARD_INPUT_PULL           GPIO_PULLDOWN
#define BOARD_INPUT_PIN_MAP \
{ \
	{GPIOB, GPIO_PIN_9},  /* switch 1, discrete input 0 */ \
	{GPIOB, GPIO_PIN_7},  /* switch 2, discrete input 1 */ \
	{GPIOB, GPIO_PIN_6},  /* switch 3, discrete input 2 */ \
	{GPIOB, GPIO_PIN_5},  /* switch 4, discrete input 3 */ \
	{GPIOB, GPIO_PIN_4},  /* switch 5, discrete input 4 */ \
	{GPIOB, GPIO_PIN_3},  /* switch 6, discrete input 5 */ \
	{GPIOA, GPIO_PIN_15}, /* switch 7, discrete input 6 */ \
}

/* Dimming outputs: TIM3 CH1..CH4. Register address 0 is CH1. */
#define BOARD_PWM_PIN_MAP \
{ \
	{GPIOA, GPIO_PIN_6}, /* PWM Fan 1, TIM3 CH1, register 0 */ \
	{GPIOA, GPIO_PIN_7}, /* PWM Fan 2, TIM3 CH2, register 1 */ \
	{GPIOB, GPIO_PIN_0}, /* TIM3 CH3, register 2 */ \
	{GPIOB, GPIO_PIN_1}, /* TIM3 CH4, register 3 */ \
}

#endif /* BOARD_PINS_H_ */
