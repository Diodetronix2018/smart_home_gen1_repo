/*
 * modbus_port.c - UART / RS485 access for the Modbus protocol layer (USART1)
 *
 * USART1 itself (pins, baud rate, interrupt) is configured by CubeMX in
 * MX_USART1_UART_Init(), which must run before modbus_init().
 */
#include "main.h"
#include "board_pins.h"
#include "fsm_def.h"
#include "modbus_port.h"
#include "uart_wrapper.h"

/* Silence that ends a frame: 3.5 characters of 11 bits, or 1.75 ms above 19200 baud */
#define FRAME_GAP_BIT_MS           38500U     /* 3.5 * 11 bits * 1000 ms */
#define FRAME_GAP_FAST_BAUD        19200U
#define FRAME_GAP_FAST_MS          3U         /* 1.75 ms rounded up, plus 1 tick */

extern UART_HandleTypeDef huart1;

static uint8_t l_rx_byte;
static volatile uint8_t l_tx_busy;

static void modbus_port_set_direction(GPIO_PinState p_level)
{
#if (BOARD_MODBUS_DIR_USED == 1)
	HAL_GPIO_WritePin(BOARD_MODBUS_DIR_PORT, BOARD_MODBUS_DIR_PIN, p_level);
#else
	(void)p_level;
#endif
}

static void modbus_port_set_receive(void)
{
	modbus_port_set_direction(GPIO_PIN_RESET);
	l_tx_busy = FALSE;
}

void modbus_port_init(void)
{
#if (BOARD_MODBUS_DIR_USED == 1)
	GPIO_InitTypeDef fl_gpio = {0};

	modbus_port_set_receive();
	fl_gpio.Pin = BOARD_MODBUS_DIR_PIN;
	fl_gpio.Mode = GPIO_MODE_OUTPUT_PP;
	fl_gpio.Pull = GPIO_NOPULL;
	fl_gpio.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(BOARD_MODBUS_DIR_PORT, &fl_gpio);
#else
	modbus_port_set_receive();
#endif

	(void)HAL_UART_Receive_IT(&huart1, &l_rx_byte, 1);
}

uint8_t modbus_port_transmit(const uint8_t *p_data, uint16_t p_len)
{
	if (l_tx_busy == TRUE)
	{
		return (FALSE);
	}
	l_tx_busy = TRUE;
	modbus_port_set_direction(GPIO_PIN_SET);
	if (HAL_UART_Transmit_IT(&huart1, p_data, p_len) != HAL_OK)
	{
		modbus_port_set_receive();
		return (FALSE);
	}
	return (TRUE);
}

uint8_t modbus_port_tx_is_busy(void)
{
	return (l_tx_busy);
}

void modbus_port_tx_abort(void)
{
	(void)HAL_UART_AbortTransmit(&huart1);
	modbus_port_set_receive();
}

uint32_t modbus_port_get_tick_ms(void)
{
	return (HAL_GetTick());
}

/* One extra tick is added because the first tick may already be partly over */
uint32_t modbus_port_get_frame_gap_ms(void)
{
	uint32_t fl_baud = huart1.Init.BaudRate;

	if (fl_baud > FRAME_GAP_FAST_BAUD)
	{
		return (FRAME_GAP_FAST_MS);
	}
	return (((FRAME_GAP_BIT_MS + fl_baud - 1U) / fl_baud) + 1U);
}

uint32_t modbus_port_enter_critical(void)
{
	uint32_t fl_irq_state = __get_PRIMASK();

	__disable_irq();
	return (fl_irq_state);
}

void modbus_port_exit_critical(uint32_t p_irq_state)
{
	__set_PRIMASK(p_irq_state);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART1)
	{
		/* Bytes seen while transmitting are our own echo. They must be ignored: the echo
		   of a single write response is itself a valid write request. */
		if (l_tx_busy == FALSE)
		{
			modbus_data_receive(l_rx_byte);
		}
		(void)HAL_UART_Receive_IT(&huart1, &l_rx_byte, 1);
	}
}

/* Called after the last stop bit, so the bus can be released here */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART1)
	{
		modbus_port_set_receive();
	}
}

/* HAL stops reception on an overrun. Restart it; the damaged frame fails its CRC check. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == USART1)
	{
		(void)HAL_UART_Receive_IT(&huart1, &l_rx_byte, 1);   /* HAL_BUSY if still running */
	}
}
