/*
 * uart_wrapper.c - UART receive side of the Modbus protocol layer
 *
 * Collects the received bytes into frames and queues them for the state machine in modbus.c.
 */
#include "fsm_def.h"
#include "modbus_port.h"
#include "uart_wrapper.h"

/******************************************************************************
* Variable Definitions
*******************************************************************************/
MODBUS_QUEUE_ST g_modbus_job_queue[MODBUS_JOB_QUEUE_SIZE];
volatile uint8_t g_rx_write_u8;
uint8_t g_rx_read_u8;
uint32_t g_frame_gap_ms_u32;

static volatile uint32_t l_last_rx_tick_u32;

/******************************************************************************
* Functions
*******************************************************************************/
/* Called from the receive interrupt for every byte */
void modbus_data_receive(uint8_t p_receive_byte)
{
	MODBUS_QUEUE_ST *fl_slot = &g_modbus_job_queue[g_rx_write_u8];

	if (fl_slot->frame_len_u16 < MODBUS_DATA_BUFF_SIZE)
	{
		fl_slot->data_buff[fl_slot->frame_len_u16] = p_receive_byte;
		fl_slot->frame_len_u16++;
	}
	else
	{
		fl_slot->over_length_u8 = TRUE;
	}
	l_last_rx_tick_u32 = modbus_port_get_tick_ms();
}

/* Closes the frame after the silent interval and gives the interrupt a new slot */
void modbus_frame_gap_task(void)
{
	uint8_t fl_next;
	uint32_t fl_irq_state = modbus_port_enter_critical();

	if ((g_modbus_job_queue[g_rx_write_u8].frame_len_u16 > 0U) &&
	    ((modbus_port_get_tick_ms() - l_last_rx_tick_u32) >= g_frame_gap_ms_u32))
	{
		fl_next = (uint8_t)((g_rx_write_u8 + 1U) % MODBUS_JOB_QUEUE_SIZE);
		if (fl_next != g_rx_read_u8)
		{
			g_rx_write_u8 = fl_next;
		}
		/* else queue full: the new frame is dropped and its slot is reused */
		g_modbus_job_queue[g_rx_write_u8].frame_len_u16 = 0;
		g_modbus_job_queue[g_rx_write_u8].over_length_u8 = FALSE;
	}
	modbus_port_exit_critical(fl_irq_state);
}
