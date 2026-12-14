/*
 * uart_wrapper.h - UART receive side of the Modbus protocol layer
 */
#ifndef UART_WRAPPER_H_
#define UART_WRAPPER_H_

#include <stdint.h>
#include "modbus.h"

/******************************************************************************
* Typedefs
*******************************************************************************/
typedef struct
{
	uint16_t frame_len_u16;
	uint8_t over_length_u8;
	uint8_t data_buff[MODBUS_DATA_BUFF_SIZE];
}MODBUS_QUEUE_ST;

/******************************************************************************
* Receive queue, shared with the state machine in modbus.c
* The receive interrupt fills slot g_rx_write_u8, the state machine works on slot g_rx_read_u8
*******************************************************************************/
extern MODBUS_QUEUE_ST g_modbus_job_queue[MODBUS_JOB_QUEUE_SIZE];
extern volatile uint8_t g_rx_write_u8;      /* advanced by modbus_frame_gap_task() */
extern uint8_t g_rx_read_u8;                /* advanced by modbus.c when a job is released */
extern uint32_t g_frame_gap_ms_u32;         /* set by modbus_init() */

/******************************************************************************
* Function Prototypes
*******************************************************************************/
void modbus_frame_gap_task(void);
void modbus_data_receive(uint8_t p_receive_byte);

#endif /* UART_WRAPPER_H_ */
