/*
 * modbus_port.h - UART / RS485 access for the Modbus protocol layer (USART1)
 */
#ifndef MODBUS_PORT_H_
#define MODBUS_PORT_H_

#include <stdint.h>

void modbus_port_init(void);
uint8_t modbus_port_transmit(const uint8_t *p_data, uint16_t p_len);   /* TRUE if started */
uint8_t modbus_port_tx_is_busy(void);
void modbus_port_tx_abort(void);
uint32_t modbus_port_get_tick_ms(void);
uint32_t modbus_port_get_frame_gap_ms(void);
uint32_t modbus_port_enter_critical(void);
void modbus_port_exit_critical(uint32_t p_irq_state);

#endif /* MODBUS_PORT_H_ */
