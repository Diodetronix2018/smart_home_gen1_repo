/*
 * modbus.h - Modbus RTU slave, Protocol Layer main state machine
 */
#ifndef MODBUS_H_
#define MODBUS_H_

#include "fsm_def.h"

/******************************************************************************
* Configuration Constants
*******************************************************************************/
#define MODBUS_SLAVE_ADDRESS        1U      /* 1..247 */
/* Baud rate and parity come from the USART1 settings in CubeMX (9600 baud or faster) */

#define MODBUS_TASK_MS              2U

#define MODBUS_APP_TIMEOUT_MS       200U
#define MODBUS_TX_TIMEOUT_MS        300U    /* a full 256 byte frame takes 267 ms at 9600 */

#define MODBUS_JOB_QUEUE_SIZE       3U      /* one slot is always reserved for reception */
#define MODBUS_DATA_BUFF_SIZE       256U    /* largest Modbus RTU frame */

/******************************************************************************
* Typedefs
*******************************************************************************/
typedef enum
{
	MODBUS_FRAME_CHECK_MST,
	MODBUS_CHECK_FUNC_CODE_MST,
	MODBUS_FUNC_CODE_WRITE_MST,
	MODBUS_FUNC_CODE_READ_MST,
	MODBUS_RESP_PACK_TRANSMIT_MST,
	MODBUS_ERROR_HANDLING_MST,
	MAX_MODBUS_MAIN_ST
}MODBUS_MAIN_ST_EN;

typedef enum
{
	READ_COILS_FC              = 0x01,
	READ_DISCRETE_IP_FC        = 0x02,
	READ_HOLD_REG_FC           = 0x03,
	READ_INPUT_REG_FC          = 0x04,
	WRITE_SINGLE_COIL_FC       = 0x05,
	WRITE_SINGLE_HOLD_REG_FC   = 0x06,
	WRITE_MULTIPLE_COILS_FC    = 0x0F,
	WRITE_MULTIPLE_HOLD_REG_FC = 0x10,
}MODBUS_FUNC_CODE_EN;

typedef enum
{
	MODBUS_NO_EXCEPTION    = 0x00,
	ILLEGAL_FUNCTION_CODE  = 0x01,
	ILLEGAL_DATA_ADDRESS   = 0x02,
	ILLEGAL_DATA_VALUE     = 0x03,
	SL_DEVICE_FAILURE      = 0x04,
	SL_DEVICE_BUSY         = 0x06,
}MODBUS_EXCEPTION_EN;

typedef struct
{
	FSM_ACTION_FUN modbus_func[MAX_FSM_CHILD_ST][MAX_MODBUS_MAIN_ST];
}MODBUS_FSM_STR;

/******************************************************************************
* Function Prototypes
*******************************************************************************/
void modbus_init(void);
void modbus_time_task(void);
void modbus_frame_gap_task(void);
void modbus_data_receive(uint8_t p_receive_byte);

#endif /* MODBUS_H_ */
