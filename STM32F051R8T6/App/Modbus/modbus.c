/*
 * modbus.c - Modbus RTU slave, Protocol Layer main state machine
 *
 * One request is processed at a time: exactly one main state is active, the others
 * are idle. A received frame stays in its queue slot until the response has been
 * sent, and the response is built in that same slot.
 */
#include <string.h>
#include "modbus.h"
#include "modbus_port.h"
#include "app_io.h"

/******************************************************************************
* Macros
*******************************************************************************/
#define MODBUS_BROADCAST_ID          0U
#define MODBUS_MIN_FRAME_LEN         4U     /* slave id, function code, CRC  */
#define MODBUS_CRC_LEN               2U
#define MODBUS_FIXED_REQ_LEN         8U     /* FC01..FC06 request            */
#define MODBUS_MULTI_WR_OVERHEAD     9U     /* FC15/FC16 request without data */
#define MODBUS_WR_RESP_LEN           6U     /* write response without CRC    */
#define MODBUS_RD_RESP_HEADER_LEN    3U
#define MODBUS_EXCEPTION_LEN         3U
#define MODBUS_EXCEPTION_FLAG        0x80U

#define MODBUS_COIL_ON               0xFF00U
#define MODBUS_COIL_OFF              0x0000U
#define MODBUS_MAX_READ_BITS         2000U
#define MODBUS_MAX_READ_REGS         125U
#define MODBUS_MAX_WRITE_BITS        1968U
#define MODBUS_MAX_WRITE_REGS        123U

#define MODBUS_APP_TIMEOUT_CNT       (MODBUS_APP_TIMEOUT_MS / MODBUS_TASK_MS)
#define MODBUS_TX_TIMEOUT_CNT        (MODBUS_TX_TIMEOUT_MS / MODBUS_TASK_MS)

#define SLAVE_ID_POS                 0U
#define FUNC_CODE_POS                1U
#define START_ADDR_POS               2U
#define QUANTITY_POS                 4U     /* also the value of FC05/FC06 */
#define BYTE_COUNT_POS               6U
#define WRITE_DATA_POS               7U
#define EXCEPTION_CODE_POS           2U
#define RESP_BYTE_COUNT_POS          2U
#define RESP_DATA_POS                3U

#define GET_16BIT(buff, pos)         ((uint16_t)(((uint16_t)(buff)[(pos)] << 8) | (buff)[(pos) + 1U]))

_Static_assert((MODBUS_SLAVE_ADDRESS >= 1U) && (MODBUS_SLAVE_ADDRESS <= 247U), "slave address range");
_Static_assert((MODBUS_RD_RESP_HEADER_LEN + (2U * BOARD_NUM_OF_PWM) + MODBUS_CRC_LEN) <= MODBUS_DATA_BUFF_SIZE, "read response size");

/******************************************************************************
* Typedefs
*******************************************************************************/
typedef struct
{
	uint16_t frame_len_u16;
	uint8_t over_length_u8;
	uint8_t data_buff[MODBUS_DATA_BUFF_SIZE];
}MODBUS_QUEUE_ST;

typedef struct
{
	uint8_t function_code;
	MODBUS_MAIN_ST_EN main_state;
	FSM_CHILD_ST_EN child_state;
}MODBUS_FUNC_CODE_MAP_ST;

/******************************************************************************
* Local Functions
*******************************************************************************/
/** FRAME CHECK **/
static FSM_CHILD_ST_EN modbus_check_frame_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_check_crc_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_check_slave_id_fun(uint8_t p_main_state);
/** CHECK FUNCTION CODE **/
static FSM_CHILD_ST_EN modbus_fc_extraction_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_fc_validation_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_fc_write_check_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_fc_read_check_fun(uint8_t p_main_state);
/** FUNCTION CODE WRITE **/
static FSM_CHILD_ST_EN modbus_write_single_coil_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_write_multi_coil_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_write_single_reg_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_write_multi_reg_fun(uint8_t p_main_state);
/** FUNCTION CODE READ **/
static FSM_CHILD_ST_EN modbus_read_coil_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_read_discrete_ip_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_read_hold_reg_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_read_input_reg_fun(uint8_t p_main_state);
/** RESPONSE PACK & TRANSMIT **/
static FSM_CHILD_ST_EN modbus_wait_app_callback_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_validate_app_payload_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_pack_transmit_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_wait_tx_complete_fun(uint8_t p_main_state);
/** ERROR HANDLING **/
static FSM_CHILD_ST_EN modbus_discard_job_fun(uint8_t p_main_state);
/** Common transition rows **/
static FSM_CHILD_ST_EN modbus_next_state_pass_fun(uint8_t p_main_state);
static FSM_CHILD_ST_EN modbus_next_state_fail_fun(uint8_t p_main_state);

/******************************************************************************
* MODBUS PROTOCOL LAYER FSM TABLE
*******************************************************************************/
static const MODBUS_FSM_STR modbus_fsm_bundle[]=
{
	{{
		/*                     FRAME CHECK                  CHECK FUNCTION CODE          FUNCTION CODE WRITE           FUNCTION CODE READ            RESPONSE PACK & TRANSMIT         ERROR HANDLING */
		/* ENTRY ACTION   */ { modbus_check_frame_fun,      modbus_fc_extraction_fun,    modbus_write_single_coil_fun, modbus_read_coil_fun,         modbus_wait_app_callback_fun,     modbus_discard_job_fun     },
		/* ACTION 1       */ { modbus_check_crc_fun,        modbus_fc_validation_fun,    modbus_write_multi_coil_fun,  modbus_read_discrete_ip_fun,  modbus_validate_app_payload_fun,  NULL                       },
		/* ACTION 2       */ { modbus_check_slave_id_fun,   modbus_fc_write_check_fun,   modbus_write_single_reg_fun,  modbus_read_hold_reg_fun,     modbus_pack_transmit_fun,         NULL                       },
		/* ACTION 3       */ { NULL,                        modbus_fc_read_check_fun,    modbus_write_multi_reg_fun,   modbus_read_input_reg_fun,    modbus_wait_tx_complete_fun,      NULL                       },
		/* ACTION 4       */ { NULL,                        NULL,                        NULL,                         NULL,                         NULL,                             NULL                       },
		/* NEXT ST PASS   */ { modbus_next_state_pass_fun,  modbus_next_state_pass_fun,  modbus_next_state_pass_fun,   modbus_next_state_pass_fun,   modbus_next_state_pass_fun,       modbus_next_state_pass_fun },
		/* NEXT ST FAIL   */ { modbus_next_state_fail_fun,  modbus_next_state_fail_fun,  modbus_next_state_fail_fun,   modbus_next_state_fail_fun,   modbus_next_state_fail_fun,       NULL                       },
	}}
};

static const MODBUS_FUNC_CODE_MAP_ST modbus_func_code_map[]=
{
	{WRITE_SINGLE_COIL_FC,       MODBUS_FUNC_CODE_WRITE_MST, FSM_ENTRY_ACTION_ST     },
	{WRITE_MULTIPLE_COILS_FC,    MODBUS_FUNC_CODE_WRITE_MST, FSM_ACTION_PERFORM_1_ST },
	{WRITE_SINGLE_HOLD_REG_FC,   MODBUS_FUNC_CODE_WRITE_MST, FSM_ACTION_PERFORM_2_ST },
	{WRITE_MULTIPLE_HOLD_REG_FC, MODBUS_FUNC_CODE_WRITE_MST, FSM_ACTION_PERFORM_3_ST },
	{READ_COILS_FC,              MODBUS_FUNC_CODE_READ_MST,  FSM_ENTRY_ACTION_ST     },
	{READ_DISCRETE_IP_FC,        MODBUS_FUNC_CODE_READ_MST,  FSM_ACTION_PERFORM_1_ST },
	{READ_HOLD_REG_FC,           MODBUS_FUNC_CODE_READ_MST,  FSM_ACTION_PERFORM_2_ST },
	{READ_INPUT_REG_FC,          MODBUS_FUNC_CODE_READ_MST,  FSM_ACTION_PERFORM_3_ST },
};
#define NUM_OF_FUNC_CODE   (sizeof(modbus_func_code_map) / sizeof(modbus_func_code_map[0]))

/******************************************************************************
* Module Variable Definitions
*******************************************************************************/
static FSM_RUNTIME_ST modbus_runtime_str[MAX_MODBUS_MAIN_ST];

/* The receive interrupt fills slot l_rx_write_u8, the state machine works on slot l_rx_read_u8 */
static MODBUS_QUEUE_ST modbus_job_queue[MODBUS_JOB_QUEUE_SIZE];
static volatile uint8_t l_rx_write_u8;
static uint8_t l_rx_read_u8;
static volatile uint32_t l_last_rx_tick_u32;
static uint32_t l_frame_gap_ms_u32;

static MODBUS_QUEUE_ST *l_cur_frame;
static uint8_t l_function_code;
static const MODBUS_FUNC_CODE_MAP_ST *l_func_code_entry;
static MODBUS_EXCEPTION_EN l_exception_code;
static uint16_t l_quantity;
static uint8_t l_job_id;
static uint8_t l_app_result_ready;
static APP_IO_RESULT_ST l_app_result;

/******************************************************************************
* Initialisation and scheduler tasks
*******************************************************************************/
void modbus_init(void)
{
	uint8_t i;

	for (i = 0; i < (uint8_t)MAX_MODBUS_MAIN_ST; i++)
	{
		modbus_runtime_str[i].cur_fsm_state = FSM_IDLE_ST;
		modbus_runtime_str[i].delay_timer_u16 = 0;
	}
	modbus_runtime_str[MODBUS_FRAME_CHECK_MST].cur_fsm_state = FSM_ENTRY_ACTION_ST;

	memset(modbus_job_queue, 0, sizeof(modbus_job_queue));
	l_rx_write_u8 = 0;
	l_rx_read_u8 = 0;
	l_exception_code = MODBUS_NO_EXCEPTION;
	l_frame_gap_ms_u32 = modbus_port_get_frame_gap_ms();

	modbus_port_init();      /* last: starts reception */
}

void modbus_time_task(void)
{
	uint8_t fl_row;
	uint8_t fl_column;

	for (fl_column = 0; fl_column < (uint8_t)MAX_MODBUS_MAIN_ST; fl_column++)
	{
		for (fl_row = (uint8_t)modbus_runtime_str[fl_column].cur_fsm_state; fl_row < (uint8_t)MAX_FSM_CHILD_ST; fl_row++)
		{
			if (NULL != modbus_fsm_bundle[0].modbus_func[fl_row][fl_column])
			{
				modbus_runtime_str[fl_column].cur_fsm_state =
				            modbus_fsm_bundle[0].modbus_func[fl_row][fl_column](fl_column);
				fl_row = FSM_LAST_ROW;
			}
		}
	}
}

void modbus_data_receive(uint8_t p_receive_byte)
{
	MODBUS_QUEUE_ST *fl_slot = &modbus_job_queue[l_rx_write_u8];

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

	if ((modbus_job_queue[l_rx_write_u8].frame_len_u16 > 0U) &&
	    ((modbus_port_get_tick_ms() - l_last_rx_tick_u32) >= l_frame_gap_ms_u32))
	{
		fl_next = (uint8_t)((l_rx_write_u8 + 1U) % MODBUS_JOB_QUEUE_SIZE);
		if (fl_next != l_rx_read_u8)
		{
			l_rx_write_u8 = fl_next;
		}
		/* else queue full: the new frame is dropped and its slot is reused */
		modbus_job_queue[l_rx_write_u8].frame_len_u16 = 0;
		modbus_job_queue[l_rx_write_u8].over_length_u8 = FALSE;
	}
	modbus_port_exit_critical(fl_irq_state);
}

/******************************************************************************
* Helpers
*******************************************************************************/
static uint16_t modbus_calculate_crc16(const uint8_t *p_data, uint16_t p_len)
{
	uint16_t fl_crc = 0xFFFFU;
	uint8_t fl_bit;

	while (p_len > 0U)
	{
		fl_crc ^= *p_data;
		p_data++;
		p_len--;
		for (fl_bit = 0; fl_bit < 8U; fl_bit++)
		{
			fl_crc = ((fl_crc & 1U) != 0U) ? (uint16_t)((fl_crc >> 1) ^ 0xA001U) : (uint16_t)(fl_crc >> 1);
		}
	}
	return (fl_crc);
}

/* Appends the CRC (low byte first) and starts the transmission */
static uint8_t modbus_transmit_frame(uint16_t p_len)
{
	uint16_t fl_crc = modbus_calculate_crc16(l_cur_frame->data_buff, p_len);

	l_cur_frame->data_buff[p_len] = (uint8_t)(fl_crc & 0xFFU);
	l_cur_frame->data_buff[p_len + 1U] = (uint8_t)(fl_crc >> 8);
	return (modbus_port_transmit(l_cur_frame->data_buff, (uint16_t)(p_len + MODBUS_CRC_LEN)));
}

static uint8_t modbus_is_broadcast(void)
{
	return ((l_cur_frame->data_buff[SLAVE_ID_POS] == MODBUS_BROADCAST_ID) ? TRUE : FALSE);
}

static FSM_CHILD_ST_EN modbus_fail_with_exception(MODBUS_EXCEPTION_EN p_exception)
{
	l_exception_code = p_exception;
	return (FSM_NEXT_STATE_FAIL_ST);
}

static void modbus_activate_main_state(MODBUS_MAIN_ST_EN p_main_state, FSM_CHILD_ST_EN p_child_state)
{
	modbus_runtime_str[p_main_state].delay_timer_u16 = 0;
	modbus_runtime_str[p_main_state].cur_fsm_state = p_child_state;
}

static void modbus_release_current_job(void)
{
	l_rx_read_u8 = (uint8_t)((l_rx_read_u8 + 1U) % MODBUS_JOB_QUEUE_SIZE);
	l_exception_code = MODBUS_NO_EXCEPTION;
	l_job_id++;              /* a late answer to the old job is now ignored */
}

/******************************************************************************
* Common transition rows
*******************************************************************************/
static FSM_CHILD_ST_EN modbus_next_state_pass_fun(uint8_t p_main_state)
{
	switch ((MODBUS_MAIN_ST_EN)p_main_state)
	{
		case MODBUS_FRAME_CHECK_MST:
			modbus_activate_main_state(MODBUS_CHECK_FUNC_CODE_MST, FSM_ENTRY_ACTION_ST);
			break;
		case MODBUS_CHECK_FUNC_CODE_MST:
			modbus_activate_main_state(l_func_code_entry->main_state, l_func_code_entry->child_state);
			break;
		case MODBUS_FUNC_CODE_WRITE_MST:
		case MODBUS_FUNC_CODE_READ_MST:
			modbus_activate_main_state(MODBUS_RESP_PACK_TRANSMIT_MST, FSM_ENTRY_ACTION_ST);
			modbus_runtime_str[MODBUS_RESP_PACK_TRANSMIT_MST].delay_timer_u16 = MODBUS_APP_TIMEOUT_CNT;
			break;
		case MODBUS_RESP_PACK_TRANSMIT_MST:
			modbus_release_current_job();
			modbus_activate_main_state(MODBUS_FRAME_CHECK_MST, FSM_ENTRY_ACTION_ST);
			break;
		case MODBUS_ERROR_HANDLING_MST:
		default:
			modbus_activate_main_state(MODBUS_FRAME_CHECK_MST, FSM_ENTRY_ACTION_ST);
			break;
	}
	return (FSM_IDLE_ST);
}

static FSM_CHILD_ST_EN modbus_next_state_fail_fun(uint8_t p_main_state)
{
	(void)p_main_state;
	modbus_activate_main_state(MODBUS_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST);
	return (FSM_IDLE_ST);
}

/******************************************************************************
* FRAME CHECK (failures here are silent, as Modbus requires)
*******************************************************************************/
static FSM_CHILD_ST_EN modbus_check_frame_fun(uint8_t p_main_state)
{
	(void)p_main_state;
	if (l_rx_read_u8 == l_rx_write_u8)
	{
		return (FSM_ENTRY_ACTION_ST);
	}

	l_cur_frame = &modbus_job_queue[l_rx_read_u8];
	if ((l_cur_frame->frame_len_u16 < MODBUS_MIN_FRAME_LEN) || (l_cur_frame->over_length_u8 == TRUE))
	{
		return (FSM_NEXT_STATE_FAIL_ST);
	}
	return (FSM_ACTION_PERFORM_1_ST);
}

static FSM_CHILD_ST_EN modbus_check_crc_fun(uint8_t p_main_state)
{
	uint16_t fl_len = (uint16_t)(l_cur_frame->frame_len_u16 - MODBUS_CRC_LEN);
	uint16_t fl_crc_rec;

	(void)p_main_state;
	fl_crc_rec = (uint16_t)(l_cur_frame->data_buff[fl_len] | ((uint16_t)l_cur_frame->data_buff[fl_len + 1U] << 8));
	if (fl_crc_rec != modbus_calculate_crc16(l_cur_frame->data_buff, fl_len))
	{
		return (FSM_NEXT_STATE_FAIL_ST);
	}
	return (FSM_ACTION_PERFORM_2_ST);
}

static FSM_CHILD_ST_EN modbus_check_slave_id_fun(uint8_t p_main_state)
{
	(void)p_main_state;
	if ((l_cur_frame->data_buff[SLAVE_ID_POS] != MODBUS_SLAVE_ADDRESS) && (modbus_is_broadcast() == FALSE))
	{
		return (FSM_NEXT_STATE_FAIL_ST);
	}
	return (FSM_ACTION_PERFORM_3_ST);      /* NULL rows: falls through to NEXT STATE PASS */
}

/******************************************************************************
* CHECK FUNCTION CODE
*******************************************************************************/
static FSM_CHILD_ST_EN modbus_fc_extraction_fun(uint8_t p_main_state)
{
	(void)p_main_state;
	l_function_code = l_cur_frame->data_buff[FUNC_CODE_POS];
	return (FSM_ACTION_PERFORM_1_ST);
}

static FSM_CHILD_ST_EN modbus_fc_validation_fun(uint8_t p_main_state)
{
	uint8_t i;

	(void)p_main_state;
	for (i = 0; i < NUM_OF_FUNC_CODE; i++)
	{
		if (modbus_func_code_map[i].function_code == l_function_code)
		{
			l_func_code_entry = &modbus_func_code_map[i];
			return (FSM_ACTION_PERFORM_2_ST);
		}
	}
	return (modbus_fail_with_exception(ILLEGAL_FUNCTION_CODE));
}

static FSM_CHILD_ST_EN modbus_fc_write_check_fun(uint8_t p_main_state)
{
	(void)p_main_state;
	return ((l_func_code_entry->main_state == MODBUS_FUNC_CODE_WRITE_MST) ?
	                     FSM_NEXT_STATE_PASS_ST : FSM_ACTION_PERFORM_3_ST);
}

static FSM_CHILD_ST_EN modbus_fc_read_check_fun(uint8_t p_main_state)
{
	(void)p_main_state;
	/* A broadcast read has nobody to answer, so it is discarded */
	if ((l_func_code_entry->main_state != MODBUS_FUNC_CODE_READ_MST) || (modbus_is_broadcast() == TRUE))
	{
		return (FSM_NEXT_STATE_FAIL_ST);
	}
	return (FSM_NEXT_STATE_PASS_ST);
}

/******************************************************************************
* Application layer interface
*******************************************************************************/
static void modbus_app_callback(const APP_IO_RESULT_ST *p_result)
{
	if (p_result->job_id == l_job_id)
	{
		l_app_result = *p_result;
		l_app_result_ready = TRUE;
	}
}

static FSM_CHILD_ST_EN modbus_send_app_job(APP_IO_JOB_ST *p_job)
{
	p_job->job_id = l_job_id;
	p_job->callback = modbus_app_callback;
	l_quantity = p_job->quantity;
	l_app_result_ready = FALSE;

	if (APP_IO_JOB_ACCEPTED != app_io_job_queue(p_job))
	{
		return (modbus_fail_with_exception(SL_DEVICE_BUSY));
	}
	return (FSM_NEXT_STATE_PASS_ST);
}

/******************************************************************************
* FUNCTION CODE WRITE (one row per function code, see modbus_func_code_map)
* Check order: length / quantity / value (03), then address (02)
*******************************************************************************/
static FSM_CHILD_ST_EN modbus_write_single_coil_fun(uint8_t p_main_state)
{
	APP_IO_JOB_ST fl_job = {0};
	uint16_t fl_value = GET_16BIT(l_cur_frame->data_buff, QUANTITY_POS);

	(void)p_main_state;
	if ((l_cur_frame->frame_len_u16 != MODBUS_FIXED_REQ_LEN) ||
	    ((fl_value != MODBUS_COIL_ON) && (fl_value != MODBUS_COIL_OFF)))
	{
		return (modbus_fail_with_exception(ILLEGAL_DATA_VALUE));
	}

	fl_job.request = APP_IO_OUTPUT_CONTROL_REQ;
	fl_job.source = APP_IO_SRC_RELAY;
	fl_job.start_address = GET_16BIT(l_cur_frame->data_buff, START_ADDR_POS);
	fl_job.quantity = 1;
	if (FALSE == app_io_range_is_valid(fl_job.source, fl_job.start_address, fl_job.quantity))
	{
		return (modbus_fail_with_exception(ILLEGAL_DATA_ADDRESS));
	}
	fl_job.bit_data = (fl_value == MODBUS_COIL_ON) ? 1U : 0U;
	return (modbus_send_app_job(&fl_job));
}

static FSM_CHILD_ST_EN modbus_write_multi_coil_fun(uint8_t p_main_state)
{
	APP_IO_JOB_ST fl_job = {0};
	uint16_t fl_byte_count = l_cur_frame->data_buff[BYTE_COUNT_POS];
	uint8_t i;

	(void)p_main_state;
	fl_job.request = APP_IO_OUTPUT_CONTROL_REQ;
	fl_job.source = APP_IO_SRC_RELAY;
	fl_job.start_address = GET_16BIT(l_cur_frame->data_buff, START_ADDR_POS);
	fl_job.quantity = GET_16BIT(l_cur_frame->data_buff, QUANTITY_POS);
	if ((l_cur_frame->frame_len_u16 != (MODBUS_MULTI_WR_OVERHEAD + fl_byte_count)) ||
	    (fl_job.quantity == 0U) || (fl_job.quantity > MODBUS_MAX_WRITE_BITS) ||
	    (fl_byte_count != ((fl_job.quantity + 7U) / 8U)))
	{
		return (modbus_fail_with_exception(ILLEGAL_DATA_VALUE));
	}
	if (FALSE == app_io_range_is_valid(fl_job.source, fl_job.start_address, fl_job.quantity))
	{
		return (modbus_fail_with_exception(ILLEGAL_DATA_ADDRESS));
	}
	for (i = 0; i < fl_byte_count; i++)
	{
		fl_job.bit_data |= (uint32_t)l_cur_frame->data_buff[WRITE_DATA_POS + i] << (8U * i);
	}
	return (modbus_send_app_job(&fl_job));
}

static FSM_CHILD_ST_EN modbus_write_single_reg_fun(uint8_t p_main_state)
{
	APP_IO_JOB_ST fl_job = {0};

	(void)p_main_state;
	if (l_cur_frame->frame_len_u16 != MODBUS_FIXED_REQ_LEN)
	{
		return (modbus_fail_with_exception(ILLEGAL_DATA_VALUE));
	}

	fl_job.request = APP_IO_OUTPUT_CONTROL_REQ;
	fl_job.source = APP_IO_SRC_PWM_SETPOINT;
	fl_job.start_address = GET_16BIT(l_cur_frame->data_buff, START_ADDR_POS);
	fl_job.quantity = 1;
	if (FALSE == app_io_range_is_valid(fl_job.source, fl_job.start_address, fl_job.quantity))
	{
		return (modbus_fail_with_exception(ILLEGAL_DATA_ADDRESS));
	}
	fl_job.reg_data[0] = GET_16BIT(l_cur_frame->data_buff, QUANTITY_POS);
	return (modbus_send_app_job(&fl_job));
}

static FSM_CHILD_ST_EN modbus_write_multi_reg_fun(uint8_t p_main_state)
{
	APP_IO_JOB_ST fl_job = {0};
	uint16_t fl_byte_count = l_cur_frame->data_buff[BYTE_COUNT_POS];
	uint8_t i;

	(void)p_main_state;
	fl_job.request = APP_IO_OUTPUT_CONTROL_REQ;
	fl_job.source = APP_IO_SRC_PWM_SETPOINT;
	fl_job.start_address = GET_16BIT(l_cur_frame->data_buff, START_ADDR_POS);
	fl_job.quantity = GET_16BIT(l_cur_frame->data_buff, QUANTITY_POS);
	if ((l_cur_frame->frame_len_u16 != (MODBUS_MULTI_WR_OVERHEAD + fl_byte_count)) ||
	    (fl_job.quantity == 0U) || (fl_job.quantity > MODBUS_MAX_WRITE_REGS) ||
	    (fl_byte_count != (fl_job.quantity * 2U)))
	{
		return (modbus_fail_with_exception(ILLEGAL_DATA_VALUE));
	}
	if (FALSE == app_io_range_is_valid(fl_job.source, fl_job.start_address, fl_job.quantity))
	{
		return (modbus_fail_with_exception(ILLEGAL_DATA_ADDRESS));
	}
	for (i = 0; i < fl_job.quantity; i++)
	{
		fl_job.reg_data[i] = GET_16BIT(l_cur_frame->data_buff, WRITE_DATA_POS + (2U * i));
	}
	return (modbus_send_app_job(&fl_job));
}

/******************************************************************************
* FUNCTION CODE READ (one row per function code, see modbus_func_code_map)
*******************************************************************************/
static FSM_CHILD_ST_EN modbus_read_request(APP_IO_SOURCE_EN p_source, uint16_t p_max_quantity)
{
	APP_IO_JOB_ST fl_job = {0};

	fl_job.request = APP_IO_INPUT_READ_REQ;
	fl_job.source = p_source;
	fl_job.start_address = GET_16BIT(l_cur_frame->data_buff, START_ADDR_POS);
	fl_job.quantity = GET_16BIT(l_cur_frame->data_buff, QUANTITY_POS);
	if ((l_cur_frame->frame_len_u16 != MODBUS_FIXED_REQ_LEN) ||
	    (fl_job.quantity == 0U) || (fl_job.quantity > p_max_quantity))
	{
		return (modbus_fail_with_exception(ILLEGAL_DATA_VALUE));
	}
	if (FALSE == app_io_range_is_valid(fl_job.source, fl_job.start_address, fl_job.quantity))
	{
		return (modbus_fail_with_exception(ILLEGAL_DATA_ADDRESS));
	}
	return (modbus_send_app_job(&fl_job));
}

static FSM_CHILD_ST_EN modbus_read_coil_fun(uint8_t p_main_state)
{
	(void)p_main_state;
	return (modbus_read_request(APP_IO_SRC_RELAY, MODBUS_MAX_READ_BITS));
}

static FSM_CHILD_ST_EN modbus_read_discrete_ip_fun(uint8_t p_main_state)
{
	(void)p_main_state;
	return (modbus_read_request(APP_IO_SRC_INPUT, MODBUS_MAX_READ_BITS));
}

static FSM_CHILD_ST_EN modbus_read_hold_reg_fun(uint8_t p_main_state)
{
	(void)p_main_state;
	return (modbus_read_request(APP_IO_SRC_PWM_SETPOINT, MODBUS_MAX_READ_REGS));
}

static FSM_CHILD_ST_EN modbus_read_input_reg_fun(uint8_t p_main_state)
{
	(void)p_main_state;
	return (modbus_read_request(APP_IO_SRC_PWM_STATUS, MODBUS_MAX_READ_REGS));
}

/******************************************************************************
* RESPONSE PACK & TRANSMIT
*******************************************************************************/
static FSM_CHILD_ST_EN modbus_wait_app_callback_fun(uint8_t p_main_state)
{
	if (l_app_result_ready == TRUE)
	{
		return (FSM_ACTION_PERFORM_1_ST);
	}
	if (modbus_runtime_str[p_main_state].delay_timer_u16 == 0U)
	{
		return (modbus_fail_with_exception(SL_DEVICE_FAILURE));
	}
	modbus_runtime_str[p_main_state].delay_timer_u16--;
	return (FSM_ENTRY_ACTION_ST);
}

static FSM_CHILD_ST_EN modbus_validate_app_payload_fun(uint8_t p_main_state)
{
	(void)p_main_state;
	switch (l_app_result.status)
	{
		case APP_IO_STATUS_OK:
			break;
		case APP_IO_STATUS_ILLEGAL_ADDRESS:
			return (modbus_fail_with_exception(ILLEGAL_DATA_ADDRESS));
		case APP_IO_STATUS_ILLEGAL_VALUE:
			return (modbus_fail_with_exception(ILLEGAL_DATA_VALUE));
		case APP_IO_STATUS_FAILURE:
		default:
			return (modbus_fail_with_exception(SL_DEVICE_FAILURE));
	}
	/* A broadcast write is executed but never answered */
	return ((modbus_is_broadcast() == TRUE) ? FSM_NEXT_STATE_PASS_ST : FSM_ACTION_PERFORM_2_ST);
}

static FSM_CHILD_ST_EN modbus_pack_transmit_fun(uint8_t p_main_state)
{
	uint8_t *fl_buff = l_cur_frame->data_buff;
	uint16_t fl_len;
	uint8_t fl_byte_count;
	uint8_t i;

	switch (l_function_code)
	{
		case READ_COILS_FC:
		case READ_DISCRETE_IP_FC:
			fl_byte_count = (uint8_t)((l_quantity + 7U) / 8U);
			for (i = 0; i < fl_byte_count; i++)
			{
				fl_buff[RESP_DATA_POS + i] = (uint8_t)(l_app_result.bit_data >> (8U * i));
			}
			fl_buff[RESP_BYTE_COUNT_POS] = fl_byte_count;
			fl_len = (uint16_t)(MODBUS_RD_RESP_HEADER_LEN + fl_byte_count);
			break;
		case READ_HOLD_REG_FC:
		case READ_INPUT_REG_FC:
			fl_byte_count = (uint8_t)(l_quantity * 2U);
			for (i = 0; i < l_quantity; i++)
			{
				fl_buff[RESP_DATA_POS + (2U * i)] = (uint8_t)(l_app_result.reg_data[i] >> 8);
				fl_buff[RESP_DATA_POS + (2U * i) + 1U] = (uint8_t)(l_app_result.reg_data[i] & 0xFFU);
			}
			fl_buff[RESP_BYTE_COUNT_POS] = fl_byte_count;
			fl_len = (uint16_t)(MODBUS_RD_RESP_HEADER_LEN + fl_byte_count);
			break;
		default:
			/* Every write response repeats the first 6 request bytes, already in the buffer */
			fl_len = MODBUS_WR_RESP_LEN;
			break;
	}

	if (modbus_transmit_frame(fl_len) == FALSE)
	{
		return (FSM_NEXT_STATE_FAIL_ST);
	}
	modbus_runtime_str[p_main_state].delay_timer_u16 = MODBUS_TX_TIMEOUT_CNT;
	return (FSM_ACTION_PERFORM_3_ST);
}

static FSM_CHILD_ST_EN modbus_wait_tx_complete_fun(uint8_t p_main_state)
{
	if (modbus_port_tx_is_busy() == FALSE)
	{
		return (FSM_NEXT_STATE_PASS_ST);
	}
	if (modbus_runtime_str[p_main_state].delay_timer_u16 == 0U)
	{
		modbus_port_tx_abort();
		return (FSM_NEXT_STATE_FAIL_ST);
	}
	modbus_runtime_str[p_main_state].delay_timer_u16--;
	return (FSM_ACTION_PERFORM_3_ST);
}

/******************************************************************************
* ERROR HANDLING
*******************************************************************************/
/* Sends the exception response if one is due, waits until it has left, then discards the job */
static FSM_CHILD_ST_EN modbus_discard_job_fun(uint8_t p_main_state)
{
	if ((l_exception_code != MODBUS_NO_EXCEPTION) && (modbus_is_broadcast() == FALSE))
	{
		l_cur_frame->data_buff[FUNC_CODE_POS] |= MODBUS_EXCEPTION_FLAG;
		l_cur_frame->data_buff[EXCEPTION_CODE_POS] = (uint8_t)l_exception_code;
		l_exception_code = MODBUS_NO_EXCEPTION;
		if (modbus_transmit_frame(MODBUS_EXCEPTION_LEN) == TRUE)
		{
			modbus_runtime_str[p_main_state].delay_timer_u16 = MODBUS_TX_TIMEOUT_CNT;
			return (FSM_ENTRY_ACTION_ST);
		}
	}
	else if (modbus_port_tx_is_busy() == TRUE)
	{
		if (modbus_runtime_str[p_main_state].delay_timer_u16 > 0U)
		{
			modbus_runtime_str[p_main_state].delay_timer_u16--;
			return (FSM_ENTRY_ACTION_ST);
		}
		modbus_port_tx_abort();
	}
	modbus_release_current_job();
	return (FSM_NEXT_STATE_PASS_ST);
}
