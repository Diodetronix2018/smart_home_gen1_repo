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
static rtn_main_and_sub_ST modbus_check_frame_fun(void);
static rtn_main_and_sub_ST modbus_check_crc_fun(void);
static rtn_main_and_sub_ST modbus_check_slave_id_fun(void);
/** CHECK FUNCTION CODE **/
static rtn_main_and_sub_ST modbus_fc_extraction_fun(void);
static rtn_main_and_sub_ST modbus_fc_validation_fun(void);
static rtn_main_and_sub_ST modbus_fc_write_check_fun(void);
static rtn_main_and_sub_ST modbus_fc_read_check_fun(void);
/** FUNCTION CODE WRITE **/
static rtn_main_and_sub_ST modbus_write_single_coil_fun(void);
static rtn_main_and_sub_ST modbus_write_multi_coil_fun(void);
static rtn_main_and_sub_ST modbus_write_single_reg_fun(void);
static rtn_main_and_sub_ST modbus_write_multi_reg_fun(void);
/** FUNCTION CODE READ **/
static rtn_main_and_sub_ST modbus_read_coil_fun(void);
static rtn_main_and_sub_ST modbus_read_discrete_ip_fun(void);
static rtn_main_and_sub_ST modbus_read_hold_reg_fun(void);
static rtn_main_and_sub_ST modbus_read_input_reg_fun(void);
/** RESPONSE PACK & TRANSMIT **/
static rtn_main_and_sub_ST modbus_wait_app_callback_fun(void);
static rtn_main_and_sub_ST modbus_validate_app_payload_fun(void);
static rtn_main_and_sub_ST modbus_pack_transmit_fun(void);
static rtn_main_and_sub_ST modbus_wait_tx_complete_fun(void);
/** ERROR HANDLING **/
static rtn_main_and_sub_ST modbus_discard_job_fun(void);

/******************************************************************************
* MODBUS PROTOCOL LAYER FSM TABLE
*******************************************************************************/
static const MODBUS_FSM_STR modbus_fsm_bundle[]=
{
	{{
		/*                       FRAME CHECK                    CHECK FUNCTION CODE            FUNCTION CODE WRITE            FUNCTION CODE READ             RESPONSE PACK & TRANSMIT          ERROR HANDLING */
		/* ENTRY ACTION      */ { modbus_check_frame_fun,        modbus_fc_extraction_fun,      modbus_write_single_coil_fun,  modbus_read_coil_fun,          modbus_wait_app_callback_fun,     modbus_discard_job_fun       },
		/* ACTION 1          */ { modbus_check_crc_fun,          modbus_fc_validation_fun,      modbus_write_multi_coil_fun,   modbus_read_discrete_ip_fun,   modbus_validate_app_payload_fun,  NULL                         },
		/* ACTION 2          */ { modbus_check_slave_id_fun,     modbus_fc_write_check_fun,     modbus_write_single_reg_fun,   modbus_read_hold_reg_fun,      modbus_pack_transmit_fun,         NULL                         },
		/* ACTION 3          */ { NULL,                          modbus_fc_read_check_fun,      modbus_write_multi_reg_fun,    modbus_read_input_reg_fun,     modbus_wait_tx_complete_fun,      NULL                         },
		/* ACTION 4          */ { NULL,                          NULL,                          NULL,                          NULL,                          NULL,                             NULL                         },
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
static rtn_main_and_sub_ST l_fsm_cur_states;    /* main and sub state to run */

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
		modbus_runtime_str[i].delay_timer_u16 = 0;
	}

	memset(modbus_job_queue, 0, sizeof(modbus_job_queue));
	l_fsm_cur_states = FSM_PACK_ST(MODBUS_FRAME_CHECK_MST, FSM_ENTRY_ACTION_ST);
	l_rx_write_u8 = 0;
	l_rx_read_u8 = 0;
	l_exception_code = MODBUS_NO_EXCEPTION;
	l_frame_gap_ms_u32 = modbus_port_get_frame_gap_ms();

	modbus_port_init();      /* last: starts reception */
}

void modbus_time_task(void)
{
	l_fsm_cur_states = modbus_fsm_bundle[0].modbus_func[FSM_GET_SUB_ST(l_fsm_cur_states)][FSM_GET_MAIN_ST(l_fsm_cur_states)]();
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

static rtn_main_and_sub_ST modbus_fail_with_exception(MODBUS_EXCEPTION_EN p_exception)
{
	l_exception_code = p_exception;
	return (FSM_PACK_ST(MODBUS_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST));
}

static void modbus_release_current_job(void)
{
	l_rx_read_u8 = (uint8_t)((l_rx_read_u8 + 1U) % MODBUS_JOB_QUEUE_SIZE);
	l_exception_code = MODBUS_NO_EXCEPTION;
	l_job_id++;              /* a late answer to the old job is now ignored */
}

/******************************************************************************
* FRAME CHECK (failures here are silent, as Modbus requires)
*******************************************************************************/
static rtn_main_and_sub_ST modbus_check_frame_fun(void)
{
	if (l_rx_read_u8 == l_rx_write_u8)
	{
		return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ENTRY_ACTION_ST));
	}

	l_cur_frame = &modbus_job_queue[l_rx_read_u8];
	if ((l_cur_frame->frame_len_u16 < MODBUS_MIN_FRAME_LEN) || (l_cur_frame->over_length_u8 == TRUE))
	{
		return (FSM_PACK_ST(MODBUS_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST));
	}
	return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_1_ST));
}

static rtn_main_and_sub_ST modbus_check_crc_fun(void)
{
	uint16_t fl_len = (uint16_t)(l_cur_frame->frame_len_u16 - MODBUS_CRC_LEN);
	uint16_t fl_crc_rec;

	fl_crc_rec = (uint16_t)(l_cur_frame->data_buff[fl_len] | ((uint16_t)l_cur_frame->data_buff[fl_len + 1U] << 8));
	if (fl_crc_rec != modbus_calculate_crc16(l_cur_frame->data_buff, fl_len))
	{
		return (FSM_PACK_ST(MODBUS_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST));
	}
	return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_2_ST));
}

static rtn_main_and_sub_ST modbus_check_slave_id_fun(void)
{
	if ((l_cur_frame->data_buff[SLAVE_ID_POS] != MODBUS_SLAVE_ADDRESS) && (modbus_is_broadcast() == FALSE))
	{
		return (FSM_PACK_ST(MODBUS_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST));
	}
    
	return (FSM_PACK_ST(MODBUS_CHECK_FUNC_CODE_MST,FSM_ENTRY_ACTION_ST));

}

/******************************************************************************
* CHECK FUNCTION CODE
*******************************************************************************/
static rtn_main_and_sub_ST modbus_fc_extraction_fun(void)
{
	l_function_code = l_cur_frame->data_buff[FUNC_CODE_POS];
	return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_1_ST));
}

static rtn_main_and_sub_ST modbus_fc_validation_fun(void)
{
	uint8_t i;

	for (i = 0; i < NUM_OF_FUNC_CODE; i++)
	{
		if (modbus_func_code_map[i].function_code == l_function_code)
		{
			l_func_code_entry = &modbus_func_code_map[i];
			return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_2_ST));
		}
	}
	return (modbus_fail_with_exception(ILLEGAL_FUNCTION_CODE));
}

static rtn_main_and_sub_ST modbus_fc_write_check_fun(void)
{
	if (l_func_code_entry->main_state == MODBUS_FUNC_CODE_WRITE_MST)
	{
		return (FSM_PACK_ST(MODBUS_FUNC_CODE_WRITE_MST, l_func_code_entry->child_state));
	}
	return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_3_ST));
}

static rtn_main_and_sub_ST modbus_fc_read_check_fun(void)
{
	/* A broadcast read has nobody to answer, so it is discarded */
	if ((l_func_code_entry->main_state != MODBUS_FUNC_CODE_READ_MST) || (modbus_is_broadcast() == TRUE))
	{
		return (FSM_PACK_ST(MODBUS_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST));
	}
	return (FSM_PACK_ST(MODBUS_FUNC_CODE_READ_MST, l_func_code_entry->child_state));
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

static rtn_main_and_sub_ST modbus_send_app_job(APP_IO_JOB_ST *p_job)
{
	p_job->job_id = l_job_id;
	p_job->callback = modbus_app_callback;
	l_quantity = p_job->quantity;
	l_app_result_ready = FALSE;

	if (APP_IO_JOB_ACCEPTED != app_io_job_queue(p_job))
	{
		return (modbus_fail_with_exception(SL_DEVICE_BUSY));
	}
	modbus_runtime_str[MODBUS_RESP_PACK_TRANSMIT_MST].delay_timer_u16 = MODBUS_APP_TIMEOUT_CNT;
	return (FSM_PACK_ST(MODBUS_RESP_PACK_TRANSMIT_MST, FSM_ENTRY_ACTION_ST));
}

/******************************************************************************
* FUNCTION CODE WRITE (one row per function code, see modbus_func_code_map)
* Check order: length / quantity / value (03), then address (02)
*******************************************************************************/
static rtn_main_and_sub_ST modbus_write_single_coil_fun(void)
{
	APP_IO_JOB_ST fl_job = {0};
	uint16_t fl_value = GET_16BIT(l_cur_frame->data_buff, QUANTITY_POS);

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

static rtn_main_and_sub_ST modbus_write_multi_coil_fun(void)
{
	APP_IO_JOB_ST fl_job = {0};
	uint16_t fl_byte_count = l_cur_frame->data_buff[BYTE_COUNT_POS];
	uint8_t i;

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

static rtn_main_and_sub_ST modbus_write_single_reg_fun(void)
{
	APP_IO_JOB_ST fl_job = {0};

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

static rtn_main_and_sub_ST modbus_write_multi_reg_fun(void)
{
	APP_IO_JOB_ST fl_job = {0};
	uint16_t fl_byte_count = l_cur_frame->data_buff[BYTE_COUNT_POS];
	uint8_t i;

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
static rtn_main_and_sub_ST modbus_read_request(APP_IO_SOURCE_EN p_source, uint16_t p_max_quantity)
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

static rtn_main_and_sub_ST modbus_read_coil_fun(void)
{
	return (modbus_read_request(APP_IO_SRC_RELAY, MODBUS_MAX_READ_BITS));
}

static rtn_main_and_sub_ST modbus_read_discrete_ip_fun(void)
{
	return (modbus_read_request(APP_IO_SRC_INPUT, MODBUS_MAX_READ_BITS));
}

static rtn_main_and_sub_ST modbus_read_hold_reg_fun(void)
{
	return (modbus_read_request(APP_IO_SRC_PWM_SETPOINT, MODBUS_MAX_READ_REGS));
}

static rtn_main_and_sub_ST modbus_read_input_reg_fun(void)
{
	return (modbus_read_request(APP_IO_SRC_PWM_STATUS, MODBUS_MAX_READ_REGS));
}

/******************************************************************************
* RESPONSE PACK & TRANSMIT
*******************************************************************************/
static rtn_main_and_sub_ST modbus_wait_app_callback_fun(void)
{
	if (l_app_result_ready == TRUE)
	{
		return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_1_ST));
	}
	if (modbus_runtime_str[FSM_GET_MAIN_ST(l_fsm_cur_states)].delay_timer_u16 == 0U)
	{
		return (modbus_fail_with_exception(SL_DEVICE_FAILURE));
	}
	modbus_runtime_str[FSM_GET_MAIN_ST(l_fsm_cur_states)].delay_timer_u16--;
	return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ENTRY_ACTION_ST));
}

static rtn_main_and_sub_ST modbus_validate_app_payload_fun(void)
{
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
	if (modbus_is_broadcast() == TRUE)
	{
		modbus_release_current_job();
		return (FSM_PACK_ST(MODBUS_FRAME_CHECK_MST, FSM_ENTRY_ACTION_ST));
	}
	return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_2_ST));
}

static rtn_main_and_sub_ST modbus_pack_transmit_fun(void)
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
		return (FSM_PACK_ST(MODBUS_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST));
	}
	modbus_runtime_str[FSM_GET_MAIN_ST(l_fsm_cur_states)].delay_timer_u16 = MODBUS_TX_TIMEOUT_CNT;
	return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_3_ST));
}

static rtn_main_and_sub_ST modbus_wait_tx_complete_fun(void)
{
	if (modbus_port_tx_is_busy() == FALSE)
	{
		modbus_release_current_job();
		return (FSM_PACK_ST(MODBUS_FRAME_CHECK_MST, FSM_ENTRY_ACTION_ST));
	}
	if (modbus_runtime_str[FSM_GET_MAIN_ST(l_fsm_cur_states)].delay_timer_u16 == 0U)
	{
		modbus_port_tx_abort();
		return (FSM_PACK_ST(MODBUS_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST));
	}
	modbus_runtime_str[FSM_GET_MAIN_ST(l_fsm_cur_states)].delay_timer_u16--;
	return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_3_ST));
}

/******************************************************************************
* ERROR HANDLING
*******************************************************************************/
/* Sends the exception response if one is due, waits until it has left, then discards the job */
static rtn_main_and_sub_ST modbus_discard_job_fun(void)
{
	if ((l_exception_code != MODBUS_NO_EXCEPTION) && (modbus_is_broadcast() == FALSE))
	{
		l_cur_frame->data_buff[FUNC_CODE_POS] |= MODBUS_EXCEPTION_FLAG;
		l_cur_frame->data_buff[EXCEPTION_CODE_POS] = (uint8_t)l_exception_code;
		l_exception_code = MODBUS_NO_EXCEPTION;
		if (modbus_transmit_frame(MODBUS_EXCEPTION_LEN) == TRUE)
		{
			modbus_runtime_str[FSM_GET_MAIN_ST(l_fsm_cur_states)].delay_timer_u16 = MODBUS_TX_TIMEOUT_CNT;
			return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ENTRY_ACTION_ST));
		}
	}
	else if (modbus_port_tx_is_busy() == TRUE)
	{
		if (modbus_runtime_str[FSM_GET_MAIN_ST(l_fsm_cur_states)].delay_timer_u16 > 0U)
		{
			modbus_runtime_str[FSM_GET_MAIN_ST(l_fsm_cur_states)].delay_timer_u16--;
			return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ENTRY_ACTION_ST));
		}
		modbus_port_tx_abort();
	}
	modbus_runtime_str[MODBUS_ERROR_HANDLING_MST].delay_timer_u16 = 0;      /* ready for the next failure */
	modbus_release_current_job();
	return (FSM_PACK_ST(MODBUS_FRAME_CHECK_MST, FSM_ENTRY_ACTION_ST));
}
