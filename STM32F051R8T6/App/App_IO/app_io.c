/*
 * app_io.c - Application Layer main state machine
 *
 * Runs relay / PWM / input jobs queued by the protocol layer and reports each
 * result through the callback stored in the job.
 */
#include <string.h>
#include "app_io.h"

_Static_assert((BOARD_NUM_OF_RELAY <= 32U) && (BOARD_NUM_OF_INPUT <= 32U), "bit_data holds 32 channels");

/******************************************************************************
* Local Functions
*******************************************************************************/
/** APP JOB CHECK **/
static rtn_main_and_sub_ST app_validate_job_fun(void);
static rtn_main_and_sub_ST app_output_control_req_fun(void);
static rtn_main_and_sub_ST app_input_read_req_fun(void);
/** EXTRACT CONTROL OUTPUT DATA **/
static rtn_main_and_sub_ST app_control_single_relay_fun(void);
static rtn_main_and_sub_ST app_control_multi_relay_fun(void);
static rtn_main_and_sub_ST app_control_single_pwm_fun(void);
static rtn_main_and_sub_ST app_control_multi_pwm_fun(void);
/** EXTRACT READ INPUT DATA **/
static rtn_main_and_sub_ST app_single_input_read_fun(void);
static rtn_main_and_sub_ST app_multi_input_read_fun(void);
static rtn_main_and_sub_ST app_single_pwm_read_fun(void);
static rtn_main_and_sub_ST app_multi_pwm_read_fun(void);
/** CONTROL NORMAL / DIMMING OUTPUT **/
static rtn_main_and_sub_ST app_gpio_set_fun(void);
static rtn_main_and_sub_ST app_gpio_clear_fun(void);
static rtn_main_and_sub_ST app_pwm_set_fun(void);
static rtn_main_and_sub_ST app_pwm_clear_fun(void);
/** READ NORMAL / DIMMING INPUT **/
static rtn_main_and_sub_ST app_gpio_status_read_fun(void);
static rtn_main_and_sub_ST app_pwm_status_read_fun(void);
/** JOB COMPLETE ACTION / ERROR HANDLING **/
static rtn_main_and_sub_ST app_callback_notify_fun(void);
static rtn_main_and_sub_ST app_clear_current_job_fun(void);
static rtn_main_and_sub_ST app_discard_job_fun(void);

/******************************************************************************
* APPLICATION LAYER FSM TABLE
*******************************************************************************/
static const APP_IO_FSM_STR app_io_fsm_bundle[]=
{
	{{
		/*                       APP JOB CHECK                EXTRACT CONTROL OUTPUT DATA    EXTRACT READ INPUT DATA     CONTROL NORMAL OUTPUT       CONTROL DIMMING OUTPUT      READ NORMAL INPUT           READ DIMMING INPUT          JOB COMPLETE ACTION         ERROR HANDLING */
		/* ENTRY ACTION      */ { app_validate_job_fun,        app_control_single_relay_fun,  app_single_input_read_fun,  app_gpio_set_fun,           app_pwm_set_fun,            app_gpio_status_read_fun,   app_pwm_status_read_fun,    app_callback_notify_fun,    app_discard_job_fun       },
		/* ACTION 1          */ { app_output_control_req_fun,  app_control_multi_relay_fun,   app_multi_input_read_fun,   app_gpio_clear_fun,         app_pwm_clear_fun,          NULL,                       NULL,                       app_clear_current_job_fun,  NULL                      },
		/* ACTION 2          */ { app_input_read_req_fun,      app_control_single_pwm_fun,    app_single_pwm_read_fun,    NULL,                       NULL,                       NULL,                       NULL,                       NULL,                       NULL                      },
		/* ACTION 3          */ { NULL,                        app_control_multi_pwm_fun,     app_multi_pwm_read_fun,     NULL,                       NULL,                       NULL,                       NULL,                       NULL,                       NULL                      },
		/* ACTION 4          */ { NULL,                        NULL,                          NULL,                       NULL,                       NULL,                       NULL,                       NULL,                       NULL,                       NULL                      },
	}}
};

/******************************************************************************
* Module Variable Definitions
*******************************************************************************/
static rtn_main_and_sub_ST l_fsm_cur_states;    /* main and sub state to run */
static APP_IO_JOB_ST app_io_job_queue_str[APP_IO_JOB_QUEUE_SIZE];
static uint8_t l_job_wr_index;
static uint8_t l_job_rd_index;
static uint8_t l_job_count;

static APP_IO_JOB_ST l_cur_job;
static APP_IO_RESULT_ST l_result;
static uint32_t l_set_mask;      /* channels to set (relay ON, or PWM duty > 0) */
static uint32_t l_clear_mask;    /* channels to clear (relay OFF, or PWM duty 0) */
static uint8_t l_first_channel;
static uint8_t l_num_of_channel;
static uint16_t l_pwm_setpoint[BOARD_NUM_OF_PWM];

/******************************************************************************
* Public Functions
*******************************************************************************/
void app_io_init(void)
{
	l_fsm_cur_states = FSM_PACK_ST(APP_IO_JOB_CHECK_MST, FSM_ENTRY_ACTION_ST);
	l_job_wr_index = 0;
	l_job_rd_index = 0;
	l_job_count = 0;
	memset(l_pwm_setpoint, 0, sizeof(l_pwm_setpoint));

	board_io_init();
}

void app_io_time_task(void)
{
	l_fsm_cur_states = app_io_fsm_bundle[0].app_io_func[FSM_GET_SUB_ST(l_fsm_cur_states)][FSM_GET_MAIN_ST(l_fsm_cur_states)]();
}

APP_IO_JOB_QUEUE_ST_EN app_io_job_queue(const APP_IO_JOB_ST *p_job)
{
	APP_IO_JOB_QUEUE_ST_EN fl_rtn = APP_IO_JOB_QUEUE_FULL;

	if (l_job_count < APP_IO_JOB_QUEUE_SIZE)
	{
		app_io_job_queue_str[l_job_wr_index] = *p_job;
		l_job_wr_index = (uint8_t)((l_job_wr_index + 1U) % APP_IO_JOB_QUEUE_SIZE);
		l_job_count++;
		fl_rtn = APP_IO_JOB_ACCEPTED;
	}
	return (fl_rtn);
}

uint8_t app_io_range_is_valid(APP_IO_SOURCE_EN p_source, uint16_t p_start, uint16_t p_quantity)
{
	uint32_t fl_num_of_channel;

	switch (p_source)
	{
		case APP_IO_SRC_RELAY:
			fl_num_of_channel = BOARD_NUM_OF_RELAY;
			break;
		case APP_IO_SRC_INPUT:
			fl_num_of_channel = BOARD_NUM_OF_INPUT;
			break;
		case APP_IO_SRC_PWM_SETPOINT:
		case APP_IO_SRC_PWM_STATUS:
			fl_num_of_channel = BOARD_NUM_OF_PWM;
			break;
		default:
			fl_num_of_channel = 0;
			break;
	}
	return (((p_quantity > 0U) && (((uint32_t)p_start + p_quantity) <= fl_num_of_channel)) ? TRUE : FALSE);
}

/******************************************************************************
* Helpers
*******************************************************************************/
/* Row of the extract columns: relay/input rows first, then PWM rows; single before multiple */
static FSM_CHILD_ST_EN app_get_extract_row(void)
{
	uint8_t fl_multiple = (l_cur_job.quantity > 1U) ? TRUE : FALSE;

	if ((l_cur_job.source == APP_IO_SRC_RELAY) || (l_cur_job.source == APP_IO_SRC_INPUT))
	{
		return ((fl_multiple == TRUE) ? FSM_ACTION_PERFORM_1_ST : FSM_ENTRY_ACTION_ST);
	}
	return ((fl_multiple == TRUE) ? FSM_ACTION_PERFORM_3_ST : FSM_ACTION_PERFORM_2_ST);
}

/******************************************************************************
* APP JOB CHECK
*******************************************************************************/
static rtn_main_and_sub_ST app_validate_job_fun(void)
{
	if (l_job_count == 0U)
	{
		return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ENTRY_ACTION_ST));
	}

	l_cur_job = app_io_job_queue_str[l_job_rd_index];
	l_job_rd_index = (uint8_t)((l_job_rd_index + 1U) % APP_IO_JOB_QUEUE_SIZE);
	l_job_count--;

	memset(&l_result, 0, sizeof(l_result));
	l_result.job_id = l_cur_job.job_id;
	l_result.status = APP_IO_STATUS_OK;
	l_set_mask = 0;
	l_clear_mask = 0;

	if (FALSE == app_io_range_is_valid(l_cur_job.source, l_cur_job.start_address, l_cur_job.quantity))
	{
		l_result.status = APP_IO_STATUS_ILLEGAL_ADDRESS;
		return (FSM_PACK_ST(APP_IO_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST));
	}
	return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_1_ST));
}

static rtn_main_and_sub_ST app_output_control_req_fun(void)
{
	if (l_cur_job.request != APP_IO_OUTPUT_CONTROL_REQ)
	{
		return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_2_ST));
	}
	if ((l_cur_job.source != APP_IO_SRC_RELAY) && (l_cur_job.source != APP_IO_SRC_PWM_SETPOINT))
	{
		l_result.status = APP_IO_STATUS_FAILURE;
		return (FSM_PACK_ST(APP_IO_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST));
	}
	return (FSM_PACK_ST(APP_IO_EXTRACT_CONTROL_OUTPUT_MST, app_get_extract_row()));
}

static rtn_main_and_sub_ST app_input_read_req_fun(void)
{
	if (l_cur_job.request != APP_IO_INPUT_READ_REQ)
	{
		l_result.status = APP_IO_STATUS_FAILURE;
		return (FSM_PACK_ST(APP_IO_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST));
	}
	return (FSM_PACK_ST(APP_IO_EXTRACT_READ_INPUT_MST, app_get_extract_row()));
}

/******************************************************************************
* EXTRACT CONTROL OUTPUT DATA (one row per request, selected by app_get_extract_row)
*******************************************************************************/
static void app_mark_channel(uint8_t p_index, uint8_t p_is_on)
{
	uint32_t fl_channel_bit = 1UL << (l_cur_job.start_address + p_index);

	if (p_is_on == TRUE)
	{
		l_set_mask |= fl_channel_bit;
	}
	else
	{
		l_clear_mask |= fl_channel_bit;
	}
}

static void app_extract_relay(uint8_t p_index)
{
	app_mark_channel(p_index, ((l_cur_job.bit_data & (1UL << p_index)) != 0U) ? TRUE : FALSE);
}

static uint8_t app_extract_pwm(uint8_t p_index)
{
	if (l_cur_job.reg_data[p_index] > BOARD_PWM_DUTY_MAX)
	{
		l_result.status = APP_IO_STATUS_ILLEGAL_VALUE;
		return (FALSE);
	}
	app_mark_channel(p_index, (l_cur_job.reg_data[p_index] > 0U) ? TRUE : FALSE);
	return (TRUE);
}

static rtn_main_and_sub_ST app_control_single_relay_fun(void)
{
	app_extract_relay(0);
	return (FSM_PACK_ST(APP_IO_CONTROL_NORMAL_OUTPUT_MST, FSM_ENTRY_ACTION_ST));
}

static rtn_main_and_sub_ST app_control_multi_relay_fun(void)
{
	uint8_t i;

	for (i = 0; i < l_cur_job.quantity; i++)
	{
		app_extract_relay(i);
	}
	return (FSM_PACK_ST(APP_IO_CONTROL_NORMAL_OUTPUT_MST, FSM_ENTRY_ACTION_ST));
}

static rtn_main_and_sub_ST app_control_single_pwm_fun(void)
{
	if (app_extract_pwm(0) == FALSE)
	{
		return (FSM_PACK_ST(APP_IO_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST));
	}
	return (FSM_PACK_ST(APP_IO_CONTROL_DIMMING_OUTPUT_MST, FSM_ENTRY_ACTION_ST));
}

/* All values are checked before any output moves, so a bad value changes nothing */
static rtn_main_and_sub_ST app_control_multi_pwm_fun(void)
{
	uint8_t i;

	for (i = 0; i < l_cur_job.quantity; i++)
	{
		if (app_extract_pwm(i) == FALSE)
		{
			return (FSM_PACK_ST(APP_IO_ERROR_HANDLING_MST, FSM_ENTRY_ACTION_ST));
		}
	}
	return (FSM_PACK_ST(APP_IO_CONTROL_DIMMING_OUTPUT_MST, FSM_ENTRY_ACTION_ST));
}

/******************************************************************************
* EXTRACT READ INPUT DATA
*******************************************************************************/
static void app_extract_read_range(uint8_t p_num_of_channel)
{
	l_first_channel = (uint8_t)l_cur_job.start_address;
	l_num_of_channel = p_num_of_channel;
}

static rtn_main_and_sub_ST app_single_input_read_fun(void)
{
	app_extract_read_range(1);
	return (FSM_PACK_ST(APP_IO_READ_NORMAL_INPUT_MST, FSM_ENTRY_ACTION_ST));
}

static rtn_main_and_sub_ST app_multi_input_read_fun(void)
{
	app_extract_read_range((uint8_t)l_cur_job.quantity);
	return (FSM_PACK_ST(APP_IO_READ_NORMAL_INPUT_MST, FSM_ENTRY_ACTION_ST));
}

static rtn_main_and_sub_ST app_single_pwm_read_fun(void)
{
	app_extract_read_range(1);
	return (FSM_PACK_ST(APP_IO_READ_DIMMING_INPUT_MST, FSM_ENTRY_ACTION_ST));
}

static rtn_main_and_sub_ST app_multi_pwm_read_fun(void)
{
	app_extract_read_range((uint8_t)l_cur_job.quantity);
	return (FSM_PACK_ST(APP_IO_READ_DIMMING_INPUT_MST, FSM_ENTRY_ACTION_ST));
}

/******************************************************************************
* CONTROL NORMAL OUTPUT
*******************************************************************************/
static rtn_main_and_sub_ST app_gpio_set_fun(void)
{
	uint8_t i;

	for (i = 0; i < BOARD_NUM_OF_RELAY; i++)
	{
		if ((l_set_mask & (1UL << i)) != 0U)
		{
			board_relay_set(i);
		}
	}
	return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_1_ST));
}

static rtn_main_and_sub_ST app_gpio_clear_fun(void)
{
	uint8_t i;

	for (i = 0; i < BOARD_NUM_OF_RELAY; i++)
	{
		if ((l_clear_mask & (1UL << i)) != 0U)
		{
			board_relay_clear(i);
		}
	}
	return (FSM_PACK_ST(APP_IO_JOB_COMPLETE_MST, FSM_ENTRY_ACTION_ST));
}

/******************************************************************************
* CONTROL DIMMING OUTPUT
*******************************************************************************/
static rtn_main_and_sub_ST app_pwm_set_fun(void)
{
	uint8_t i;

	for (i = 0; i < BOARD_NUM_OF_PWM; i++)
	{
		if ((l_set_mask & (1UL << i)) != 0U)
		{
			l_pwm_setpoint[i] = l_cur_job.reg_data[i - l_cur_job.start_address];
			board_pwm_set(i, l_pwm_setpoint[i]);
		}
	}
	return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_1_ST));
}

static rtn_main_and_sub_ST app_pwm_clear_fun(void)
{
	uint8_t i;

	for (i = 0; i < BOARD_NUM_OF_PWM; i++)
	{
		if ((l_clear_mask & (1UL << i)) != 0U)
		{
			l_pwm_setpoint[i] = 0;
			board_pwm_set(i, 0);
		}
	}
	return (FSM_PACK_ST(APP_IO_JOB_COMPLETE_MST, FSM_ENTRY_ACTION_ST));
}

/******************************************************************************
* READ NORMAL INPUT / READ DIMMING INPUT
*******************************************************************************/
static rtn_main_and_sub_ST app_gpio_status_read_fun(void)
{
	uint8_t i;
	uint8_t fl_level;

	for (i = 0; i < l_num_of_channel; i++)
	{
		fl_level = (l_cur_job.source == APP_IO_SRC_RELAY) ? board_relay_read((uint8_t)(l_first_channel + i)) :
		                                                    board_input_read((uint8_t)(l_first_channel + i));
		if (fl_level != 0U)
		{
			l_result.bit_data |= (1UL << i);
		}
	}
	return (FSM_PACK_ST(APP_IO_JOB_COMPLETE_MST, FSM_ENTRY_ACTION_ST));
}

static rtn_main_and_sub_ST app_pwm_status_read_fun(void)
{
	uint8_t i;

	for (i = 0; i < l_num_of_channel; i++)
	{
		l_result.reg_data[i] = (l_cur_job.source == APP_IO_SRC_PWM_SETPOINT) ? l_pwm_setpoint[l_first_channel + i] :
		                                                board_pwm_read((uint8_t)(l_first_channel + i));
	}
	return (FSM_PACK_ST(APP_IO_JOB_COMPLETE_MST, FSM_ENTRY_ACTION_ST));
}

/******************************************************************************
* JOB COMPLETE ACTION / ERROR HANDLING
*******************************************************************************/
static rtn_main_and_sub_ST app_callback_notify_fun(void)
{
	if (NULL != l_cur_job.callback)
	{
		l_cur_job.callback(&l_result);
	}
	return (FSM_PACK_ST(FSM_GET_MAIN_ST(l_fsm_cur_states), FSM_ACTION_PERFORM_1_ST));
}

static rtn_main_and_sub_ST app_clear_current_job_fun(void)
{
	memset(&l_cur_job, 0, sizeof(l_cur_job));
	return (FSM_PACK_ST(APP_IO_JOB_CHECK_MST, FSM_ENTRY_ACTION_ST));
}

static rtn_main_and_sub_ST app_discard_job_fun(void)
{
	if (NULL != l_cur_job.callback)
	{
		l_cur_job.callback(&l_result);
	}
	memset(&l_cur_job, 0, sizeof(l_cur_job));
	return (FSM_PACK_ST(APP_IO_JOB_CHECK_MST, FSM_ENTRY_ACTION_ST));
}
