/*
 * app_io.h - Application Layer main state machine (relay / PWM / input jobs)
 */
#ifndef APP_IO_H_
#define APP_IO_H_

#include "fsm_def.h"
#include "board_io.h"

/******************************************************************************
* Macros
*******************************************************************************/
#define APP_IO_JOB_QUEUE_SIZE     4U

/******************************************************************************
* Typedefs
*******************************************************************************/
typedef enum
{
	APP_IO_JOB_CHECK_MST,
	APP_IO_EXTRACT_CONTROL_OUTPUT_MST,
	APP_IO_EXTRACT_READ_INPUT_MST,
	APP_IO_CONTROL_NORMAL_OUTPUT_MST,
	APP_IO_CONTROL_DIMMING_OUTPUT_MST,
	APP_IO_READ_NORMAL_INPUT_MST,
	APP_IO_READ_DIMMING_INPUT_MST,
	APP_IO_JOB_COMPLETE_MST,
	APP_IO_ERROR_HANDLING_MST,
	MAX_APP_IO_MAIN_ST
}APP_IO_MAIN_ST_EN;

typedef enum
{
	APP_IO_OUTPUT_CONTROL_REQ,
	APP_IO_INPUT_READ_REQ,
}APP_IO_REQUEST_EN;

typedef enum
{
	APP_IO_SRC_RELAY,          /* coils              (FC01 / FC05 / FC15) */
	APP_IO_SRC_INPUT,          /* discrete inputs    (FC02)               */
	APP_IO_SRC_PWM_SETPOINT,   /* holding registers  (FC03 / FC06 / FC16) */
	APP_IO_SRC_PWM_STATUS,     /* input registers    (FC04)               */
}APP_IO_SOURCE_EN;

typedef enum
{
	APP_IO_STATUS_OK,
	APP_IO_STATUS_ILLEGAL_ADDRESS,
	APP_IO_STATUS_ILLEGAL_VALUE,
	APP_IO_STATUS_FAILURE,
}APP_IO_STATUS_EN;

typedef enum
{
	APP_IO_JOB_ACCEPTED,
	APP_IO_JOB_QUEUE_FULL,
}APP_IO_JOB_QUEUE_ST_EN;

/* Passed to the requester when the job ends, good or bad. Valid only during the callback. */
typedef struct
{
	uint8_t job_id;
	APP_IO_STATUS_EN status;
	uint32_t bit_data;                        /* relay/input read, bit 0 = start address */
	uint16_t reg_data[BOARD_NUM_OF_PWM];      /* PWM read, index 0 = start address       */
}APP_IO_RESULT_ST;

typedef void (*APP_IO_CALLBACK_FUN)(const APP_IO_RESULT_ST *p_result);

typedef struct
{
	uint8_t job_id;
	APP_IO_REQUEST_EN request;
	APP_IO_SOURCE_EN source;
	uint16_t start_address;
	uint16_t quantity;
	uint32_t bit_data;                        /* relay control, bit 0 = start address    */
	uint16_t reg_data[BOARD_NUM_OF_PWM];      /* PWM control, index 0 = start address    */
	APP_IO_CALLBACK_FUN callback;
}APP_IO_JOB_ST;

typedef struct
{
	FSM_ACTION_FUN app_io_func[MAX_FSM_CHILD_ST][MAX_APP_IO_MAIN_ST];
}APP_IO_FSM_STR;

/******************************************************************************
* Function Prototypes
*******************************************************************************/
void app_io_init(void);
void app_io_time_task(void);
APP_IO_JOB_QUEUE_ST_EN app_io_job_queue(const APP_IO_JOB_ST *p_job);
uint8_t app_io_range_is_valid(APP_IO_SOURCE_EN p_source, uint16_t p_start, uint16_t p_quantity);

#endif /* APP_IO_H_ */
