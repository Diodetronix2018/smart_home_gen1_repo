/*
 * SCHC.h - scheduler configuration
 */
#ifndef SCHC_H_
#define SCHC_H_

#include <stdint.h>
#include "main.h"
#include "modbus.h"
#include "uart_wrapper.h"
#include "app_io.h"

#define SCH_TIMER_TICK_MS    2

#define INTERVAL_02MS       (2/SCH_TIMER_TICK_MS)
#define INTERVAL_04MS       (4/SCH_TIMER_TICK_MS)
#define INTERVAL_50MS       (50/SCH_TIMER_TICK_MS)

typedef struct
{
	uint16_t t_Interval;   /* 0 = every loop */
	uint16_t t_LastTick;
	void (*Func) (void);
}TaskType;

void SCH_RR_Tasks(void);
void SCH_02ms_Tasks(void);
void SCH_04ms_Tasks(void);
void SCH_50ms_Tasks(void);

#define API_RR_TASKS() \
modbus_frame_gap_task();

#define API_02ms_TASKS() \
modbus_time_task();\
app_io_time_task();

#define API_04ms_TASKS() \
Task_LED1_4ms();

#define API_50ms_TASKS() \
Task_LED2_50ms();

/* Modbus timeouts are counted in modbus_time_task() periods */
_Static_assert(MODBUS_TASK_MS == 2, "modbus_time_task runs in API_02ms_TASKS");

#endif /* SCHC_H_ */
