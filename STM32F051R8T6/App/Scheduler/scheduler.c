#include "scheduler.h"
#include "SCHC.h"

static TaskType Tasks[ ] =
{
	{ 0,             0,  SCH_RR_Tasks},
	{ INTERVAL_02MS, 0,  SCH_02ms_Tasks},
	{ INTERVAL_04MS, 0,  SCH_04ms_Tasks},
	{ INTERVAL_50MS, 0,  SCH_50ms_Tasks},
	{ INTERVAL_100MS,0,  SCH_100ms_Tasks},
};

#define NUM_OF_TASKS   (sizeof(Tasks)/sizeof(*Tasks))

static volatile uint16_t SCH__u16FreeRunning_Ctr;

void sched_entry(void)
{
	uint8_t Task_Index;

	while(1)
	{
		for(Task_Index = 0; Task_Index < NUM_OF_TASKS; Task_Index++)
		{
			if(Tasks[Task_Index].t_Interval == 0)
			{
				(*Tasks[Task_Index].Func) ();
			}
			/* The uint16_t cast keeps the elapsed time correct when the counter wraps */
			else if((uint16_t)(SCH__u16FreeRunning_Ctr - Tasks[Task_Index].t_LastTick) >= Tasks[Task_Index].t_Interval)
			{
				(*Tasks[Task_Index].Func) ();
				Tasks[Task_Index].t_LastTick = SCH__u16FreeRunning_Ctr;
			}
		}
	}
}

void SCH_vSysTick(void)
{
	SCH__u16FreeRunning_Ctr++;
}

void SCH_RR_Tasks(void)
{
	API_RR_TASKS()
}

void SCH_02ms_Tasks(void)
{
	API_02ms_TASKS()
}

void SCH_04ms_Tasks(void)
{
	API_04ms_TASKS()
}

void SCH_50ms_Tasks(void)
{
	API_50ms_TASKS()
}

void SCH_100ms_Tasks(void)
{
	API_100ms_TASKS()
}
