/*
 * fsm_def.h - child states (table rows) shared by the protocol and application layers
 *
 * Execution rule:
 *  - every tick, each column runs the cell at its current row
 *  - a NULL cell is skipped and the next row is tried in the same tick
 *  - the value returned by the cell is the row to run on the next tick
 *  - returning the running row again means "wait here"
 */
#ifndef FSM_DEF_H_
#define FSM_DEF_H_

#include <stdint.h>
#include <stddef.h>

#ifndef TRUE
#define TRUE    1U
#endif
#ifndef FALSE
#define FALSE   0U
#endif

typedef enum
{
	FSM_ENTRY_ACTION_ST,
	FSM_ACTION_PERFORM_1_ST,
	FSM_ACTION_PERFORM_2_ST,
	FSM_ACTION_PERFORM_3_ST,
	FSM_ACTION_PERFORM_4_ST,
	FSM_NEXT_STATE_PASS_ST,
	FSM_NEXT_STATE_FAIL_ST,
	MAX_FSM_CHILD_ST
}FSM_CHILD_ST_EN;

/* Loaded into the row counter to end the row loop */
#define FSM_LAST_ROW     ((uint8_t)(MAX_FSM_CHILD_ST - 1))
/* Main state with no row to run: idle until it is activated */
#define FSM_IDLE_ST      MAX_FSM_CHILD_ST

typedef FSM_CHILD_ST_EN (*FSM_ACTION_FUN)(uint8_t p_main_state);

typedef struct
{
	FSM_CHILD_ST_EN cur_fsm_state;
	uint16_t delay_timer_u16;
}FSM_RUNTIME_ST;

#endif /* FSM_DEF_H_ */
