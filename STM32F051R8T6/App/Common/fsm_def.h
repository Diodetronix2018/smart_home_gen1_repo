/*
 * fsm_def.h - child states (table rows) shared by the protocol and application layers
 *
 * Execution rule:
 *  - each state machine keeps one rtn_main_and_sub_ST with the main state (column)
 *    and sub state (row) to run; exactly one main state is active at a time
 *  - every tick, the state machine function masks and shifts that value and runs the cell
 *  - one cell runs per tick; NULL cells are not skipped, so never return a NULL cell
 *  - every cell returns the main and sub state to run next, packed in one value
 *  - returning the running main and sub state again means "wait here"
 *  - the last action of a main state returns the next main state and its first row,
 *    so leaving a main state needs no row and no tick of its own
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
	MAX_FSM_CHILD_ST
}FSM_CHILD_ST_EN;

/* Main and sub state in one value: low byte = sub state (row), high byte = main state (column) */
typedef uint16_t rtn_main_and_sub_ST;

#define FSM_SUB_ST_MASK      0x00FFU
#define FSM_MAIN_ST_MASK     0xFF00U
#define FSM_MAIN_ST_SHIFT    8U

#define FSM_PACK_ST(main_st, sub_st)  ((rtn_main_and_sub_ST)((((uint16_t)(main_st) << FSM_MAIN_ST_SHIFT) & FSM_MAIN_ST_MASK) | \
                                                             ((uint16_t)(sub_st) & FSM_SUB_ST_MASK)))
#define FSM_GET_SUB_ST(state)         ((uint8_t)((state) & FSM_SUB_ST_MASK))
#define FSM_GET_MAIN_ST(state)        ((uint8_t)(((state) & FSM_MAIN_ST_MASK) >> FSM_MAIN_ST_SHIFT))

typedef rtn_main_and_sub_ST (*FSM_ACTION_FUN)(void);

typedef struct
{
	uint16_t delay_timer_u16;
}FSM_RUNTIME_ST;

#endif /* FSM_DEF_H_ */
