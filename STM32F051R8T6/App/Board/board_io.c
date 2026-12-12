/*
 * board_io.c - relay, digital input and PWM hardware access
 */
#include "main.h"
#include "board_io.h"
#include "board_pins.h"

#define PWM_TIMER_CLOCK_HZ     1000000U
#define PWM_FREQUENCY_HZ       1000U
#define PWM_PERIOD_COUNT       (PWM_TIMER_CLOCK_HZ / PWM_FREQUENCY_HZ)
#define PWM_COUNT_PER_PERCENT  (PWM_PERIOD_COUNT / BOARD_PWM_DUTY_MAX)

typedef struct
{
	GPIO_TypeDef *port;
	uint16_t pin;
}BOARD_PIN_ST;

static const BOARD_PIN_ST relay_pin[] = BOARD_RELAY_PIN_MAP;
static const BOARD_PIN_ST input_pin[] = BOARD_INPUT_PIN_MAP;
static const BOARD_PIN_ST pwm_pin[]   = BOARD_PWM_PIN_MAP;
static const uint32_t pwm_channel[]   = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4};

_Static_assert((sizeof(relay_pin) / sizeof(relay_pin[0])) == BOARD_NUM_OF_RELAY, "relay pin map size");
_Static_assert((sizeof(input_pin) / sizeof(input_pin[0])) == BOARD_NUM_OF_INPUT, "input pin map size");
_Static_assert((sizeof(pwm_pin) / sizeof(pwm_pin[0])) == BOARD_NUM_OF_PWM, "pwm pin map size");
_Static_assert((sizeof(pwm_channel) / sizeof(pwm_channel[0])) >= BOARD_NUM_OF_PWM, "pwm channel map size");

static TIM_HandleTypeDef htim3;

static void board_pwm_init(void)
{
	TIM_OC_InitTypeDef fl_oc_cfg = {0};
	GPIO_InitTypeDef fl_gpio = {0};
	uint8_t i;

	__HAL_RCC_TIM3_CLK_ENABLE();

	htim3.Instance = TIM3;
	/* APB1 prescaler is 1 in this project, so the timer clock equals PCLK1 */
	htim3.Init.Prescaler = (HAL_RCC_GetPCLK1Freq() / PWM_TIMER_CLOCK_HZ) - 1U;
	htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim3.Init.Period = PWM_PERIOD_COUNT - 1U;
	htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
	if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
	{
		Error_Handler();
	}

	fl_oc_cfg.OCMode = TIM_OCMODE_PWM1;
	fl_oc_cfg.Pulse = 0;
	fl_oc_cfg.OCPolarity = TIM_OCPOLARITY_HIGH;
	fl_oc_cfg.OCFastMode = TIM_OCFAST_DISABLE;

	for (i = 0; i < BOARD_NUM_OF_PWM; i++)
	{
		if ((HAL_TIM_PWM_ConfigChannel(&htim3, &fl_oc_cfg, pwm_channel[i]) != HAL_OK) ||
		    (HAL_TIM_PWM_Start(&htim3, pwm_channel[i]) != HAL_OK))
		{
			Error_Handler();
		}
	}

	/* Pins are handed to the timer last, when every channel is already driving 0 % */
	fl_gpio.Mode = GPIO_MODE_AF_PP;
	fl_gpio.Pull = GPIO_NOPULL;
	fl_gpio.Speed = GPIO_SPEED_FREQ_LOW;
	fl_gpio.Alternate = GPIO_AF1_TIM3;
	for (i = 0; i < BOARD_NUM_OF_PWM; i++)
	{
		fl_gpio.Pin = pwm_pin[i].pin;
		HAL_GPIO_Init(pwm_pin[i].port, &fl_gpio);
	}
}

void board_io_init(void)
{
	GPIO_InitTypeDef fl_gpio = {0};
	uint8_t i;

	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();
	__HAL_RCC_GPIOC_CLK_ENABLE();

	fl_gpio.Mode = GPIO_MODE_OUTPUT_PP;
	fl_gpio.Pull = GPIO_NOPULL;
	fl_gpio.Speed = GPIO_SPEED_FREQ_LOW;
	for (i = 0; i < BOARD_NUM_OF_RELAY; i++)
	{
		board_relay_clear(i);          /* OFF level is loaded before the pin becomes an output */
		fl_gpio.Pin = relay_pin[i].pin;
		HAL_GPIO_Init(relay_pin[i].port, &fl_gpio);
	}

	fl_gpio.Mode = GPIO_MODE_INPUT;
	fl_gpio.Pull = BOARD_INPUT_PULL;
	for (i = 0; i < BOARD_NUM_OF_INPUT; i++)
	{
		fl_gpio.Pin = input_pin[i].pin;
		HAL_GPIO_Init(input_pin[i].port, &fl_gpio);
	}

	board_pwm_init();
}

void board_relay_set(uint8_t p_channel)
{
	HAL_GPIO_WritePin(relay_pin[p_channel].port, relay_pin[p_channel].pin, GPIO_PIN_SET);
}

void board_relay_clear(uint8_t p_channel)
{
	HAL_GPIO_WritePin(relay_pin[p_channel].port, relay_pin[p_channel].pin, GPIO_PIN_RESET);
}

uint8_t board_relay_read(uint8_t p_channel)
{
	return (HAL_GPIO_ReadPin(relay_pin[p_channel].port, relay_pin[p_channel].pin) == GPIO_PIN_SET) ? 1U : 0U;
}

uint8_t board_input_read(uint8_t p_channel)
{
	return (HAL_GPIO_ReadPin(input_pin[p_channel].port, input_pin[p_channel].pin) == GPIO_PIN_SET) ? 1U : 0U;
}

void board_pwm_set(uint8_t p_channel, uint16_t p_duty)
{
	__HAL_TIM_SET_COMPARE(&htim3, pwm_channel[p_channel], (uint32_t)p_duty * PWM_COUNT_PER_PERCENT);
}

uint16_t board_pwm_read(uint8_t p_channel)
{
	return (uint16_t)(__HAL_TIM_GET_COMPARE(&htim3, pwm_channel[p_channel]) / PWM_COUNT_PER_PERCENT);
}
