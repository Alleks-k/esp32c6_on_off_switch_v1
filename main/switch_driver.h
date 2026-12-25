#pragma once

#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GPIO_INPUT_IO_TOGGLE_SWITCH  GPIO_NUM_9


#define GPIO_INPUT_LEVEL_ON     0

#define ESP_INTR_FLAG_DEFAULT 0

#define SWITCH_LONG_PRESS_MS 10000

#define PAIR_SIZE(TYPE_STR_PAIR) (sizeof(TYPE_STR_PAIR) / sizeof(TYPE_STR_PAIR[0]))

typedef enum {
    SWITCH_IDLE,
    SWITCH_PRESS_ARMED,
    SWITCH_PRESS_DETECTED,
    SWITCH_PRESSED,
    SWITCH_RELEASE_DETECTED,
} switch_state_t;

typedef enum {
    SWITCH_ON_CONTROL,
    SWITCH_OFF_CONTROL,
    SWITCH_ONOFF_TOGGLE_CONTROL,
    SWITCH_LEVEL_UP_CONTROL,
    SWITCH_LEVEL_DOWN_CONTROL,
    SWITCH_LEVEL_CYCLE_CONTROL,
    SWITCH_COLOR_CONTROL,
    SWITCH_LONG_PRESS_REACHED,  /* кнопку утримують SWITCH_LONG_PRESS_MS */
    SWITCH_LONG_PRESS_RELEASED, /* кнопку відпустили після довгого утримання */
} switch_func_t;

typedef struct {
    uint32_t pin;
    switch_func_t func;
} switch_func_pair_t;

typedef void (*esp_switch_callback_t)(switch_func_pair_t *param);

/**
 * @brief init function for switch and callback setup
 *
 * @param button_func_pair      pointer of the button pair.
 * @param button_num            number of button pair.
 * @param cb                    callback pointer. A short press reports the function of the pair, on release.
 *                              A long press reports SWITCH_LONG_PRESS_REACHED and, on release, SWITCH_LONG_PRESS_RELEASED.
 */
bool switch_driver_init(switch_func_pair_t *button_func_pair, uint8_t button_num, esp_switch_callback_t cb);

#ifdef __cplusplus
} 
#endif
