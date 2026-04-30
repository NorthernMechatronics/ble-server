/*
 * BSD 3-Clause License
 *
 * Copyright (c) 2024, Northern Mechatronics, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
#include <am_mcu_apollo.h>
#include <am_util.h>

#include <FreeRTOS.h>
#include <queue.h>
#include <task.h>

#include "am_bsp.h"

#include "ble.h"
#include "custom_api.h"

#include "button.h"
#include "led.h"

#include "gpio_cli.h"

#include "application_task.h"
#include "application_task_cli.h"

#if defined(BSP_NM180410) || defined(BSP_NM180411)
    #define APPLICATION_LED AM_BSP_GPIO_LED0
    #define APPLICATION_LED_TIMER_NUMBER    (1)
    #define APPLICATION_LED_TIMER_SEGMENT   AM_HAL_CTIMER_TIMERA
    #define APPLICATION_LED_TIMER_INTERRUPT AM_HAL_CTIMER_INT_TIMERA1C0
#elif defined(BSP_NM180100EVB)
    #define APPLICATION_LED AM_BSP_GPIO_LED1
    #define APPLICATION_LED_TIMER_NUMBER    (2)
    #define APPLICATION_LED_TIMER_SEGMENT   AM_HAL_CTIMER_TIMERB
    #define APPLICATION_LED_TIMER_INTERRUPT AM_HAL_CTIMER_INT_TIMERB2C0
#elif defined (BSP_AP510EVB)
    #define APPLICATION_LED AM_BSP_GPIO_LED0
    #define APPLICATION_LED_TIMER_NUMBER    (0)
#endif

#define APPLICATION_QUEUE_MAX_SIZE      (10)

typedef enum {
    APP_MSG_LED_OFF,
    APP_MSG_LED_ON,
    APP_MSG_BUTTON_PRESSED,
} application_message_t;

typedef enum {
    APP_LED_STATE_OFF = 0,
    APP_LED_STATE_ON,
} application_led_state_t;

static TaskHandle_t application_task_handle;
static QueueHandle_t application_queue_handle;
static uint32_t application_led_handle;
static application_led_state_t application_led_state;

static void on_button_pressed(void)
{
    // This callback executes in the button task context and not from an ISR
    application_message_t msg = APP_MSG_BUTTON_PRESSED;
    xQueueSend(application_queue_handle, &msg, pdMS_TO_TICKS(100));
}

#if defined(BSP_NM180100EVB) || defined(BSP_NM180410) || defined(BSP_NM180411)
static void on_led_ctimer(void)
{
    led_interrupt_service(application_led_handle);
}
#elif defined(BSP_AP510EVB)
static void on_led_timer(am_hal_timer_compare_e eCompare)
{
    led_interrupt_service(application_led_handle);
}
#endif

static void process_button_press(void)
{
    application_message_t msg;

    if (application_led_state == APP_LED_STATE_OFF)
    {
        msg = APP_MSG_LED_ON;
        xQueueSend(application_queue_handle, &msg, pdMS_TO_TICKS(100));
    }
    else
    {
        msg = APP_MSG_LED_OFF;
        xQueueSend(application_queue_handle, &msg, pdMS_TO_TICKS(100));
    }
}

static void process_ble_write(uint8_t *buffer, size_t len)
{
    application_message_t msg;
    uint8_t command = buffer[0];

    if (command == APP_MSG_LED_ON)
    {
        msg = APP_MSG_LED_ON;
        xQueueSend(application_queue_handle, &msg, pdMS_TO_TICKS(100));
    }
    else if (command == APP_MSG_LED_OFF)
    {
        msg = APP_MSG_LED_OFF;
        xQueueSend(application_queue_handle, &msg, pdMS_TO_TICKS(100));
    }
}

static void application_led_on(void)
{
    if (application_led_state == APP_LED_STATE_ON)
    {
        return;
    }

    application_led_state = APP_LED_STATE_ON;
    led_command_t led_cmd = {
        .ui32Handle = application_led_handle,
        .ui32Id = LED_EFFECT_ON,
        .ui32Repeat = 0,
    };
    led_send(&led_cmd);

    // Update the BLE attribute with the new state
    CustomUpdateAttribute(0, &application_led_state, 1);

    // inform the BLE stack that the attribute has changed
    ble_notify();
}

static void application_led_off(void)
{
    if (application_led_state == APP_LED_STATE_OFF)
    {
        return;
    }

    application_led_state = APP_LED_STATE_OFF;
    led_command_t led_cmd = {
        .ui32Handle = application_led_handle,
        .ui32Id = LED_EFFECT_OFF,
        .ui32Repeat = 0,
    };
    led_send(&led_cmd);

    // Update the BLE attribute with the new state
    CustomUpdateAttribute(0, &application_led_state, 1);

    // inform the BLE stack that the attribute has changed
    ble_notify();
}

static void setup_button(void)
{
    uint32_t handle;
    button_config(&handle, AM_BSP_GPIO_BUTTON0, g_AM_BSP_GPIO_BUTTON0, 1);
    
    // The following register a single short press sequence to the button.
    // Other press sequences are possible.  For example, a two presses sequence
    // with a short press first followed by a long press would be
    // 
    // button_sequence_register(handle, 2, 0b10, on_button_pressed);
    //
    // In general, the order of the sequence starts from LSB to MSB;
    // 0 being a short press and 1 being a long press.
    button_sequence_register(handle, 1, 0b0, on_button_pressed);
}

static void setup_led(void)
{
#if defined(BSP_NM180100EVB) || defined(BSP_NM180410) || defined(BSP_NM180411)
    // Configure the LED that is connected to a GPIO with CTIMER output.
    const led_timer_config_t led_cfg = {
        .ui32Number    = APPLICATION_LED_TIMER_NUMBER,
        .ui32Segment   = APPLICATION_LED_TIMER_SEGMENT,
        .ui32Interrupt = APPLICATION_LED_TIMER_INTERRUPT,
        .ui32ActiveLow    = 0,
        .ui32Pin       = APPLICATION_LED,
        .pfnInterruptService = on_led_ctimer,
    };
#elif defined(BSP_AP510EVB)
    const led_timer_config_t led_cfg = {
        .ui32Number    = APPLICATION_LED_TIMER_NUMBER,
        .ui32ActiveLow    = 1,
        .ui32Pin       = APPLICATION_LED,
        .pfnInterruptService = on_led_timer,
    };

#endif

    led_config(&application_led_handle, &led_cfg);
}

static void application_task_setup(void)
{
#if defined(BSP_NM180100EVB) || (BSP_NM180410) || defined(BSP_NM180411)
    am_hal_gpio_pinconfig(AM_BSP_GPIO_LED0, g_AM_BSP_GPIO_LED0);
    am_hal_gpio_state_write(AM_BSP_GPIO_LED0, AM_HAL_GPIO_OUTPUT_CLEAR);

    am_hal_gpio_pinconfig(AM_BSP_GPIO_LED1, g_AM_BSP_GPIO_LED1);
    am_hal_gpio_state_write(AM_BSP_GPIO_LED1, AM_HAL_GPIO_OUTPUT_CLEAR);

    am_hal_gpio_pinconfig(AM_BSP_GPIO_LED2, g_AM_BSP_GPIO_LED2);
    am_hal_gpio_state_write(AM_BSP_GPIO_LED2, AM_HAL_GPIO_OUTPUT_CLEAR);

    am_hal_gpio_pinconfig(AM_BSP_GPIO_LED3, g_AM_BSP_GPIO_LED3);
    am_hal_gpio_state_write(AM_BSP_GPIO_LED3, AM_HAL_GPIO_OUTPUT_CLEAR);

    am_hal_gpio_pinconfig(AM_BSP_GPIO_LED4, g_AM_BSP_GPIO_LED4);
    am_hal_gpio_state_write(AM_BSP_GPIO_LED4, AM_HAL_GPIO_OUTPUT_CLEAR);
#elif defined(BSP_AP510EVB)
    am_hal_gpio_pinconfig(AM_BSP_GPIO_LED0, g_AM_BSP_GPIO_LED0);
    am_hal_gpio_state_write(AM_BSP_GPIO_LED0, AM_HAL_GPIO_OUTPUT_SET);

    am_hal_gpio_pinconfig(AM_BSP_GPIO_LED1, g_AM_BSP_GPIO_LED1);
    am_hal_gpio_state_write(AM_BSP_GPIO_LED1, AM_HAL_GPIO_OUTPUT_SET);

    am_hal_gpio_pinconfig(AM_BSP_GPIO_LED2, g_AM_BSP_GPIO_LED2);
    am_hal_gpio_state_write(AM_BSP_GPIO_LED2, AM_HAL_GPIO_OUTPUT_SET);
#endif

// The Petal ecosystem has the ability to shutdown the LoRa radio.  In addition,
// the Petal development board has the ability to shutdown the I/O level shifters
// for power savings.
#if defined(BSP_NM180410) || defined(BSP_NM180411)
    am_hal_gpio_pinconfig(AM_BSP_GPIO_PETAL_CORE_nLORA_EN, g_AM_HAL_GPIO_OUTPUT);
    am_hal_gpio_state_write(AM_BSP_GPIO_PETAL_CORE_nLORA_EN, AM_HAL_GPIO_OUTPUT_SET);

    am_hal_gpio_pinconfig(AM_BSP_GPIO_PETAL_DEV_IO_EN, g_AM_HAL_GPIO_OUTPUT);
    am_hal_gpio_state_write(AM_BSP_GPIO_PETAL_DEV_IO_EN, AM_HAL_GPIO_OUTPUT_SET);
#endif

    setup_button();
    setup_led();

    application_led_off();
    CustomRegisterDecodeHandler(process_ble_write);
}

static void application_task_loop(void)
{
    application_message_t msg;

    if (xQueueReceive(application_queue_handle, &msg, portMAX_DELAY) == pdPASS)
    {
        switch (msg)
        {
        case APP_MSG_BUTTON_PRESSED:
            process_button_press();
            break;
        
        case APP_MSG_LED_ON:
            application_led_on();
            break;

        case APP_MSG_LED_OFF:
            application_led_off();
            break;
            
        default:
            break;
        }
    }
}

static void application_task(void *parameter)
{
#if defined(CLI_ENABLE)
    gpio_cli_register();
    application_task_cli_register();
#endif
    application_task_setup();
    while (1)
    {
        application_task_loop();
    }
}

void application_task_create(uint32_t priority)
{
    application_queue_handle = xQueueCreate(APPLICATION_QUEUE_MAX_SIZE, sizeof(application_message_t));
    xTaskCreate(application_task, "application", 512, 0, priority, &application_task_handle);
}
