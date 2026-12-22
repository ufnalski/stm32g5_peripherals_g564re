/**
 ******************************************************************************
 * file           : main.c
 * brief          : Main program body
 *                  Calls target system initialization then loop in main.
 ******************************************************************************
 *
 * Copyright (c) 2025 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

#include "mx_gpio_default.h"
#include "mx_tim15.h"
#include "ssd1306_fonts.h"
#include "ssd1306_mx2.h"
#include "stm32g5xx_hal_gpio.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/

#define VCP_RX_BUFFER_SIZE 64
#define VCP_TX_BUFFER_SIZE 64

/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/

hal_uart_handle_t *hlpuart1_vcp;
uint8_t VcpTxData[VCP_TX_BUFFER_SIZE];

hal_tim_handle_t *htim15;

hal_gpio_pin_state_t button_state;

/* Private functions prototype -----------------------------------------------*/

/**
 * brief:  The application entry point.
 * retval: none but we specify int to comply with C99 standard
 */
int main(void) {
  /** System Init: this code placed in targets folder initializes your system.
   * It calls the initialization (and sets the initial configuration) of the
   * peripherals. You can use STM32CubeMX to generate and call this code or not
   * in this project. It also contains the HAL initialization and the initial
   * clock configuration.
   */
  if (mx_system_init() != SYSTEM_OK) {
    return (-1);
  } else {
    /*
     * You can start your application code here
     */

    ssd1306_Init();

    ssd1306_Fill(Black);
    ssd1306_SetCursor(20, 0);
    ssd1306_WriteString("ufnalski.edu.pl", Font_6x8, White);
    ssd1306_SetCursor(4, 18);
    ssd1306_WriteString("I want to PLAY", Font_6x8, White);
    ssd1306_SetCursor(80, 32);
    ssd1306_WriteString("a game.", Font_6x8, White);
    ssd1306_SetCursor(4, 48);
    ssd1306_WriteString("STM32 G5 series", Font_6x8, White);
    ssd1306_UpdateScreen();

    htim15 = mx_tim15_gethandle();
    HAL_TIM_OC_StartChannel(htim15, HAL_TIM_CHANNEL_2);
    HAL_TIM_Start(htim15);

    while (1) {
      button_state = HAL_GPIO_ReadPin(HAL_GPIOC, HAL_GPIO_PIN_13);
      HAL_GPIO_WritePin(LD1_PORT, LD1_PIN, button_state);
      HAL_GPIO_WritePin(LOGIC_ANALYZER_PORT, LOGIC_ANALYZER_PIN, button_state);
    }
  }
} /* end main */
