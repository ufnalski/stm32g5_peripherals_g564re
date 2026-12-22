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
#include "mx_fmac1.h"
#include "stm32g5xx_hal_def.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "ssd1306_fonts.h"
#include "ssd1306_mx2.h"
#include "stm32g5xx_hal_exti.h"

/* Private typedef -----------------------------------------------------------*/

/* Private define ------------------------------------------------------------*/

#define VCP_RX_BUFFER_SIZE 64
#define VCP_TX_BUFFER_SIZE 64

#define PLANT_ORDER 2
#define RESPONSE_DATA_LENGTH 200

// H(s) = a / (s^2 + b*s + c)
#define A 1.0f
#define B 0.5f
#define C 1.0f

#define T 0.15f

#define FMAC_TIMEOUT 100

#define SOFTWARE_RESPONSE // for verification/comparison purposes

/* Private macro -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

hal_uart_handle_t *hlpuart1_vcp;
uint8_t VcpTxData[VCP_TX_BUFFER_SIZE];
uint16_t VcpTxDataSize;

float b_2, b_1, b_0;
//------------------
float a_2, a_1, a_0;

float max_abs_a, max_abs_b, max_abs_ab;

int16_t b_2_q15, b_1_q15, b_0_q15;
int16_t a_2_q15, a_1_q15;

int16_t coeff_a[2];
int16_t coeff_b[3];

hal_fmac_handle_t *hfmac_iir;
hal_status_t fmac_status;
hal_fmac_preload_x2_t fmac_coeff_preload;

float x = 0.5;
int16_t x_q15;
int16_t x_preload[3];

float in_minus_0, in_minus_1, in_minus_2;
float out_minus_1, out_minus_2;

float y;
int16_t y_q15;
int16_t y_preload[2];

uint8_t reset_filter_flag = 1;

/* Private functions prototype -----------------------------------------------*/

float IterateResponse(float _excitation);
int16_t float_to_q15(float v_f);
float q15_to_float(int16_t v_q);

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
    ssd1306_WriteString("I want a response", Font_6x8, White);
    ssd1306_SetCursor(50, 32);
    ssd1306_WriteString("from an FMAC.", Font_6x8, White);
    ssd1306_SetCursor(4, 48);
    ssd1306_WriteString("STM32 G5 series", Font_6x8, White);
    ssd1306_UpdateScreen();

    hlpuart1_vcp = mx_lpuart1_uart_gethandle();
    VcpTxDataSize = sprintf((char *)VcpTxData, "\r\nHello from G5 :)\r\n");
    HAL_UART_Transmit(hlpuart1_vcp, VcpTxData, VcpTxDataSize, HAL_MAX_DELAY);

    // Bilinear (Tustin) transform/discretization
    b_2 = A * T * T;
    b_1 = 2 * b_2;
    b_0 = b_2;
    //----------------------
    a_2 = 4 - 2 * B * T + C * T * T;
    a_1 = 2 * C * T * T - 8;
    a_0 = 4 + 2 * B * T + C * T * T;

    // Normalize
    b_0 /= a_0;
    b_1 /= a_0;
    b_2 /= a_0;
    a_1 /= a_0;
    a_2 /= a_0;
    a_0 = 1.0f;

    max_abs_b = fmaxf(fmaxf(fabsf(b_0), fabsf(b_1)), fabsf(b_2));
    max_abs_a = fmaxf(fmaxf(fabsf(a_0), fabsf(a_1)), fabsf(a_2));
    max_abs_ab = fmaxf(max_abs_b, max_abs_a);

    // b_0 /= max_abs_ab;
    // b_1 /= max_abs_ab;
    // b_2 /= max_abs_ab;
    // a_0 /= max_abs_ab;
    // a_1 /= max_abs_ab;
    // a_2 /= max_abs_ab;

    if (max_abs_ab > 2.0f) {
      VcpTxDataSize = sprintf((char *)VcpTxData,
                              "R != 1 --> change your configuration!\r\n");
      HAL_UART_Transmit(hlpuart1_vcp, VcpTxData, VcpTxDataSize, HAL_MAX_DELAY);
    }

    // Prepare Q1.15 for FMAC
    b_0_q15 = float_to_q15(b_0 / 2.0f);
    b_1_q15 = float_to_q15(b_1 / 2.0f);
    b_2_q15 = float_to_q15(b_2 / 2.0f);
    a_1_q15 = float_to_q15(-a_1 / 2.0f);
    a_2_q15 = float_to_q15(-a_2 / 2.0f);

    coeff_b[0] = b_0_q15;
    coeff_b[1] = b_1_q15;
    coeff_b[2] = b_2_q15;
    coeff_a[0] = a_1_q15;
    coeff_a[1] = a_2_q15;

    hfmac_iir = mx_fmac1_gethandle();
    x_q15 = float_to_q15(x);

    VcpTxDataSize =
        sprintf((char *)VcpTxData, "b_0 = %02f; b_1 = %02f; b_2 = %02f\r\n",
                b_0, b_1, b_2);
    HAL_UART_Transmit(hlpuart1_vcp, VcpTxData, VcpTxDataSize, HAL_MAX_DELAY);
    VcpTxDataSize =
        sprintf((char *)VcpTxData, "a_0 = %02f; a_1 = %02f; a_2 = %02f\r\n",
                a_0, a_1, a_2);
    HAL_UART_Transmit(hlpuart1_vcp, VcpTxData, VcpTxDataSize, HAL_MAX_DELAY);

    while (1) {

      if (reset_filter_flag == 1) {
        reset_filter_flag = 0;

        // Software IIR filter
        in_minus_0 = 0;
        in_minus_1 = 0;
        in_minus_2 = 0;
        out_minus_1 = 0;
        out_minus_2 = 0;

        // Hardware IIR filter (FMAC)
        fmac_status = HAL_FMAC_StopFilter(hfmac_iir);
        fmac_coeff_preload.coeff_a_size_half_word = 2;
        fmac_coeff_preload.coeff_b_size_half_word = 3;
        fmac_coeff_preload.p_coeff_a = coeff_a;
        fmac_coeff_preload.p_coeff_b = coeff_b;
        fmac_status = HAL_FMAC_PreloadX2(hfmac_iir, &fmac_coeff_preload);
        y_preload[0] = float_to_q15(0.0f);
        y_preload[1] = float_to_q15(0.0f);
        fmac_status = HAL_FMAC_PreloadY(hfmac_iir, y_preload, 2);
        x_preload[0] = float_to_q15(0.0f);
        x_preload[1] = float_to_q15(0.0f);
        x_preload[2] = float_to_q15(0.0f);
        fmac_status = HAL_FMAC_PreloadX1(hfmac_iir, x_preload, 3);

        fmac_status = HAL_FMAC_StartFilterIIR(hfmac_iir, 3, 2, 1,
                                              HAL_FMAC_OPT_IT_FILTER_NONE);
      }

      // Hardware FMAC
      fmac_status = HAL_FMAC_WriteX1(hfmac_iir, &x_q15, 1, HAL_MAX_DELAY);
      fmac_status = HAL_FMAC_ReadY(hfmac_iir, &y_q15, 1, FMAC_TIMEOUT);

      // https: // serialplotter.io/
#ifdef SOFTWARE_RESPONSE
      VcpTxDataSize = sprintf((char *)VcpTxData,
                              "Core (SW) response: %02f, FMAC (HW) response: %02f\r\n",
                              IterateResponse(x), q15_to_float(y_q15));
      HAL_UART_Transmit(hlpuart1_vcp, VcpTxData, VcpTxDataSize, HAL_MAX_DELAY);
#else
      VcpTxDataSize = sprintf((char *)VcpTxData, "FMAC response: %02f\r\n",
                              q15_to_float(y_q15));
      HAL_UART_Transmit(hlpuart1_vcp, VcpTxData, VcpTxDataSize, HAL_MAX_DELAY);
#endif

      HAL_Delay(1000.0f * T);
    }
  }
} /* end main */

int16_t float_to_q15(float v_f) {
  float q15 = roundf(v_f * 32768.0f); // 2^15
  if (q15 >= 32767.0f) {
    return INT16_MAX; // 32767 (~0.9999695)
  }
  if (q15 <= -32768.0f) {
    return INT16_MIN; // -32768 (-1.0)
  }
  return (int16_t)q15;
}

float q15_to_float(int16_t v_q) { return (float)v_q / 32768.0f; }

void HAL_EXTI_TriggerCallback(hal_exti_handle_t *hexti,
                              hal_exti_trigger_t trigger) {
  if ((hexti->line == HAL_EXTI_LINE_13) &&
      (trigger == HAL_EXTI_TRIGGER_RISING)) {
    reset_filter_flag = 1;
  }
}

float IterateResponse(float _excitation) {
  float _response = b_2 * in_minus_2 + b_1 * in_minus_1 + b_0 * in_minus_0 -
                    a_2 * out_minus_2 - a_1 * out_minus_1;
  out_minus_2 = out_minus_1;
  out_minus_1 = _response;
  in_minus_2 = in_minus_1;
  in_minus_1 = in_minus_0;
  in_minus_0 = _excitation;
  return _response;
}
