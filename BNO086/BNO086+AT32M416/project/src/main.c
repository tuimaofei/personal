/* add user code begin Header */
/**
  **************************************************************************
  * @file     main.c
  * @brief    main program
  **************************************************************************
  * Copyright (c) 2025, Artery Technology, All rights reserved.
  *
  * The software Board Support Package (BSP) that is made available to
  * download from Artery official website is the copyrighted work of Artery.
  * Artery authorizes customers to use, copy, and distribute the BSP
  * software and its related documentation for the purpose of design and
  * development in conjunction with Artery microcontrollers. Use of the
  * software is governed by this copyright notice and the following disclaimer.
  *
  * THIS SOFTWARE IS PROVIDED ON "AS IS" BASIS WITHOUT WARRANTIES,
  * GUARANTEES OR REPRESENTATIONS OF ANY KIND. ARTERY EXPRESSLY DISCLAIMS,
  * TO THE FULLEST EXTENT PERMITTED BY LAW, ALL EXPRESS, IMPLIED OR
  * STATUTORY OR OTHER WARRANTIES, GUARANTEES OR REPRESENTATIONS,
  * INCLUDING BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY,
  * FITNESS FOR A PARTICULAR PURPOSE, OR NON-INFRINGEMENT.
  *
  **************************************************************************
  */
/* add user code end Header */

/* Includes ------------------------------------------------------------------*/
#include "at32m412_416_wk_config.h"
#include "wk_spi.h"
#include "wk_usart.h"
#include "wk_wdt.h"
#include "wk_gpio.h"
#include "wk_system.h"
#include "bno086.h"
#include "vofa.h"

/* private includes ----------------------------------------------------------*/
/* add user code begin private includes */

/* add user code end private includes */

/* private typedef -----------------------------------------------------------*/
/* add user code begin private typedef */

/* add user code end private typedef */

/* private define ------------------------------------------------------------*/
/* add user code begin private define */

/* add user code end private define */

/* private macro -------------------------------------------------------------*/
/* add user code begin private macro */

/* add user code end private macro */

/* private variables ---------------------------------------------------------*/
/* add user code begin private variables */

/* add user code end private variables */

/* private function prototypes --------------------------------------------*/
/* add user code begin function prototypes */

/* add user code end function prototypes */

/* private user code ---------------------------------------------------------*/
/* add user code begin 0 */
#define BNO086_Q14_TO_FLOAT(raw)         ((float)(raw) / 16384.0f)

static void vofa_send_rotation(const bno086_rotation_vector_t *rotation)
{
  vofa_data(4U,
            BNO086_Q14_TO_FLOAT(rotation->q0),
            BNO086_Q14_TO_FLOAT(rotation->q1),
            BNO086_Q14_TO_FLOAT(rotation->q2),
            BNO086_Q14_TO_FLOAT(rotation->q3));
}

bno086_rotation_vector_t rotation;
uint8_t bno_ready;
uint16_t led_tick_ms = 0U;
/* add user code end 0 */

/**
  * @brief main function.
  * @param  none
  * @retval none
  */
int main(void)
{
  /* add user code begin 1 */

  /* add user code end 1 */

  /* system clock config. */
  wk_system_clock_config();

  /* config periph clock. */
  wk_periph_clock_config();

  /* nvic config. */
  wk_nvic_config();

  /* timebase config for
     void wk_delay_us(uint32_t delay);
     void wk_delay_ms(uint32_t delay); */
  wk_timebase_init();

  /* init gpio function. */
  wk_gpio_config();

  /* init usart1 function. */
  wk_usart1_init();

  /* init spi1 function. */
  wk_spi1_init();

  /* init wdt function. */
  wk_wdt_init();

  /* add user code begin 2 */
  bno_ready = bno086_init();

  /* add user code end 2 */

  while(1)
  {
    /* add user code begin 3 */
		
		bno086_set_feature(0x05U, 20000U);
//    if(!bno_ready)
//    {
//      wk_delay_ms(1000);
//      bno_ready = bno086_init();
//    }
//    else if(bno086_read_rotation_vector(&rotation))
//    {
//      vofa_send_rotation(&rotation);
//    }

    wk_delay_ms(1);
    led_tick_ms++;
    if(led_tick_ms >= 1000U)
    {
      led_tick_ms = 0U;
      gpio_bits_toggle(GPIOB, GPIO_PINS_5);
    }

    /* add user code end 3 */
  }
}

  /* add user code begin 4 */

  /* add user code end 4 */
