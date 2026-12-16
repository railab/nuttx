/****************************************************************************
 * boards/arm/stm32c0/nucleo-c071rb/src/stm32_bringup.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/debug.h>

#include <sys/types.h>

#ifdef CONFIG_INPUT_BUTTONS
#  include <nuttx/input/buttons.h>
#endif

#ifdef CONFIG_USERLED
#  include <nuttx/leds/userled.h>
#endif

#ifdef CONFIG_SENSORS_QENCODER
#  include "board_qencoder.h"
#endif

#ifdef CONFIG_PWM
#  include "board_pwm.h"
#endif

#ifdef CONFIG_CDCACM
#  include <nuttx/usb/cdcacm.h>
#endif

#ifdef CONFIG_LEDS_LED1642GW
#  include "stm32_led1642gw.h"
#endif

#ifdef CONFIG_IOEXPANDER_ISO8200AQ
#  include <nuttx/ioexpander/iso8200aq.h>
#endif

#ifdef CONFIG_GPIO_GROUP
#  include <nuttx/ioexpander/gpio_group.h>
#endif

#include <arch/board/board.h>

#include "nucleo-c071rb.h"
#include "board_common.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/****************************************************************************
 * Private Data
 ****************************************************************************/

#ifdef CONFIG_IOEXPANDER_ISO8200AQ
/* X-NUCLEO-OUT02A1 (ISO8200AQ) on SPI1 */

static struct iso8200aq_config_s g_iso8200aq_config =
{
  .id        = 0,
  .frequency = 6000000,
};

#ifdef CONFIG_GPIO_GROUP
/* OUT1-OUT8, bit 0 first */

static const uint8_t g_iso8200aq_pins[] =
{
  0, 1, 2, 3, 4, 5, 6, 7
};
#endif
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_bringup
 *
 * Description:
 *   Perform architecture-specific initialization
 *
 *   CONFIG_BOARD_LATE_INITIALIZE=y :
 *     Called from board_late_initialize().
 *
 ****************************************************************************/

int stm32_bringup(void)
{
#if defined(CONFIG_IOEXPANDER_ISO8200AQ) && defined(CONFIG_STM32_SPI1)
  struct ioexpander_dev_s *ioe;
#endif
  int ret;

  /* Initialize the board features common to all STM32 boards */

  ret = stm32_common_initialize();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_common_initialize() failed: %d\n",
             ret);
    }

#if defined(CONFIG_CDCACM) && !defined(CONFIG_CDCACM_CONSOLE)
  /* Register the CDC/ACM device at boot. */

  ret = cdcacm_initialize(0, NULL);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: cdcacm_initialize failed: %d\n", ret);
    }
#endif

#if !defined(CONFIG_ARCH_LEDS) && defined(CONFIG_USERLED_LOWER)
  /* Register the LED driver */

  ret = userled_lower_initialize(LED_DRIVER_PATH);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: userled_lower_initialize() failed: %d\n", ret);
      return ret;
    }
#endif

#ifdef CONFIG_INPUT_BUTTONS
  /* Register the BUTTON driver */

  ret = btn_lower_initialize("/dev/buttons");
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: btn_lower_initialize() failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_ADC
  /* Initialize ADC and register the ADC driver. */

  ret = stm32_adc_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_adc_setup failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_PWM
  /* Initialize PWM and register the PWM device. */

  ret = stm32_pwm_setup();
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: stm32_pwm_setup failed: %d\n", ret);
    }
#endif

#ifdef CONFIG_SENSORS_QENCODER
  /* Initialize and register the qencoder driver - TIM3 */

  ret = board_qencoder_initialize(0, 3);
  if (ret != OK)
    {
      syslog(LOG_ERR,
             "ERROR: Failed to register the qencoder: %d\n",
             ret);
      return ret;
    }
#endif

#if defined(CONFIG_LEDS_LED1642GW) && defined(CONFIG_RGBLED)
  /* Initialize the LED1642GW and register the RGB LEDs (X-NUCLEO-LED16A1) */

  ret = board_led1642gw_initialize(0, BOARD_LED1642GW_NRGBLEDS,
                                   GPIO_LED1642GW_CLK, GPIO_LED1642GW_SDI,
                                   GPIO_LED1642GW_LE);
  if (ret < 0)
    {
      syslog(LOG_ERR, "ERROR: board_led1642gw_initialize failed: %d\n",
             ret);
    }
#endif

#if defined(CONFIG_IOEXPANDER_ISO8200AQ) && defined(CONFIG_STM32_SPI1)
  /* Initialize the ISO8200AQ (X-NUCLEO-OUT02A1) */

  stm32_configgpio(GPIO_ISO8200AQ_OUTEN);
  ioe = iso8200aq_initialize(g_spi1, &g_iso8200aq_config);
  if (ioe == NULL)
    {
      syslog(LOG_ERR, "ERROR: iso8200aq_initialize failed\n");
    }
#ifdef CONFIG_GPIO_GROUP
  else
    {
      /* All 8 outputs are driven with one write() to /dev/gpiogroup0 */

      ret = gpio_group_register(ioe, g_iso8200aq_pins,
                                sizeof(g_iso8200aq_pins),
                                IOEXPANDER_DIRECTION_OUT, "/dev/gpiogroup0");
      if (ret < 0)
        {
          syslog(LOG_ERR, "ERROR: gpio_group_register failed: %d\n", ret);
        }
    }
#endif
#endif

  UNUSED(ret);
  return OK;
}
