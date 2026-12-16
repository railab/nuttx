/****************************************************************************
 * boards/arm/stm32c0/nucleo-c071rb/src/stm32_spi.c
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

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/debug.h>
#include <nuttx/spi/spi.h>

#include <arch/board/board.h>

#include "stm32_gpio.h"
#include "stm32_spi.h"
#include "nucleo-c071rb.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* SPI1 SCK is PA5, which also drives LD1 */

#if defined(CONFIG_STM32_SPI1) && \
    (defined(CONFIG_ARCH_LEDS) || defined(CONFIG_USERLED_LOWER))
#  error "PA5 is SPI1 SCK and LD1: disable ARCH_LEDS and USERLED_LOWER"
#endif

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifdef CONFIG_STM32_SPI1
struct spi_dev_s *g_spi1;
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_spidev_initialize
 *
 * Description:
 *   Configure the SPI chip selects and initialize the SPI buses.
 *
 ****************************************************************************/

void stm32_spidev_initialize(void)
{
#ifdef CONFIG_IOEXPANDER_ISO8200AQ
  stm32_configgpio(GPIO_ISO8200AQ_CS);
#endif

#ifdef CONFIG_STM32_SPI1
  g_spi1 = stm32_spibus_initialize(1);
  if (g_spi1 == NULL)
    {
      spierr("ERROR: Failed to initialize SPI1\n");
    }
#endif
}

/****************************************************************************
 * Name: stm32_spi1select and stm32_spi1status
 *
 * Description:
 *   Chip select and status of the devices on SPI1.
 *
 ****************************************************************************/

#ifdef CONFIG_STM32_SPI1
void stm32_spi1select(struct spi_dev_s *dev, uint32_t devid,
                      bool selected)
{
#ifdef CONFIG_IOEXPANDER_ISO8200AQ
  if (devid == SPIDEV_EXPANDER(0))
    {
      stm32_gpiowrite(GPIO_ISO8200AQ_CS, !selected);
    }
#endif
}

uint8_t stm32_spi1status(struct spi_dev_s *dev, uint32_t devid)
{
  return 0;
}
#endif
