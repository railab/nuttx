/****************************************************************************
 * arch/arm/src/common/stm32/stm32_gpiochip.c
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

#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <sys/param.h>

#include <nuttx/ioexpander/ioexpander.h>
#include <nuttx/spinlock.h>

#include "arm_internal.h"
#include "chip.h"
#include "stm32.h"
#include "stm32_gpiochip.h"

#ifdef CONFIG_STM32_GPIOCHIP

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* One port per g_gpiobase entry; its size macro differs between families */

#define GPIOCHIP_NPORTS    ((int)nitems(g_gpiobase))

/* Pin settings.  Outputs use the lowest output speed: speed bits 0 on all
 * families but the F1, where the mode field holds the speed and 0 is input.
 */

#ifdef CONFIG_STM32_STM32F10XX
#  define GPIOCHIP_FLOAT     (GPIO_CNF_INFLOAT | GPIO_MODE_INPUT)
#  define GPIOCHIP_PULLUP    (GPIO_CNF_INPULLUP | GPIO_MODE_INPUT)
#  define GPIOCHIP_PULLDOWN  (GPIO_CNF_INPULLDWN | GPIO_MODE_INPUT)
#  define GPIOCHIP_PUSHPULL  (GPIO_CNF_OUTPP | GPIO_MODE_2MHz)
#  define GPIOCHIP_OPENDRAIN (GPIO_CNF_OUTOD | GPIO_MODE_2MHz)
#else
#  define GPIOCHIP_FLOAT     GPIO_FLOAT
#  define GPIOCHIP_PULLUP    GPIO_PULLUP
#  define GPIOCHIP_PULLDOWN  GPIO_PULLDOWN
#  define GPIOCHIP_PUSHPULL  GPIO_PUSHPULL
#  define GPIOCHIP_OPENDRAIN GPIO_OPENDRAIN
#endif

/* Pin IDs: 16 per port, GPIOA first, in a uint8_t */

#define GPIOCHIP_NPINS     (GPIOCHIP_NPORTS * 16)
#define GPIOCHIP_PORT(id)  ((id) >> 4)
#define GPIOCHIP_PIN(id)   ((id) & 15)

static_assert(nitems(g_gpiobase) <= 16, "Pin IDs do not fit in uint8_t");

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct stm32_gpiochip_dev_s
{
  const struct ioexpander_ops_s *ops; /* I/O expander vtable */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int stm32_gpiochip_direction(struct ioexpander_dev_s *dev,
                                    uint8_t pin, int direction);
static int stm32_gpiochip_option(struct ioexpander_dev_s *dev,
                                 uint8_t pin, int opt, void *val);
static int stm32_gpiochip_writepin(struct ioexpander_dev_s *dev,
                                   uint8_t pin, bool value);
static int stm32_gpiochip_readpin(struct ioexpander_dev_s *dev,
                                  uint8_t pin, bool *value);
static int stm32_gpiochip_readbuf(struct ioexpander_dev_s *dev,
                                  uint8_t pin, bool *value);
#ifdef CONFIG_IOEXPANDER_MULTIPIN
static int stm32_gpiochip_multiwritepin(struct ioexpander_dev_s *dev,
                                        const uint8_t *pins,
                                        const bool *values, int count);
static int stm32_gpiochip_multireadpin(struct ioexpander_dev_s *dev,
                                       const uint8_t *pins,
                                       bool *values, int count);
static int stm32_gpiochip_multireadbuf(struct ioexpander_dev_s *dev,
                                       const uint8_t *pins,
                                       bool *values, int count);
#endif
static int stm32_gpiochip_toggle(struct ioexpander_dev_s *dev,
                                 uint8_t pin, bool *value);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct ioexpander_ops_s g_stm32_gpiochip_ops =
{
  stm32_gpiochip_direction,
  stm32_gpiochip_option,
  stm32_gpiochip_writepin,
  stm32_gpiochip_readpin,
  stm32_gpiochip_readbuf,
#ifdef CONFIG_IOEXPANDER_MULTIPIN
  stm32_gpiochip_multiwritepin,
  stm32_gpiochip_multireadpin,
  stm32_gpiochip_multireadbuf,
#endif
#ifdef CONFIG_IOEXPANDER_INT_ENABLE
  NULL,
  NULL,
#endif
#ifdef CONFIG_IOEXPANDER_PWM
  NULL,
#endif
  stm32_gpiochip_toggle,
};

static struct stm32_gpiochip_dev_s g_stm32_gpiochip =
{
  &g_stm32_gpiochip_ops,
};

/* Makes toggle a read-modify-write that no other toggle interrupts */

static spinlock_t g_stm32_gpiochip_lock = SP_UNLOCKED;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_gpiochip_pinset
 *
 * Description:
 *   The port and pin bits of the pinset of a pin ID.
 *
 ****************************************************************************/

static uint32_t stm32_gpiochip_pinset(uint8_t pin)
{
  return ((uint32_t)GPIOCHIP_PORT(pin) << GPIO_PORT_SHIFT) |
         ((uint32_t)GPIOCHIP_PIN(pin) << GPIO_PIN_SHIFT);
}

/****************************************************************************
 * Name: stm32_gpiochip_read
 *
 * Description:
 *   One pin from a data register of its port (IDR or ODR).
 *
 ****************************************************************************/

static int stm32_gpiochip_read(uint8_t pin, bool *value,
                               uint32_t offset)
{
  if (pin >= GPIOCHIP_NPINS)
    {
      return -EINVAL;
    }

  *value = (getreg32(g_gpiobase[GPIOCHIP_PORT(pin)] + offset) >>
            GPIOCHIP_PIN(pin)) & 1;
  return OK;
}

#ifdef CONFIG_IOEXPANDER_MULTIPIN

/****************************************************************************
 * Name: stm32_gpiochip_multiread
 *
 * Description:
 *   Read the data register of each port that has a pin in the list once,
 *   and pick the pin levels from it: the pins of one port are sampled at
 *   the same instant.
 *
 ****************************************************************************/

static int stm32_gpiochip_multiread(const uint8_t *pins,
                                    bool *values, int count,
                                    uint32_t offset)
{
  uint32_t regval[GPIOCHIP_NPORTS];
  uint32_t have = 0;
  int port;
  int i;

  for (i = 0; i < count; i++)
    {
      if (pins[i] >= GPIOCHIP_NPINS)
        {
          return -EINVAL;
        }

      port = GPIOCHIP_PORT(pins[i]);
      if ((have & (1u << port)) == 0)
        {
          regval[port] = getreg32(g_gpiobase[port] + offset);
          have        |= 1u << port;
        }

      values[i] = (regval[port] >> GPIOCHIP_PIN(pins[i])) & 1;
    }

  return OK;
}

#endif /* CONFIG_IOEXPANDER_MULTIPIN */

/****************************************************************************
 * Name: stm32_gpiochip_direction
 ****************************************************************************/

static int stm32_gpiochip_direction(struct ioexpander_dev_s *dev,
                                    uint8_t pin, int direction)
{
  uint32_t pinset;

  if (pin >= GPIOCHIP_NPINS)
    {
      return -EINVAL;
    }

  pinset = stm32_gpiochip_pinset(pin);

  switch (direction)
    {
      case IOEXPANDER_DIRECTION_IN:
        pinset |= GPIO_INPUT | GPIOCHIP_FLOAT;
        break;

      case IOEXPANDER_DIRECTION_IN_PULLUP:
        pinset |= GPIO_INPUT | GPIOCHIP_PULLUP;
        break;

      case IOEXPANDER_DIRECTION_IN_PULLDOWN:
        pinset |= GPIO_INPUT | GPIOCHIP_PULLDOWN;
        break;

      case IOEXPANDER_DIRECTION_OUT:
      case IOEXPANDER_DIRECTION_OUT_OPENDRAIN:

        /* The level the pin drives is the one its output register holds:
         * a pin that was written before it is made an output starts at
         * that level, a pin that was not starts low.
         */

        if ((getreg32(g_gpiobase[GPIOCHIP_PORT(pin)] +
                      STM32_GPIO_ODR_OFFSET) >> GPIOCHIP_PIN(pin)) & 1)
          {
            pinset |= GPIO_OUTPUT_SET;
          }
        else
          {
            pinset |= GPIO_OUTPUT_CLEAR;
          }

        pinset |= GPIO_OUTPUT;
        pinset |= direction == IOEXPANDER_DIRECTION_OUT ?
                  GPIOCHIP_PUSHPULL : GPIOCHIP_OPENDRAIN;
        break;

      default:
        return -ENOTSUP;
    }

  return stm32_configgpio(pinset);
}

/****************************************************************************
 * Name: stm32_gpiochip_option
 ****************************************************************************/

static int stm32_gpiochip_option(struct ioexpander_dev_s *dev,
                                 uint8_t pin, int opt, void *val)
{
  return -ENOTSUP;
}

/****************************************************************************
 * Name: stm32_gpiochip_writepin
 ****************************************************************************/

static int stm32_gpiochip_writepin(struct ioexpander_dev_s *dev,
                                   uint8_t pin, bool value)
{
  if (pin >= GPIOCHIP_NPINS)
    {
      return -EINVAL;
    }

  /* BSRR: the low half sets, the high half resets; no read-modify-write */

  putreg32(1u << (GPIOCHIP_PIN(pin) + (value ? 0 : 16)),
           g_gpiobase[GPIOCHIP_PORT(pin)] + STM32_GPIO_BSRR_OFFSET);
  return OK;
}

/****************************************************************************
 * Name: stm32_gpiochip_readpin
 ****************************************************************************/

static int stm32_gpiochip_readpin(struct ioexpander_dev_s *dev,
                                  uint8_t pin, bool *value)
{
  return stm32_gpiochip_read(pin, value, STM32_GPIO_IDR_OFFSET);
}

/****************************************************************************
 * Name: stm32_gpiochip_readbuf
 ****************************************************************************/

static int stm32_gpiochip_readbuf(struct ioexpander_dev_s *dev,
                                  uint8_t pin, bool *value)
{
  return stm32_gpiochip_read(pin, value, STM32_GPIO_ODR_OFFSET);
}

#ifdef CONFIG_IOEXPANDER_MULTIPIN

/****************************************************************************
 * Name: stm32_gpiochip_multiwritepin
 ****************************************************************************/

static int stm32_gpiochip_multiwritepin(struct ioexpander_dev_s *dev,
                                        const uint8_t *pins,
                                        const bool *values, int count)
{
  uint32_t bsrr[GPIOCHIP_NPORTS] =
  {
    0
  };

  int port;
  int i;

  for (i = 0; i < count; i++)
    {
      if (pins[i] >= GPIOCHIP_NPINS)
        {
          return -EINVAL;
        }

      bsrr[GPIOCHIP_PORT(pins[i])] |=
        1u << (GPIOCHIP_PIN(pins[i]) + (values[i] ? 0 : 16));
    }

  /* One write per port: its pins change at the same instant */

  for (port = 0; port < GPIOCHIP_NPORTS; port++)
    {
      if (bsrr[port] != 0)
        {
          putreg32(bsrr[port], g_gpiobase[port] + STM32_GPIO_BSRR_OFFSET);
        }
    }

  return OK;
}

/****************************************************************************
 * Name: stm32_gpiochip_multireadpin
 ****************************************************************************/

static int stm32_gpiochip_multireadpin(struct ioexpander_dev_s *dev,
                                       const uint8_t *pins,
                                       bool *values, int count)
{
  return stm32_gpiochip_multiread(pins, values, count,
                                  STM32_GPIO_IDR_OFFSET);
}

/****************************************************************************
 * Name: stm32_gpiochip_multireadbuf
 ****************************************************************************/

static int stm32_gpiochip_multireadbuf(struct ioexpander_dev_s *dev,
                                       const uint8_t *pins,
                                       bool *values, int count)
{
  return stm32_gpiochip_multiread(pins, values, count,
                                  STM32_GPIO_ODR_OFFSET);
}

#endif /* CONFIG_IOEXPANDER_MULTIPIN */

/****************************************************************************
 * Name: stm32_gpiochip_toggle
 ****************************************************************************/

static int stm32_gpiochip_toggle(struct ioexpander_dev_s *dev,
                                 uint8_t pin, bool *value)
{
  irqstate_t flags;
  bool level;

  if (pin >= GPIOCHIP_NPINS)
    {
      return -EINVAL;
    }

  flags = spin_lock_irqsave(&g_stm32_gpiochip_lock);
  level = !((getreg32(g_gpiobase[GPIOCHIP_PORT(pin)] +
                      STM32_GPIO_ODR_OFFSET) >> GPIOCHIP_PIN(pin)) & 1);
  putreg32(1u << (GPIOCHIP_PIN(pin) + (level ? 0 : 16)),
           g_gpiobase[GPIOCHIP_PORT(pin)] + STM32_GPIO_BSRR_OFFSET);
  spin_unlock_irqrestore(&g_stm32_gpiochip_lock, flags);

  if (value != NULL)
    {
      *value = level;
    }

  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_gpiochip_initialize
 *
 * Description:
 *   Return the on-chip GPIO ports as an I/O expander.
 *
 ****************************************************************************/

struct ioexpander_dev_s *stm32_gpiochip_initialize(void)
{
  return (struct ioexpander_dev_s *)&g_stm32_gpiochip;
}

#endif /* CONFIG_STM32_GPIOCHIP */
