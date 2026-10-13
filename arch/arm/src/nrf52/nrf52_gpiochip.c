/****************************************************************************
 * arch/arm/src/nrf52/nrf52_gpiochip.c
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

#include <errno.h>

#include <nuttx/ioexpander/ioexpander.h>

#include "arm_internal.h"
#include "hardware/nrf52_gpio.h"
#include "nrf52_gpio.h"
#include "nrf52_gpiochip.h"

#ifdef CONFIG_NRF52_GPIOCHIP

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Pin IDs are the port and pin bits of the pinset */

#define GPIOCHIP_PIN_MASK  (GPIO_PORT_MASK | GPIO_PIN_MASK)

#ifdef CONFIG_NRF52_HAVE_PORT1
#  define GPIOCHIP_NPINS   64
#  define GPIOCHIP_NPORTS  2
#else
#  define GPIOCHIP_NPINS   32
#  define GPIOCHIP_NPORTS  1
#endif

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct nrf52_gpiochip_dev_s
{
  FAR const struct ioexpander_ops_s *ops; /* I/O expander vtable */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int nrf52_gpiochip_direction(FAR struct ioexpander_dev_s *dev,
                                    uint8_t pin, int direction);
static int nrf52_gpiochip_option(FAR struct ioexpander_dev_s *dev,
                                 uint8_t pin, int opt, FAR void *val);
static int nrf52_gpiochip_writepin(FAR struct ioexpander_dev_s *dev,
                                   uint8_t pin, bool value);
static int nrf52_gpiochip_readpin(FAR struct ioexpander_dev_s *dev,
                                  uint8_t pin, FAR bool *value);
static int nrf52_gpiochip_readbuf(FAR struct ioexpander_dev_s *dev,
                                  uint8_t pin, FAR bool *value);
#ifdef CONFIG_IOEXPANDER_MULTIPIN
static int nrf52_gpiochip_multiwritepin(FAR struct ioexpander_dev_s *dev,
                                        FAR const uint8_t *pins,
                                        FAR const bool *values, int count);
static int nrf52_gpiochip_multireadpin(FAR struct ioexpander_dev_s *dev,
                                       FAR const uint8_t *pins,
                                       FAR bool *values, int count);
static int nrf52_gpiochip_multireadbuf(FAR struct ioexpander_dev_s *dev,
                                       FAR const uint8_t *pins,
                                       FAR bool *values, int count);
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct ioexpander_ops_s g_nrf52_gpiochip_ops =
{
  nrf52_gpiochip_direction,
  nrf52_gpiochip_option,
  nrf52_gpiochip_writepin,
  nrf52_gpiochip_readpin,
  nrf52_gpiochip_readbuf,
#ifdef CONFIG_IOEXPANDER_MULTIPIN
  nrf52_gpiochip_multiwritepin,
  nrf52_gpiochip_multireadpin,
  nrf52_gpiochip_multireadbuf,
#endif
};

static struct nrf52_gpiochip_dev_s g_nrf52_gpiochip =
{
  &g_nrf52_gpiochip_ops,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nrf52_gpiochip_reg
 *
 * Description:
 *   Return the address of a port register for a pin ID.
 *
 ****************************************************************************/

static uint32_t nrf52_gpiochip_reg(uint8_t pin, uint32_t offset)
{
#ifdef CONFIG_NRF52_HAVE_PORT1
  if (GPIO_PORT_DECODE(pin) != 0)
    {
      return NRF52_GPIO_P1_BASE + offset;
    }
#endif

  return NRF52_GPIO_P0_BASE + offset;
}

/****************************************************************************
 * Name: nrf52_gpiochip_multiread
 *
 * Description:
 *   Read each port register once and pick the pin levels from it.
 *
 ****************************************************************************/

static int nrf52_gpiochip_multiread(FAR const uint8_t *pins,
                                    FAR bool *values, int count,
                                    uint32_t offset)
{
  uint32_t regval[GPIOCHIP_NPORTS];
  int port;
  int i;

  for (port = 0; port < GPIOCHIP_NPORTS; port++)
    {
      regval[port] = getreg32(nrf52_gpiochip_reg(port << GPIO_PORT_SHIFT,
                                                 offset));
    }

  for (i = 0; i < count; i++)
    {
      if (pins[i] >= GPIOCHIP_NPINS)
        {
          return -EINVAL;
        }

      values[i] = (regval[GPIO_PORT_DECODE(pins[i])] >>
                   GPIO_PIN_DECODE(pins[i])) & 1;
    }

  return OK;
}

/****************************************************************************
 * Name: nrf52_gpiochip_direction
 ****************************************************************************/

static int nrf52_gpiochip_direction(FAR struct ioexpander_dev_s *dev,
                                    uint8_t pin, int direction)
{
  nrf52_pinset_t pinset = pin & GPIOCHIP_PIN_MASK;

  if (pin >= GPIOCHIP_NPINS)
    {
      return -EINVAL;
    }

  switch (direction)
    {
      case IOEXPANDER_DIRECTION_IN:
        pinset |= GPIO_INPUT;
        break;

      case IOEXPANDER_DIRECTION_IN_PULLUP:
        pinset |= GPIO_INPUT | GPIO_PULLUP;
        break;

      case IOEXPANDER_DIRECTION_IN_PULLDOWN:
        pinset |= GPIO_INPUT | GPIO_PULLDOWN;
        break;

      case IOEXPANDER_DIRECTION_OUT:

        /* Keep the level the output register holds */

        if ((getreg32(nrf52_gpiochip_reg(pin, NRF52_GPIO_OUT_OFFSET)) >>
             GPIO_PIN_DECODE(pin)) & 1)
          {
            pinset |= GPIO_VALUE_ONE;
          }

        pinset |= GPIO_OUTPUT;
        break;

      default:
        return -ENOTSUP;
    }

  return nrf52_gpio_config(pinset);
}

/****************************************************************************
 * Name: nrf52_gpiochip_option
 ****************************************************************************/

static int nrf52_gpiochip_option(FAR struct ioexpander_dev_s *dev,
                                 uint8_t pin, int opt, FAR void *val)
{
  return -ENOTSUP;
}

/****************************************************************************
 * Name: nrf52_gpiochip_writepin
 ****************************************************************************/

static int nrf52_gpiochip_writepin(FAR struct ioexpander_dev_s *dev,
                                   uint8_t pin, bool value)
{
  if (pin >= GPIOCHIP_NPINS)
    {
      return -EINVAL;
    }

  putreg32(1u << GPIO_PIN_DECODE(pin),
           nrf52_gpiochip_reg(pin, value ? NRF52_GPIO_OUTSET_OFFSET :
                                           NRF52_GPIO_OUTCLR_OFFSET));
  return OK;
}

/****************************************************************************
 * Name: nrf52_gpiochip_readpin
 ****************************************************************************/

static int nrf52_gpiochip_readpin(FAR struct ioexpander_dev_s *dev,
                                  uint8_t pin, FAR bool *value)
{
  if (pin >= GPIOCHIP_NPINS)
    {
      return -EINVAL;
    }

  *value = (getreg32(nrf52_gpiochip_reg(pin, NRF52_GPIO_IN_OFFSET)) >>
            GPIO_PIN_DECODE(pin)) & 1;
  return OK;
}

/****************************************************************************
 * Name: nrf52_gpiochip_readbuf
 ****************************************************************************/

static int nrf52_gpiochip_readbuf(FAR struct ioexpander_dev_s *dev,
                                  uint8_t pin, FAR bool *value)
{
  if (pin >= GPIOCHIP_NPINS)
    {
      return -EINVAL;
    }

  *value = (getreg32(nrf52_gpiochip_reg(pin, NRF52_GPIO_OUT_OFFSET)) >>
            GPIO_PIN_DECODE(pin)) & 1;
  return OK;
}

#ifdef CONFIG_IOEXPANDER_MULTIPIN

/****************************************************************************
 * Name: nrf52_gpiochip_multiwritepin
 ****************************************************************************/

static int nrf52_gpiochip_multiwritepin(FAR struct ioexpander_dev_s *dev,
                                        FAR const uint8_t *pins,
                                        FAR const bool *values, int count)
{
  uint32_t set[GPIOCHIP_NPORTS] =
  {
    0
  };

  uint32_t clr[GPIOCHIP_NPORTS] =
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

      if (values[i])
        {
          set[GPIO_PORT_DECODE(pins[i])] |= 1u << GPIO_PIN_DECODE(pins[i]);
        }
      else
        {
          clr[GPIO_PORT_DECODE(pins[i])] |= 1u << GPIO_PIN_DECODE(pins[i]);
        }
    }

  for (port = 0; port < GPIOCHIP_NPORTS; port++)
    {
      if (set[port] != 0)
        {
          putreg32(set[port], nrf52_gpiochip_reg(port << GPIO_PORT_SHIFT,
                                                 NRF52_GPIO_OUTSET_OFFSET));
        }

      if (clr[port] != 0)
        {
          putreg32(clr[port], nrf52_gpiochip_reg(port << GPIO_PORT_SHIFT,
                                                 NRF52_GPIO_OUTCLR_OFFSET));
        }
    }

  return OK;
}

/****************************************************************************
 * Name: nrf52_gpiochip_multireadpin
 ****************************************************************************/

static int nrf52_gpiochip_multireadpin(FAR struct ioexpander_dev_s *dev,
                                       FAR const uint8_t *pins,
                                       FAR bool *values, int count)
{
  return nrf52_gpiochip_multiread(pins, values, count,
                                  NRF52_GPIO_IN_OFFSET);
}

/****************************************************************************
 * Name: nrf52_gpiochip_multireadbuf
 ****************************************************************************/

static int nrf52_gpiochip_multireadbuf(FAR struct ioexpander_dev_s *dev,
                                       FAR const uint8_t *pins,
                                       FAR bool *values, int count)
{
  return nrf52_gpiochip_multiread(pins, values, count,
                                  NRF52_GPIO_OUT_OFFSET);
}

#endif /* CONFIG_IOEXPANDER_MULTIPIN */

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: nrf52_gpiochip_initialize
 *
 * Description:
 *   Return the on-chip GPIO ports as an I/O expander.
 *
 ****************************************************************************/

FAR struct ioexpander_dev_s *nrf52_gpiochip_initialize(void)
{
  return (FAR struct ioexpander_dev_s *)&g_nrf52_gpiochip;
}

#endif /* CONFIG_NRF52_GPIOCHIP */
