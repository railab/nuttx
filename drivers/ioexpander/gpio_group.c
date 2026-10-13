/****************************************************************************
 * drivers/ioexpander/gpio_group.c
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

#include <sys/types.h>
#include <assert.h>
#include <errno.h>
#include <string.h>

#include <nuttx/fs/fs.h>
#include <nuttx/kmalloc.h>
#include <nuttx/ioexpander/ioexpander.h>
#include <nuttx/ioexpander/gpio_group.h>

#ifdef CONFIG_GPIO_GROUP

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* GPIO group device state.  It does not change after registration, so the
 * driver takes no lock: the lower half serializes its own accesses.
 */

struct gpio_group_dev_s
{
  FAR struct ioexpander_dev_s *ioe;    /* I/O expander that owns the pins */
  bool output;                         /* Group is an output group */
  uint8_t npins;                       /* Number of pins in the group */
  uint8_t pins[GPIO_GROUP_MAXPINS];    /* I/O expander pin IDs */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static ssize_t gpio_group_read(FAR struct file *filep, FAR char *buffer,
                               size_t buflen);
static ssize_t gpio_group_write(FAR struct file *filep,
                                FAR const char *buffer, size_t buflen);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_gpio_group_ops =
{
  NULL,             /* open */
  NULL,             /* close */
  gpio_group_read,  /* read */
  gpio_group_write, /* write */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gpio_group_read
 *
 * Description:
 *   Read all pins of the group into one uint32_t, bit i from pins[i].
 *
 ****************************************************************************/

static ssize_t gpio_group_read(FAR struct file *filep, FAR char *buffer,
                               size_t buflen)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct gpio_group_dev_s *priv = inode->i_private;
  bool values[GPIO_GROUP_MAXPINS];
  uint32_t bits = 0;
  int ret;
  int i;

  if (buflen < sizeof(bits))
    {
      return -EINVAL;
    }

  ret = IOEXP_MULTIREADPIN(priv->ioe, priv->pins, values, priv->npins);
  if (ret < 0)
    {
      return ret;
    }

  for (i = 0; i < priv->npins; i++)
    {
      bits |= (uint32_t)values[i] << i;
    }

  memcpy(buffer, &bits, sizeof(bits));
  return sizeof(bits);
}

/****************************************************************************
 * Name: gpio_group_write
 *
 * Description:
 *   Drive all pins of the group from one uint32_t, bit i to pins[i].
 *
 ****************************************************************************/

static ssize_t gpio_group_write(FAR struct file *filep,
                                FAR const char *buffer, size_t buflen)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct gpio_group_dev_s *priv = inode->i_private;
  bool values[GPIO_GROUP_MAXPINS];
  uint32_t bits;
  int ret;
  int i;

  if (!priv->output)
    {
      return -EACCES;
    }

  if (buflen < sizeof(bits))
    {
      return -EINVAL;
    }

  memcpy(&bits, buffer, sizeof(bits));

  for (i = 0; i < priv->npins; i++)
    {
      values[i] = (bits >> i) & 1;
    }

  ret = IOEXP_MULTIWRITEPIN(priv->ioe, priv->pins, values, priv->npins);
  return ret < 0 ? ret : sizeof(bits);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: gpio_group_register
 *
 * Description:
 *   Register a character driver that accesses a fixed group of I/O
 *   expander pins at once.
 *
 ****************************************************************************/

int gpio_group_register(FAR struct ioexpander_dev_s *ioe,
                        FAR const uint8_t *pins, uint8_t npins,
                        int direction, FAR const char *path)
{
  FAR struct gpio_group_dev_s *priv;
  bool output;
  int ret;
  int i;

  DEBUGASSERT(ioe != NULL && pins != NULL && path != NULL);

  if (npins == 0 || npins > GPIO_GROUP_MAXPINS)
    {
      return -EINVAL;
    }

  switch (direction)
    {
      case IOEXPANDER_DIRECTION_IN:
      case IOEXPANDER_DIRECTION_IN_PULLUP:
      case IOEXPANDER_DIRECTION_IN_PULLDOWN:
        output = false;
        break;

      case IOEXPANDER_DIRECTION_OUT:
      case IOEXPANDER_DIRECTION_OUT_OPENDRAIN:
        output = true;
        break;

      default:
        return -EINVAL;
    }

  /* A group is always accessed with one multi-pin call */

  if (ioe->ops->ioe_multireadpin == NULL ||
      (output && ioe->ops->ioe_multiwritepin == NULL))
    {
      return -ENOTSUP;
    }

  priv = kmm_zalloc(sizeof(struct gpio_group_dev_s));
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  priv->ioe    = ioe;
  priv->output = output;
  priv->npins  = npins;
  memcpy(priv->pins, pins, npins);

  for (i = 0; i < npins; i++)
    {
      ret = IOEXP_SETDIRECTION(ioe, pins[i], direction);
      if (ret < 0)
        {
          goto errout;
        }
    }

  ret = register_driver(path, &g_gpio_group_ops, 0666, priv);
  if (ret < 0)
    {
      goto errout;
    }

  return OK;

errout:

  /* Make the pins already set up inputs again */

  while (i-- > 0)
    {
      IOEXP_SETDIRECTION(ioe, pins[i], IOEXPANDER_DIRECTION_IN);
    }

  kmm_free(priv);
  return ret;
}

#endif /* CONFIG_GPIO_GROUP */
