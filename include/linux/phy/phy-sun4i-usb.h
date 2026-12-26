/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2015 Hans de Goede <hdegoede@redhat.com>
 */

#ifndef PHY_SUN4I_USB_H_
#define PHY_SUN4I_USB_H_

#include "phy.h"

/**
 * sun4i_usb_phy_set_squelch_detect() - Enable/disable squelch detect
 * @phy: reference to a sun4i usb phy
 * @enabled: whether to enable or disable squelch detect
 */
void sun4i_usb_phy_set_squelch_detect(struct phy *phy, bool enabled);

/**
 * sun4i_usb_phy_set_fixed_role() - Move PHY0's fixed role
 * @phy: reference to a sun4i usb phy (PHY0; others are left as they are)
 * @mode: PHY_MODE_USB_HOST or PHY_MODE_USB_DEVICE
 *
 * For the OTG controller's role switch: after it, a phy_set_mode() to @mode
 * is taken and one to the other role (an HCD's host request on a device
 * port) is ignored.
 */
void sun4i_usb_phy_set_fixed_role(struct phy *phy, enum phy_mode mode);

#endif
