/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Cedrus VPU driver - H.264 encoder V4L2 interface
 *
 * Copyright (C) 2026 Libre Computer Project
 */

#ifndef _CEDRUS_ENC_H_
#define _CEDRUS_ENC_H_

struct cedrus_dev;

int cedrus_enc_register(struct cedrus_dev *dev);
void cedrus_enc_unregister(struct cedrus_dev *dev);

#endif
