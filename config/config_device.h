/*
 *----------------------------------------------------------------------
 *    Device Driver for μT-Kernel 3.00.05
 *
 *    Copyright (C) 2020-2021 by Ken Sakamura.
 *    This software is distributed under the T-License 2.2.
 *----------------------------------------------------------------------
 *
 *    Released by TRON Forum(http://www.tron.org) at 2021/11.
 *
 *----------------------------------------------------------------------
 */


/*
 *	config_device.h
 *	Device configuration definition
 */

#ifndef	__DEV_CONFIG_H__
#define	__DEV_CONFIG_H__

/* ------------------------------------------------------------------------ */
/* Device usage settings
 *	1: Use   0: Do not use
 */

#include "robot_hardware.h"
#define DEVCNF_USE_SER (!ROBOT_ENCODERS_ENABLED) /* GP0/GP1 are encoder inputs */
#define DEVCNF_USE_ADC (!ROBOT_ENCODERS_ENABLED) /* GP26/GP27 are encoder inputs */
#define DEVCNF_USE_IIC		1		// I2C communication device

#endif	/* __DEV_CONFIG_H__ */
