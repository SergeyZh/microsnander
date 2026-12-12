/*
 * i2cdev.h — the I2C bus of Linux itself (/dev/i2c-N, i2c-dev) as a
 * programmer: -P i2c, -P i2c:/dev/i2c-N. An I2C master only, no SPI: it is
 * for the SigmaStar ISP (-m sigmastar) and -q.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#ifndef __MS_I2CDEV_H__
#define __MS_I2CDEV_H__

#define I2CDEV_DEFAULT	"/dev/i2c-1"	/* -P i2c: the bus on GPIO2 and GPIO3 of a Raspberry Pi */

/* the longest transaction it makes: the ISP sends its parts from a buffer of 64 */
#define I2CDEV_MAX	64

extern char i2cdev_name[];		/* "host (/dev/i2c-1)": the programmer's name in the messages */

int i2cdev_select(const char *path);	/* the device for -P i2c:<path>; -1: no path, or too long */
int i2cdev_init(void);			/* -1 (the message printed): it cannot be opened, or is no I2C bus */
int i2cdev_shutdown(void);
int i2cdev_write(unsigned char addr, const unsigned char *buf, unsigned int len);
int i2cdev_read(unsigned char addr, unsigned char *buf, unsigned int len);

#endif /* __MS_I2CDEV_H__ */
