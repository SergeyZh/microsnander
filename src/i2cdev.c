/*
 * i2cdev.c — the I2C bus of Linux itself as the I2C master of the SigmaStar
 * ISP (-m sigmastar) and of -q: /dev/i2c-N of the i2c-dev driver, on a
 * Raspberry Pi /dev/i2c-1 (GPIO2 SDA, GPIO3 SCL). -P i2c, -P i2c:/dev/i2c-N.
 *
 * Every transaction is one I2C_RDWR message: START, the address, the data,
 * STOP. Its clock is set by the bus driver (on a Raspberry Pi by
 * dtparam=i2c_arm_baudrate in config.txt), not here, so it takes no -S.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#include "i2cdev.h"
#include "timer.h"

static char path[128] = I2CDEV_DEFAULT;
char i2cdev_name[sizeof(path) + 8] = "host (" I2CDEV_DEFAULT ")";
static int fd = -1;

int i2cdev_select(const char *dev)
{
	if (!*dev || strlen(dev) >= sizeof(path))
		return -1;
	strcpy(path, dev);
	snprintf(i2cdev_name, sizeof(i2cdev_name), "host (%s)", path);
	return 0;
}

int i2cdev_init(void)
{
	unsigned long funcs = 0;

	if ((fd = open(path, O_RDWR)) < 0) {
		int e = errno;

		printf("Programmer: %s cannot be opened: %s.\n", path, strerror(e));
		if (e == ENOENT)
			printf("Is the I2C on? On a Raspberry Pi: raspi-config, or dtparam=i2c_arm=on in config.txt, "
			       "and the i2c-dev module.\n");
		else if (e == EACCES)
			printf("Run it as root, or as a user of the group of %s (i2c on Raspberry Pi OS).\n", path);
		return -1;
	}
	if (ioctl(fd, I2C_FUNCS, &funcs) < 0 || !(funcs & I2C_FUNC_I2C)) {
		printf("Programmer: %s is no I2C bus that takes plain I2C transactions.\n", path);
		close(fd);
		fd = -1;
		return -1;
	}
	verbose("Programmer: I2C %s.\n", path);
	return 0;
}

int i2cdev_shutdown(void)
{
	int ret = fd >= 0 ? close(fd) : -1;

	fd = -1;
	return ret;
}

/* one message; 0, or -1 (also on a NACK) */
static int xfer(unsigned char addr, unsigned short flags, unsigned char *buf, unsigned int len)
{
	struct i2c_msg msg = { .addr = addr, .flags = flags, .len = len, .buf = buf };
	struct i2c_rdwr_ioctl_data data = { .msgs = &msg, .nmsgs = 1 };

	if (fd < 0 || len > I2CDEV_MAX)
		return -1;
	return ioctl(fd, I2C_RDWR, &data) == 1 ? 0 : -1;
}

int i2cdev_write(unsigned char addr, const unsigned char *buf, unsigned int len)
{
	return xfer(addr, 0, (unsigned char *)buf, len);
}

/* A read of 0 bytes, whether the address answers, reads one byte, as
   i2cdetect -r does: the address goes with the read bit, as the CH341A and the
   CH347 send it (the SigmaStar debug port at 0x59 does not answer it until it
   is unlocked, and sigmastar.c goes by that), and its ACK tells. A message of
   no data is not sent: the controller of a Raspberry Pi 1 to 4 reports such a
   read as done for every address, whether one answers or not. */
int i2cdev_read(unsigned char addr, unsigned char *buf, unsigned int len)
{
	unsigned char byte;

	if (!len)
		return xfer(addr, I2C_M_RD, &byte, 1);
	return xfer(addr, I2C_M_RD, buf, len);
}
