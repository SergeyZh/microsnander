/*
 * flipper.c — a Flipper Zero as the I2C master of the SigmaStar ISP
 * (-m sigmastar) and of -q: -P flipper. The Flipper runs the I2C Bridge app,
 * which takes requests on the USB serial port of the Flipper (CDC ACM,
 * 0483:5740, channel 0) and makes each one I2C transaction on its pins 15
 * (SDA) and 16 (SCL).
 *
 * The protocol, version 1: a request is the command, the length and that many
 * bytes; its answer the command | 0x80, a status, the length and that many
 * bytes. One request, its answer (within 1 s), then the next. HELLO answers
 * "I2CB", the version and the most data bytes of a transaction; SPEED sets
 * the clock; WRITE and READ are one transaction each (START, address, data,
 * STOP), a READ of 0 bytes is the address probe; STATE tells whether the
 * app's own start of the bridge at power-on worked.
 *
 * 0483:5740 is the USB ID of the serial port of ST's STM32 examples, so many
 * other devices have it too: auto never takes it, only -P flipper does. The
 * kernel's cdc_acm lets the port go while this runs and gets it back after.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "usb.h"
#include "flipper.h"
#include "timer.h"

#define USB_DT_CONFIG		0x02
#define USB_DT_INTERFACE	0x04
#define USB_DT_ENDPOINT		0x05
#define CDC_COMM		0x02	/* the interface classes of a serial port */
#define CDC_DATA		0x0a
#define CDC_REQUEST		0x21	/* class request to an interface, host to device */
#define CDC_SET_CONTROL_LINE_STATE 0x22
#define CDC_DTR			0x01

#define FLIPPER_TIMEOUT		1000	/* ms: an answer comes within it */
#define FLIPPER_DRAIN		50	/* ms: what is left from before has come by then */

#define CMD_HELLO		0x01
#define CMD_SPEED		0x02
#define CMD_WRITE		0x03
#define CMD_READ		0x04
#define CMD_STATE		0x05
#define ST_OK			0
#define ST_NACK			1
#define ST_BAD			2	/* a request the app does not take */
#define ST_BUS			3	/* a bus error or timeout */
#define ST_UNSUPPORTED		4

static libusb_device_handle *dev;
static int comm = -1, data = -1;	/* the interfaces of channel 0: control and data */
static unsigned char ep_in, ep_out;
static int in_size = 64;		/* the packet size of ep_in */
static bool comm_detached, data_detached, comm_claimed, data_claimed;
static bool greeting;			/* HELLO: a wrong answer gets its own message */

/* the interfaces and the bulk endpoints of the first serial port, from the
   configuration descriptor */
static int find_port(void)
{
	unsigned char d[1024];
	int n = libusb_control_transfer(dev, LIBUSB_ENDPOINT_IN, LIBUSB_REQUEST_GET_DESCRIPTOR, USB_DT_CONFIG << 8, 0,
					d, sizeof(d), FLIPPER_TIMEOUT);
	int ifc = -1, cls = -1;

	comm = data = -1;
	ep_in = ep_out = 0;
	if (n < 9 || d[1] != USB_DT_CONFIG)
		return -1;
	if (n > (d[2] | d[3] << 8))
		n = d[2] | d[3] << 8;
	for (int i = 0; i + 2 <= n && d[i] >= 2 && i + d[i] <= n; i += d[i]) {
		if (d[i + 1] == USB_DT_INTERFACE && d[i] >= 9) {
			ifc = d[i + 2];
			cls = d[i + 3] ? -1 : d[i + 5];		/* alternate settings are not used */
			if (cls == CDC_COMM && comm < 0)
				comm = ifc;
			if (cls == CDC_DATA && data < 0)
				data = ifc;
		} else if (d[i + 1] == USB_DT_ENDPOINT && d[i] >= 7 && cls == CDC_DATA && ifc == data &&
			   (d[i + 3] & 3) == LIBUSB_TRANSFER_TYPE_BULK) {
			if (!(d[i + 2] & LIBUSB_ENDPOINT_IN))
				ep_out = ep_out ? ep_out : d[i + 2];
			else if (!ep_in) {
				ep_in = d[i + 2];
				in_size = d[i + 4] | d[i + 5] << 8;
			}
		}
	}
	if (in_size < 8 || in_size > 512)
		in_size = 64;
	return data >= 0 && ep_in && ep_out ? 0 : -1;
}

/* what came from before (an answer to a run that was stopped, the CLI's
   prompt) goes, so that the next answer is the one to the next request */
static void drain(void)
{
	unsigned char buf[512];
	int n;

	for (int i = 0; i < 64; i++)
		if (libusb_bulk_transfer(dev, ep_in, buf, in_size, &n, FLIPPER_DRAIN) < 0 || !n)
			return;
}

/* One request and its answer: the status (ST_OK...) with the payload of the
   answer in ans (at most amax bytes) and its length in *alen; -1 when no
   answer of the app came (the message printed) */
static int request(unsigned char cmd, const unsigned char *payload, unsigned int len,
		   unsigned char *ans, unsigned int amax, unsigned int *alen)
{
	unsigned char out[2 + 255], in[3 + 255 + 512];
	int got = 0, n, ret;

	if (!dev || len > 255)
		return -1;
	out[0] = cmd;
	out[1] = len;
	if (len)
		memcpy(out + 2, payload, len);
	ret = libusb_bulk_transfer(dev, ep_out, out, len + 2, &n, FLIPPER_TIMEOUT);
	if (ret < 0 || n != (int)len + 2) {
		printf("Flipper: the USB write failed: %s.\n", ret < 0 ? libusb_error_name(ret) : "cut short");
		return -1;
	}
	/* an answer may come in several packets: read whole packets until it is all there */
	while (got < 3 || got < 3 + in[2]) {
		ret = libusb_bulk_transfer(dev, ep_in, in + got, in_size, &n, FLIPPER_TIMEOUT);
		if (ret < 0) {
			if (greeting)
				verbose("Flipper: %d bytes of an answer to HELLO: %s\n", got, libusb_error_name(ret));
			else if (ret == LIBUSB_ERROR_TIMEOUT)
				printf("Flipper: %s in %d ms (is the I2C Bridge app still running?).\n",
				       got ? "the answer was cut short" : "no answer", FLIPPER_TIMEOUT);
			else
				printf("Flipper: the USB read failed: %s.\n", libusb_error_name(ret));
			drain();		/* the rest of it, should it come late */
			return -1;
		}
		got += n;
		if (got && in[0] != (cmd | 0x80))
			break;
	}
	if (in[0] != (cmd | 0x80) || in[2] > amax) {
		if (greeting)
			verbose("Flipper: the answer to HELLO starts %02x %02x %02x\n", in[0], got > 1 ? in[1] : 0, got > 2 ? in[2] : 0);
		else
			printf("Flipper: an answer that is not the app's to %02x: %02x %02x %02x.\n",
			       cmd, in[0], got > 1 ? in[1] : 0, got > 2 ? in[2] : 0);
		drain();
		return -1;
	}
	if (got > 3 + in[2])
		verbose("Flipper: %d bytes after the answer, dropped\n", got - 3 - in[2]);
	*alen = in[2];
	if (in[2])
		memcpy(ans, in + 3, in[2]);
	return in[1];
}

/* a status: 0 for ST_OK, else -1; a NACK says nothing, the callers tell */
static int status(int st)
{
	if (st == ST_OK)
		return 0;
	if (st == ST_BAD)
		printf("Flipper: the I2C Bridge app did not take a request (bad request).\n");
	else if (st == ST_BUS)
		verbose("Flipper: an I2C bus error or timeout\n");
	else if (st > ST_BUS)
		printf("Flipper: the I2C Bridge app answered with status %d.\n", st);
	return -1;
}

/* the port back to the kernel: DTR off, as when a terminal closes it */
static void let_go(void)
{
	if (comm_claimed)
		libusb_control_transfer(dev, CDC_REQUEST, CDC_SET_CONTROL_LINE_STATE, 0, comm, NULL, 0, FLIPPER_TIMEOUT);
	if (data_claimed)
		libusb_release_interface(dev, data);
	if (comm_claimed)
		libusb_release_interface(dev, comm);
	if (comm_detached)
		libusb_attach_kernel_driver(dev, comm);		/* cdc_acm takes both from there */
	if (data_detached)
		libusb_attach_kernel_driver(dev, data);
	comm_claimed = data_claimed = comm_detached = data_detached = false;
	libusb_close(dev);
	dev = NULL;
	libusb_exit(NULL);
}

int flipper_init(void)
{
	unsigned char hello[6];
	unsigned int n = 0;
	int ret;

	if (dev)
		return -1;
	if (ms_usb_init() < 0) {
		printf("Could not initialize libusb!\n");
		return -1;
	}
	if (!(dev = ms_usb_open(FLIPPER_VID, FLIPPER_PID))) {
		printf("Programmer: the Flipper Zero is connected, but cannot be opened.\n");
		libusb_exit(NULL);
		return -1;
	}
	if (find_port()) {
		printf("Programmer: the device %04x:%04x has no serial port (CDC ACM) of a Flipper Zero.\n", FLIPPER_VID, FLIPPER_PID);
		goto fail;
	}
	/* cdc_acm holds both interfaces from the control one: it lets both go there */
	comm_detached = comm >= 0 && !libusb_detach_kernel_driver(dev, comm);
	ret = libusb_detach_kernel_driver(dev, data);
	data_detached = !ret;
	if (ret && ret != LIBUSB_ERROR_NOT_FOUND && ret != LIBUSB_ERROR_NOT_SUPPORTED)
		printf("Failed to detach kernel driver: '%s'. Further accesses will probably fail.\n", libusb_error_name(ret));
	if ((ret = libusb_claim_interface(dev, data))) {
		printf("Failed to claim interface %d: '%s'\n", data, libusb_error_name(ret));
		goto fail;
	}
	data_claimed = true;
	/* DTR on, as a terminal sets it; the app does not need it */
	comm_claimed = comm >= 0 && !libusb_claim_interface(dev, comm);
	if (comm_claimed)
		libusb_control_transfer(dev, CDC_REQUEST, CDC_SET_CONTROL_LINE_STATE, CDC_DTR, comm, NULL, 0, FLIPPER_TIMEOUT);
	verbose("Flipper: USB interfaces %d and %d, endpoints %02x and %02x\n", comm, data, ep_out, ep_in);

	drain();
	greeting = true;
	ret = request(CMD_HELLO, NULL, 0, hello, sizeof(hello), &n);
	greeting = false;
	if (ret != ST_OK || n != sizeof(hello) || memcmp(hello, "I2CB", 4)) {
		/* the CLI of the Flipper, or another device of this USB ID */
		printf("Programmer: the Flipper Zero does not answer as the I2C Bridge app: start the I2C Bridge app on the Flipper.\n");
		goto fail;
	}
	if (hello[4] != 1) {
		printf("Programmer: the I2C Bridge app on the Flipper speaks protocol %u, this microsnander 1:\n"
		       "update the older one.\n", hello[4]);
		goto fail;
	}
	if (hello[5] < FLIPPER_I2C_MAX) {
		printf("Programmer: the I2C Bridge app takes %u bytes a transaction; %d are needed.\n", hello[5], FLIPPER_I2C_MAX);
		goto fail;
	}
	printf("Programmer: Flipper Zero, the I2C Bridge app\n");
	return 0;

fail:
	let_go();
	return -1;
}

int flipper_shutdown(void)
{
	if (!dev)
		return -1;
	let_go();
	return 0;
}

int flipper_i2c_speed(unsigned int speed)
{
	static const char *const names[] = { "20K", "100K", "400K", "750K" };
	unsigned char code = speed;
	unsigned int n;
	int st = request(CMD_SPEED, &code, 1, NULL, 0, &n);

	if (st == ST_UNSUPPORTED) {
		printf("The Flipper Zero takes no I2C clock of %s; use 20K, 100K or 400K.\n", speed < 4 ? names[speed] : "that");
		return -1;
	}
	return status(st);
}

int flipper_i2c_write(unsigned char addr, const unsigned char *buf, unsigned int len)
{
	unsigned char req[1 + FLIPPER_I2C_MAX];
	unsigned int n;

	if (!len || len > FLIPPER_I2C_MAX)	/* a write of no data is not a request of the app */
		return -1;
	req[0] = addr;
	memcpy(req + 1, buf, len);
	return status(request(CMD_WRITE, req, len + 1, NULL, 0, &n));
}

/* a read of 0 bytes is the probe: the app sends the address with the read
   bit, reads one byte and drops it */
int flipper_i2c_read(unsigned char addr, unsigned char *buf, unsigned int len)
{
	unsigned char req[2] = { addr, len }, ans[FLIPPER_I2C_MAX];
	unsigned int n = 0;
	int st;

	if (len > FLIPPER_I2C_MAX)
		return -1;
	if ((st = request(CMD_READ, req, sizeof(req), ans, sizeof(ans), &n)) != ST_OK)
		return status(st);
	if (n != len) {
		printf("Flipper: a read of %u bytes answered with %u.\n", len, n);
		return -1;
	}
	if (len)
		memcpy(buf, ans, len);
	return 0;
}

void flipper_isp_hint(void)
{
	unsigned char started = 0;
	unsigned int n = 0;

	if (request(CMD_STATE, NULL, 0, &started, 1, &n) == ST_OK && n == 1 && started)
		printf("The I2C Bridge app started the bridge at power-on, but it does not answer now: check the wires,\n"
		       "then start it again: \"SigmaStar: start at power-on\" on the Flipper, and power the board off and on.\n");
	else
		printf("On the Flipper choose \"SigmaStar: start at power-on\" in the I2C Bridge app, then power the board\n"
		       "off and on: some boards (an Aqara G3) take the bridge only when it is started within milliseconds\n"
		       "of power-on, before their boot loader prints. Then run this again.\n");
}
