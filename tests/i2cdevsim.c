/* tests/i2cdevsim.c — src/i2cdev.c (-P i2c, /dev/i2c-N) against a fake
   i2c-dev: open, ioctl and close are replaced, and the I2C_RDWR messages go
   to a SigmaStar ISP bridge at 0x49 with a SPI NOR behind it and a debug port
   at 0x59 that answers no read until it is unlocked; nothing else answers.
   With it src/programmer.c (the choice by -P, no USB touched), src/sigmastar.c
   (the attach and -q over it) and src/flashcmd_api.c (no chip search through
   a bus without SPI). */
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>

static int fake_open(const char *path, int flags, ...);
static int fake_ioctl(int fd, unsigned long req, ...);
static int fake_close(int fd);
#define open fake_open
#define ioctl fake_ioctl
#define close fake_close
#include "../src/i2cdev.c"
#undef open
#undef ioctl
#undef close
#include "../src/sigmastar.c"
#include "../src/programmer.c"
#include "../src/flashcmd_api.c"

static int fail;
static void check(int ok, const char *what) { printf("%s %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fail = 1; }

/* ---- the fake i2c-dev ---- */
#define FD 7
static char opened[256];
static int opens, closes, open_fd = -1;
static unsigned long funcs = I2C_FUNC_I2C | I2C_FUNC_SMBUS_EMUL;
static int rdwr, zero_len_msgs, byte_probes, bad_msgs, max_len;

static int fake_open(const char *path, int flags, ...)
{
	(void)flags;
	opens++;
	snprintf(opened, sizeof(opened), "%s", path);
	if (!strcmp(path, "/dev/missing")) { errno = ENOENT; return -1; }
	if (!strcmp(path, "/dev/denied")) { errno = EACCES; return -1; }
	return open_fd = FD;
}

static int fake_close(int fd) { if (fd == open_fd) open_fd = -1; closes++; return 0; }

/* the ISP bridge as in tests/ispsim.c; a SPI NOR behind it */
static unsigned char pattern(unsigned int i) { return (unsigned char)(i * 13 + 7); }
static unsigned char cmd[600];
static unsigned int ncmd, clocked;
static int reading, ends, mstar, serdb, bad;
static unsigned char log49[4096];		/* the bytes of every write to 0x49, for the order */

static int bridge(struct i2c_msg *m)
{
	if (!(m->flags & I2C_M_RD)) {
		if (m->len == 5 && !memcmp(m->buf, "MSTAR", 5)) { mstar++; return 0; }
		if (!m->len) { bad = 1; return -1; }
		switch (m->buf[0]) {
		case 0x10: if (reading) bad = 2; memcpy(cmd + ncmd, m->buf + 1, m->len - 1); ncmd += m->len - 1; return 0;
		case 0x11: if (m->len != 1) bad = 3; reading = 1; return 0;
		case 0x12: if (m->len != 1) bad = 4; ends++; ncmd = clocked = 0; reading = 0; return 0;
		default: bad = 5; return -1;
		}
	}
	if (!reading) {				/* the probe: nothing is clocked in from the SPI */
		if (m->len) memset(m->buf, 0xff, m->len);
		return 0;
	}
	for (unsigned int i = 0; i < m->len; i++, clocked++)
		if (ncmd == 1 && cmd[0] == 0x9f)
			m->buf[i] = clocked < 3 ? (unsigned char[]){ 0xef, 0x40, 0x18 }[clocked] : 0;
		else if (ncmd == 4 && cmd[0] == 0x03)
			m->buf[i] = pattern(((cmd[1] << 16) | (cmd[2] << 8) | cmd[3]) + clocked);
		else
			m->buf[i] = 0xff;
	return 0;
}

/* the debug port: it takes writes; it answers no read before "SERDB" */
static int debug_port(struct i2c_msg *m)
{
	if (!(m->flags & I2C_M_RD)) {
		if (m->len == 5 && !memcmp(m->buf, "SERDB", 5)) serdb = 1;
		return 0;
	}
	if (!serdb) return -1;
	if (m->len) m->buf[0] = 0;		/* the register after the UART setup: clear */
	return 0;
}

static int fake_ioctl(int fd, unsigned long req, ...)
{
	va_list ap;
	void *arg;

	va_start(ap, req);
	arg = va_arg(ap, void *);
	va_end(ap);
	if (fd != open_fd) { errno = EBADF; return -1; }
	if (req == I2C_FUNCS) { *(unsigned long *)arg = funcs; return 0; }
	if (req != I2C_RDWR) { errno = EINVAL; return -1; }

	struct i2c_rdwr_ioctl_data *d = arg;
	struct i2c_msg *m = d->msgs;
	int r;

	rdwr++;
	if (d->nmsgs != 1 || m->flags & ~I2C_M_RD) { bad_msgs++; errno = EINVAL; return -1; }
	if (m->len > max_len) max_len = m->len;
	if (!m->len) {
		if (!(funcs & I2C_FUNC_SMBUS_QUICK)) { errno = EOPNOTSUPP; return -1; }	/* as the RP1 */
		if (!(m->flags & I2C_M_RD)) bad_msgs++;		/* the probe is a read, as on the CH341A */
		zero_len_msgs++;
	} else if (m->len == 1 && m->flags & I2C_M_RD && !reading)
		byte_probes++;
	if (m->addr == 0x49) {
		if (!(m->flags & I2C_M_RD) && m->len <= sizeof(log49)) memcpy(log49, m->buf, m->len);
		r = bridge(m);
	} else if (m->addr == 0x59)
		r = debug_port(m);
	else
		r = -1;
	if (r) { errno = EREMOTEIO; return -1; }
	return 1;
}

/* ---- what programmer.c and flashcmd_api.c take besides: nothing on USB, no chip found ---- */
static int usb_touched, chip_search;
int ms_usb_fd = -1;
uint16_t ms_usb_vid, ms_usb_pid;
int libusb_init(libusb_context **c) { (void)c; usb_touched++; return 0; }
void libusb_exit(libusb_context *c) { (void)c; }
ssize_t libusb_get_device_list(libusb_context *c, libusb_device ***l) { (void)c; *l = NULL; return 0; }
void libusb_free_device_list(libusb_device **l, int u) { (void)l; (void)u; }
int libusb_get_device_descriptor(libusb_device *d, struct libusb_device_descriptor *x) { (void)d; (void)x; return -1; }
int ch341a_spi_init(void) { return -1; }
int ch341a_spi_shutdown(void) { return 0; }
int ch341a_spi_send_command(unsigned int a, unsigned int b, const unsigned char *c, unsigned char *d) { (void)a; (void)b; (void)c; (void)d; return -1; }
int ch341a_cs(bool l) { (void)l; return -1; }
int ch341a_set_speed(const char *s) { (void)s; return -1; }
const char *ch341a_speed_list(void) { return ""; }
int ch341a_i2c_speed(unsigned int s) { (void)s; return -1; }
int ch341a_i2c_write(unsigned char a, const unsigned char *b, unsigned int l) { (void)a; (void)b; (void)l; return -1; }
int ch341a_i2c_read(unsigned char a, unsigned char *b, unsigned int l) { (void)a; (void)b; (void)l; return -1; }
int ch347_spi_init(void) { return -1; }
int ch347_spi_shutdown(void) { return 0; }
int ch347_spi_send_command(unsigned int a, unsigned int b, const unsigned char *c, unsigned char *d) { (void)a; (void)b; (void)c; (void)d; return -1; }
int ch347_cs(bool l) { (void)l; return -1; }
int ch347_set_speed(const char *s) { (void)s; return -1; }
const char *ch347_speed_list(void) { return ""; }
int ch347_i2c_speed(unsigned int s) { (void)s; return -1; }
int ch347_i2c_write(unsigned char a, const unsigned char *b, unsigned int l) { (void)a; (void)b; (void)l; return -1; }
int ch347_i2c_read(unsigned char a, unsigned char *b, unsigned int l) { (void)a; (void)b; (void)l; return -1; }
int ezp_init(void) { return -1; }
int ezp_shutdown(void) { return 0; }
long ezp_flash_init(struct flash_cmd *c) { (void)c; return -1; }
int snand_probe_lock = -1;
long snand_init(void) { chip_search++; return -1; }
long snor_init(void) { chip_search++; return -1; }
int snand_read(unsigned char *b, unsigned long f, unsigned long l) { (void)b; (void)f; (void)l; return -1; }
int snand_erase(unsigned long o, unsigned long l) { (void)o; (void)l; return -1; }
int snand_write(unsigned char *b, unsigned long t, unsigned long l) { (void)b; (void)t; (void)l; return -1; }
int snor_read(unsigned char *b, unsigned long f, unsigned long l) { (void)b; (void)f; (void)l; return -1; }
int snor_erase(unsigned long o, unsigned long l) { (void)o; (void)l; return -1; }
int snor_write(unsigned char *b, unsigned long t, unsigned long l) { (void)b; (void)t; (void)l; return -1; }
unsigned long snor_erase_unit(void) { return 4096; }
int snor_unprotect(void) { return -1; }
int snor_clear_qe(void) { return -1; }
void support_snand_list(void) {}
void support_snor_list(void) {}
int ms_voltage_warning(const char *p, const char *c, char *b, size_t n) { (void)p; (void)c; (void)b; (void)n; return 0; }

int main(void)
{
	const struct programmer *isp;
	struct flash_cmd fc;
	unsigned char id[3], buf[200], wr[300];
	char longpath[300];
	int before, same = 1;

	/* -P: i2c alone is /dev/i2c-1, i2c:<device> another one */
	check(!programmer_select("i2c") && programmer_chosen() && !strcmp(programmer_chosen()->key, "i2c") &&
	      !strcmp(programmer_chosen()->name, "host (/dev/i2c-1)"), "-P i2c: /dev/i2c-1");
	check(!programmer_select("I2C:/dev/i2c-3") && !strcmp(programmer_chosen()->name, "host (/dev/i2c-3)"), "-P i2c:/dev/i2c-3");
	memset(longpath, 'x', sizeof(longpath) - 1);
	longpath[sizeof(longpath) - 1] = 0;
	memcpy(longpath, "i2c:", 4);
	check(programmer_select("i2c:") < 0 && programmer_select(longpath) < 0, "  i2c: with no device, or one too long, is refused");
	check(strstr(programmer_names(), "i2c[:/dev/i2c-N]") != NULL, "  programmer_names() lists it");
	check(!programmer_chosen()->send && !programmer_chosen()->cs && !programmer_chosen()->flash_init &&
	      !programmer_chosen()->i2c_speed && programmer_chosen()->i2c_max == I2CDEV_MAX, "  an I2C master only, no clock of its own");

	/* opened by its path, no USB listed */
	check(!programmer_init(NULL) && programmer && !strcmp(opened, "/dev/i2c-3") && open_fd == FD && !usb_touched,
	      "programmer_init: the device is opened, USB is not looked at");

	/* the transactions: one I2C_RDWR message each; a NACK is -1 */
	before = rdwr;
	check(!i2cdev_write(0x59, (const unsigned char *)"\x34", 1) && rdwr == before + 1, "a write: one message");
	check(i2cdev_write(0x22, (const unsigned char *)"\x00", 1) && i2cdev_read(0x22, buf, 2), "  nothing at 0x22: NACK is -1");
	check(i2cdev_read(0x49, NULL, 0) == 0 && i2cdev_read(0x22, NULL, 0) < 0 && i2cdev_read(0x59, NULL, 0) < 0,
	      "a read of 0 bytes tells whether the address answers (0x49 yes, 0x22 and the locked 0x59 no)");
	check(zero_len_msgs == 3 && !byte_probes && !bad_msgs, "  as a message of no data with the read bit, as the CH341A sends it");
	before = rdwr;
	memset(wr, 0, sizeof(wr));
	check(i2cdev_write(0x49, wr, I2CDEV_MAX + 1) < 0 && i2cdev_read(0x49, buf, I2CDEV_MAX + 1) < 0 && rdwr == before,
	      "past I2CDEV_MAX: refused, nothing sent");

	/* -q over it: no clock to set, 128 probes */
	before = zero_len_msgs;
	check(!i2c_scan(programmer) && zero_len_msgs == before + 128, "-q: every address probed, no clock set");

	/* the SigmaStar ISP over it */
	isp = sigmastar_attach(programmer);
	check(isp && isp->send && isp->cs && isp->on_board && serdb && mstar == 1, "attach: the debug port unlocked, MSTAR, send and cs go to the bridge");
	check(!isp->cs(true) && !isp->send(1, 3, (const unsigned char[]){ 0x9f }, id) && !isp->cs(false) &&
	      id[0] == 0xef && id[1] == 0x40 && id[2] == 0x18 && ends == 1, "READ ID through the bridge: ef 40 18");
	isp->cs(true);
	check(!isp->send(4, sizeof(buf), (const unsigned char[]){ 0x03, 0x00, 0x12, 0x34 }, buf) && !isp->cs(false), "READ of 200 bytes");
	for (unsigned int i = 0; i < sizeof(buf); i++) same &= buf[i] == pattern(0x1234 + i);
	check(same && !bad, "  the data comes back in order");
	for (unsigned int i = 0; i < sizeof(wr); i++) wr[i] = (unsigned char)i;
	max_len = 0;
	before = rdwr;
	isp->cs(true);
	check(!isp->send(260, 0, wr, NULL) && ncmd == 260 && !memcmp(cmd, wr, 260), "a write of 260 bytes goes out whole");
	check(max_len == I2CDEV_MAX && rdwr == before + 5 && !bad, "  in parts of 64 bytes (0x10 and 63), five of them");
	isp->cs(false);

	/* no SPI of its own: no chip search through it; through the bridge there is one */
	programmer = programmer_chosen();
	chip_search = 0;
	check(flash_cmd_init(&fc) < 0 && !chip_search, "flash_cmd_init without -m sigmastar: refused, the drivers never called");
	programmer = isp;
	check(flash_cmd_init(&fc) < 0 && chip_search == 2, "  through the bridge: the SPI NAND and SPI NOR search runs");

	programmer = programmer_chosen();
	before = closes;
	check(!programmer_shutdown() && closes == before + 1 && open_fd < 0, "programmer_shutdown closes the device");

	/* a bus that takes no transaction of no data (the RP1 of a Pi 5): a probe reads a byte */
	funcs = I2C_FUNC_I2C;
	serdb = mstar = byte_probes = 0;
	programmer_select("i2c");
	before = zero_len_msgs;
	check(!programmer_init(NULL) && i2cdev_read(0x49, NULL, 0) == 0 && i2cdev_read(0x22, NULL, 0) < 0 &&
	      byte_probes == 2 && zero_len_msgs == before, "no quick command on the bus: the probe reads one byte instead");
	check(sigmastar_attach(programmer) && serdb && mstar == 1, "  the attach works over it");
	programmer_shutdown();

	/* auto never takes it */
	programmer_select("auto");
	before = opens;
	check(programmer_init(NULL) == -1 && opens == before && usb_touched, "auto: only USB is looked at, the I2C bus is not opened");

	/* a device that is not there, not allowed, or no plain I2C bus */
	programmer_select("i2c:/dev/missing");
	check(programmer_init(NULL) == -3 && !programmer, "a device that is not there: -3");
	programmer_select("i2c:/dev/denied");
	check(programmer_init(NULL) == -3, "  one not allowed: -3");
	funcs = I2C_FUNC_SMBUS_EMUL;
	programmer_select("i2c");
	before = closes;
	check(programmer_init(NULL) == -3 && !strcmp(opened, "/dev/i2c-1") && closes == before + 1 && open_fd < 0,
	      "  a bus without plain I2C transactions: -3, closed again");

	return fail;
}
