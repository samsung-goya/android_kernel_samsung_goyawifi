// SPDX-License-Identifier: GPL-2.0
/*
 * Marvell Dubhe GNSS receiver driver
 *
 * The receiver has no program storage: its boot ROM asks for the firmware over
 * the UART after every power-on. Once running, it speaks a framed binary
 * protocol that carries raw measurements. The position is worked out from those
 * here, so user space only sees NMEA sentences.
 */

#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/fpu.h>
#include <linux/gnss.h>
#include <linux/gpio/consumer.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/serdev.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "dubhe.h"

#define DUBHE_FIRMWARE		"mrvl/gps-dubhe.bin"
#define DUBHE_FW_MAGIC		"METAIMAGE"
#define DUBHE_FW_HDR_LEN	24

#define DUBHE_BOOT_BAUD		115200
#define DUBHE_RUN_BAUD		921600

/* Boot ROM: 0xa5, length, ~length from the chip; 0x5a and data from the host */
#define DUBHE_BOOT_REQ		0xa5
#define DUBHE_BOOT_ACK		0x5a
#define DUBHE_BOOT_NAK		0xbf
#define DUBHE_BOOT_REQ_LEN	5

/* Firmware: DLE, payload with DLEs doubled, 0, two check bytes, DLE, ETX */
#define DUBHE_DLE		0x10
#define DUBHE_ETX		0x03
#define DUBHE_TRAILER_LEN	3
#define DUBHE_HDR_LEN		8

#define DUBHE_MEAS_HDR_LEN	48
#define DUBHE_MEAS_REC_LEN	72
#define DUBHE_REC_GLONASS	1	/* system number in a record */

/* Up to 30 satellites, with two records each */
#define DUBHE_MAX_RX		(DUBHE_MEAS_HDR_LEN + \
				 30 * 2 * DUBHE_MEAS_REC_LEN + \
				 DUBHE_TRAILER_LEN)

/* Messages to the receiver */
#define DUBHE_MSG_CONFIG	0x00
#define DUBHE_MSG_CONFIG_LEN	580
#define DUBHE_MSG_CONTROL	0x01
#define DUBHE_MSG_CONTROL_LEN	20
#define DUBHE_CONTROL_GLONASS	17	/* 0: on, 1: off */
#define DUBHE_MSG_SLEEP		0x03
#define DUBHE_MSG_SLEEP_LEN	10
#define DUBHE_SLEEP_AUTO	0xff	/* the firmware chooses how deep */
#define DUBHE_MSG_CLOCK		0x1d
#define DUBHE_MSG_CLOCK_LEN	12
#define DUBHE_MSG_MEAS_ACK	0x1e
#define DUBHE_MSG_MEAS_ACK_LEN	16
#define DUBHE_MSG_AIDING	0x54
#define DUBHE_MSG_AIDING_LEN	128
#define DUBHE_MSG_ASSIST	0x56
#define DUBHE_MSG_ASSIST_LEN	304
#define DUBHE_ASSIST_SATELLITES	31
#define DUBHE_ASSIST_PREDICT	33
#define DUBHE_MSG_PREDICT_LEN	1704

/* Messages from the receiver */
#define DUBHE_MSG_MEAS		0x37
#define DUBHE_MSG_STATUS	0x3d
#define DUBHE_MSG_SYMBOLS	0x78	/* from SBAS satellites */
#define DUBHE_SYMBOLS_HDR_LEN	12

#define DUBHE_STATUS_READY	0
#define DUBHE_STATUS_IDLE	1
#define DUBHE_STATUS_RUNNING	2
#define DUBHE_STATUS_AWAKE	3	/* repeated until it is configured */
#define DUBHE_STATUS_ASLEEP	5

/* How long orbits, position and time are of any use, in seconds */
#define DUBHE_NAV_MAX_AGE	(24 * 3600)

/* How often to ask for a new search when satellites are missing */
#define DUBHE_SEARCH_MS		60000

#define DUBHE_START_TRIES	3
#define DUBHE_TIMEOUT		msecs_to_jiffies(2000)
#define DUBHE_SLEEP_TIMEOUT	msecs_to_jiffies(500)

/*
 * Asleep, the receiver keeps its firmware and starts at once. How much power
 * that takes is not known, so only do it for a while.
 */
#define DUBHE_SLEEP_TIME	(10 * 60 * HZ)

/* There is a report every second. Without any for this long, start again. */
#define DUBHE_SILENT_TIME	(10 * HZ)
#define DUBHE_RETRY_TIME	(60 * HZ)

struct dubhe {
	struct serdev_device *serdev;
	struct gnss_device *gdev;
	struct regulator *vcc;
	struct gpio_desc *reset;
	struct gpio_desc *wakeup;

	struct delayed_work start_work;	/* put off by each report */
	struct delayed_work sleep_work;	/* turns the power off after a while */
	struct mutex lock;		/* protects active and asleep */
	bool active;
	bool asleep;			/* closed, but with the power still on */
	bool started;			/* set by start_work */
	bool stopping;

	/* Boot ROM requests, passed from the receive callback to start_work */
	bool booting;
	u8 req[DUBHE_BOOT_REQ_LEN];
	unsigned int req_len;
	int req_size;
	struct completion req_done;

	struct completion ready;
	struct completion running;
	struct completion awake;
	struct completion sleeping;

	bool in_frame;
	bool escape;
	unsigned int rx_len;
	u32 last_msec;
	u32 search_msec;		/* last search, or nothing missing */
	u32 sbas_msec;			/* the same for SBAS */
	unsigned int predictions;	/* sent since the last position */
	bool assisted;			/* new orbits, not yet used to predict */
	u8 rx[DUBHE_MAX_RX];

	time64_t nav_time;		/* time since boot of the last update */
	struct mutex nav_lock;		/* protects nav against sysfs access */
	struct dubhe_nav nav;
};

/*
 * Radio and tracking settings. The meaning of the fields is not documented;
 * these are the values the original software sends for this receiver.
 */
static const struct {
	u16 offset;
	u32 value;
} dubhe_config[] = {
	{ 0x00c, 0x00010000 }, { 0x010, 0x00820017 }, { 0x014, 0x00fa009a },
	{ 0x028, 0x3f800000 }, { 0x02c, 0x3f000000 }, { 0x040, 0x00000001 },
	{ 0x044, 0x00000001 }, { 0x054, 0x00002710 }, { 0x058, 0x00002710 },
	{ 0x05c, 0x00002710 }, { 0x064, 0x00000001 }, { 0x06c, 0x00000001 },
	{ 0x070, 0x00000003 }, { 0x074, 0x00000005 }, { 0x078, 0x00000004 },
	{ 0x07c, 0x00000005 }, { 0x080, 0x00000004 }, { 0x084, 0x00000004 },
	{ 0x08c, 0x00000002 }, { 0x09c, 0x00000008 }, { 0x0a0, 0x00000003 },
	{ 0x0a4, 0x00000005 }, { 0x0a8, 0x00000008 }, { 0x0ac, 0x00000018 },
	{ 0x0b4, 0x0000001e }, { 0x0b8, 0x0000000c }, { 0x0bc, 0x00000001 },
	{ 0x0c0, 0x00000003 }, { 0x0c4, 0x00000005 }, { 0x0c8, 0x00000004 },
	{ 0x0cc, 0x00000005 }, { 0x0d0, 0x0000000a }, { 0x0d4, 0x00000002 },
	{ 0x0d8, 0x00000006 }, { 0x0dc, 0x00000006 }, { 0x0f0, 0x00000008 },
	{ 0x0f4, 0x00000016 }, { 0x0f8, 0x00000003 }, { 0x0fc, 0x00000007 },
	{ 0x100, 0x00000009 }, { 0x134, 0x00000001 }, { 0x148, 0x00002710 },
	{ 0x14c, 0x00002710 }, { 0x150, 0x00002710 }, { 0x158, 0x00000001 },
	{ 0x164, 0x00000003 }, { 0x16c, 0x00000003 }, { 0x174, 0x00000003 },
	{ 0x17c, 0x00000003 }, { 0x184, 0x00000001 }, { 0x188, 0x00000001 },
	{ 0x18c, 0x00000005 }, { 0x194, 0x00000001 }, { 0x198, 0x00000005 },
	{ 0x19c, 0x00000007 }, { 0x1a0, 0x00000006 }, { 0x1a4, 0x00000007 },
	{ 0x1a8, 0x00000004 }, { 0x1ac, 0x00000004 }, { 0x1b4, 0x0000000a },
	{ 0x1b8, 0x00000005 }, { 0x1bc, 0x00000007 }, { 0x1c0, 0x00000008 },
	{ 0x1c4, 0x00000001 }, { 0x1c8, 0x00000004 }, { 0x1cc, 0x00000006 },
	{ 0x1d0, 0x00000005 }, { 0x1d4, 0x00000006 }, { 0x1d8, 0x0000000a },
	{ 0x1dc, 0xffffffff }, { 0x1e0, 0x00000006 }, { 0x1e4, 0x00000006 },
	{ 0x1fc, 0x00000016 }, { 0x200, 0x00000004 }, { 0x204, 0x00000008 },
	{ 0x208, 0x0000000a }, { 0x234, 0x00000003 }, { 0x23c, 0x06000102 },
	{ 0x240, 0x0000ff00 },
};

static unsigned int dubhe_put_byte(u8 *buf, unsigned int n, u8 c)
{
	buf[n++] = c;
	if (c == DUBHE_DLE)
		buf[n++] = c;

	return n;
}

/* The first four bytes of @msg are filled in here */
static int dubhe_send(struct dubhe *dubhe, u16 type, u8 *msg, unsigned int len)
{
	unsigned int i, n = 0;
	u16 sum = 0;
	int ret;

	u8 *buf __free(kfree) = kmalloc(2 * (len + DUBHE_TRAILER_LEN) + 3,
					GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	put_unaligned_le16(type, msg);
	put_unaligned_le16(len, msg + 2);

	buf[n++] = DUBHE_DLE;
	for (i = 0; i < len; i++) {
		sum += msg[i];
		n = dubhe_put_byte(buf, n, msg[i]);
	}
	n = dubhe_put_byte(buf, n, 0);
	n = dubhe_put_byte(buf, n, sum >> 8);
	n = dubhe_put_byte(buf, n, sum & 0xff);
	buf[n++] = DUBHE_DLE;
	buf[n++] = DUBHE_ETX;

	ret = serdev_device_write_buf(dubhe->serdev, buf, n);
	if (ret < 0)
		return ret;

	return ret == n ? 0 : -EIO;
}

static int dubhe_send_config(struct dubhe *dubhe)
{
	unsigned int i;

	u8 *msg __free(kfree) = kzalloc(DUBHE_MSG_CONFIG_LEN, GFP_KERNEL);
	if (!msg)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(dubhe_config); i++)
		put_unaligned_le32(dubhe_config[i].value,
				   msg + dubhe_config[i].offset);

	return dubhe_send(dubhe, DUBHE_MSG_CONFIG, msg, DUBHE_MSG_CONFIG_LEN);
}

static int dubhe_send_aiding(struct dubhe *dubhe)
{
	u8 clock[DUBHE_MSG_CLOCK_LEN] = {};
	u8 aiding[DUBHE_MSG_AIDING_LEN] = {};
	int ret;

	/* No time, position or orbits are known: ask for a cold start */
	ret = dubhe_send(dubhe, DUBHE_MSG_AIDING, aiding, sizeof(aiding));
	if (ret)
		return ret;

	put_unaligned_le16(1, clock + 10);

	return dubhe_send(dubhe, DUBHE_MSG_CLOCK, clock, sizeof(clock));
}

static void dubhe_search_gps(struct dubhe *dubhe)
{
	u8 msg[DUBHE_MSG_ASSIST_LEN] = {};

	put_unaligned_le32(DUBHE_ASSIST_SATELLITES, msg + 8);
	/* One list: satellites to be searched for, GPS, all of them */
	put_unaligned_le32(1, msg + 12);
	put_unaligned_le32(U32_MAX, msg + 24);
	dubhe_send(dubhe, DUBHE_MSG_ASSIST, msg, sizeof(msg));
}

/*
 * If the position, time and orbits are still known, the receiver does not have
 * to search all frequencies.
 */
static void dubhe_predict(struct dubhe *dubhe, u32 msec, s64 now)
{
	unsigned int num;

	u8 *msg __free(kfree) = kzalloc(DUBHE_MSG_PREDICT_LEN, GFP_KERNEL);
	if (!msg)
		return;

	scoped_guard(mutex, &dubhe->nav_lock)
		num = dubhe_nav_predict(&dubhe->nav, msec, now,
					dubhe->predictions, msg);
	if (!num)
		return;
	dubhe->predictions++;

	dev_dbg(&dubhe->serdev->dev, "predicted %u satellites\n", num);
	put_unaligned_le32(DUBHE_ASSIST_PREDICT, msg + 8);
	put_unaligned_le32(1, msg + 16);	/* use it in running searches */
	dubhe_send(dubhe, DUBHE_MSG_ASSIST, msg, DUBHE_MSG_PREDICT_LEN);
}

static void dubhe_search_glonass(struct dubhe *dubhe)
{
	u8 msg[DUBHE_MSG_CONTROL_LEN] = {};

	put_unaligned_le32(DUBHE_CONTROL_GLONASS, msg + 8);
	dubhe_send(dubhe, DUBHE_MSG_CONTROL, msg, sizeof(msg));
}

/* The receiver only looks for SBAS satellites when it is asked to */
static void dubhe_check_sbas(struct dubhe *dubhe, u32 msec, s64 now)
{
	u8 msg[DUBHE_MSG_ASSIST_LEN] = {};
	const struct dubhe_nav *nav = &dubhe->nav;
	unsigned int i;

	for (i = 0; i < DUBHE_SBAS_CHANNELS; i++)
		if (dubhe_sbas_active(&nav->sbas.ch[i], now))
			dubhe->sbas_msec = msec;

	/* The position tells which ones there are */
	if (!nav->fix.valid || msec - dubhe->sbas_msec < DUBHE_SEARCH_MS)
		return;

	dubhe->sbas_msec = msec;
	dev_dbg(&dubhe->serdev->dev, "searching for SBAS\n");
	put_unaligned_le32(DUBHE_ASSIST_SATELLITES, msg + 8);
	/* One list: satellites to be tracked, by GPS number from 120 on */
	put_unaligned_le32(1, msg + 12);
	put_unaligned_le32(1, msg + 16);
	put_unaligned_le32(dubhe_sbas_visible(nav->fix.lat, nav->fix.lon),
			   msg + 28);
	dubhe_send(dubhe, DUBHE_MSG_ASSIST, msg, sizeof(msg));
}

static bool dubhe_has_glonass(const u8 *msg, unsigned int len)
{
	unsigned int pos;

	for (pos = DUBHE_MEAS_HDR_LEN; pos + DUBHE_MEAS_REC_LEN <= len;
	     pos += DUBHE_MEAS_REC_LEN) {
		/* System and number of data bits */
		if (msg[pos + 4] == DUBHE_REC_GLONASS && msg[pos + 6])
			return true;
	}

	return false;
}

/*
 * The receiver almost stops searching for GPS satellites after some time
 * without any, and switches GLONASS off when it has searched all channels in
 * vain. Ask it to search again. Satellites being tracked are not affected, and
 * switching GLONASS on does nothing if it still is on. Like the vendor
 * software, wait for a position before that.
 */
static void dubhe_check_search(struct dubhe *dubhe, const u8 *msg,
			       unsigned int len, u32 msec, s64 now)
{
	bool fix = dubhe->nav.fix.valid;

	if (fix)
		dubhe->predictions = 0;

	if (fix && dubhe_has_glonass(msg, len)) {
		dubhe->search_msec = msec;
		return;
	}

	if (msec - dubhe->search_msec < DUBHE_SEARCH_MS)
		return;

	dubhe->search_msec = msec;
	dev_dbg(&dubhe->serdev->dev, "searching for %s\n",
		fix ? "GLONASS" : "GPS");
	if (fix) {
		dubhe_search_glonass(dubhe);
	} else {
		dubhe_search_gps(dubhe);
		dubhe_predict(dubhe, msec, now);
	}
}

static void dubhe_handle_meas(struct dubhe *dubhe, const u8 *msg,
			      unsigned int len)
{
	u8 ack[DUBHE_MSG_MEAS_ACK_LEN] = {};
	u32 msec = get_unaligned_le32(msg + 8);
	s64 now = ktime_to_ms(ktime_get_boottime());
	int nmea_len;

	put_unaligned_le32(msec, ack + 8);
	dubhe_send(dubhe, DUBHE_MSG_MEAS_ACK, ack, sizeof(ack));

	complete(&dubhe->running);

	/* Reports are repeated several times a second */
	if (msec - dubhe->last_msec < 900)
		return;
	if (xchg(&dubhe->assisted, false) && !dubhe->nav.fix.valid) {
		dubhe->predictions = 0;
		dubhe_predict(dubhe, msec, now);
	} else if (!dubhe->last_msec) {
		dubhe_predict(dubhe, msec, now);
	}
	dubhe->last_msec = msec;
	mod_delayed_work(system_percpu_wq, &dubhe->start_work,
			 DUBHE_SILENT_TIME);

	scoped_guard(mutex, &dubhe->nav_lock) {
		nmea_len = dubhe_nav_update(&dubhe->nav, msg, len, now);
		dubhe->nav_time = ktime_get_boottime_seconds();
	}
	gnss_insert_raw(dubhe->gdev, dubhe->nav.nmea, nmea_len);

	dubhe_check_search(dubhe, msg, len, msec, now);
	dubhe_check_sbas(dubhe, msec, now);
}

static void dubhe_handle_msg(struct dubhe *dubhe)
{
	struct device *dev = &dubhe->serdev->dev;
	const u8 *msg = dubhe->rx;
	unsigned int i, len;
	u8 a = 0, b = 0;

	if (dubhe->rx_len < DUBHE_HDR_LEN + DUBHE_TRAILER_LEN)
		return;

	len = dubhe->rx_len - DUBHE_TRAILER_LEN;
	for (i = 0; i <= len; i++) {
		a += msg[i];
		b += a;
	}

	if (a != msg[len + 1] || b != msg[len + 2] ||
	    get_unaligned_le16(msg + 2) != len) {
		dev_dbg(dev, "dropping corrupt message\n");
		return;
	}

	switch (get_unaligned_le16(msg)) {
	case DUBHE_MSG_STATUS:
		if (len <= DUBHE_HDR_LEN)
			break;
		dev_dbg(dev, "status %u\n", msg[8]);
		if (msg[8] == DUBHE_STATUS_READY)
			complete(&dubhe->ready);
		else if (msg[8] == DUBHE_STATUS_IDLE)
			dubhe_send_aiding(dubhe);
		else if (msg[8] == DUBHE_STATUS_AWAKE)
			complete(&dubhe->awake);
		else if (msg[8] == DUBHE_STATUS_ASLEEP)
			complete(&dubhe->sleeping);
		break;
	case DUBHE_MSG_MEAS:
		if (len >= DUBHE_MEAS_HDR_LEN)
			dubhe_handle_meas(dubhe, msg, len);
		break;
	case DUBHE_MSG_SYMBOLS:
		if (len < DUBHE_SYMBOLS_HDR_LEN)
			break;
		scoped_guard(mutex, &dubhe->nav_lock)
			dubhe_nav_symbols(&dubhe->nav, msg, len,
					  ktime_to_ms(ktime_get_boottime()));
		break;
	}
}

static void dubhe_receive_frame(struct dubhe *dubhe, u8 c)
{
	if (dubhe->escape) {
		dubhe->escape = false;
		if (c == DUBHE_ETX) {
			if (dubhe->in_frame)
				dubhe_handle_msg(dubhe);
			dubhe->in_frame = false;
			return;
		}
		if (c != DUBHE_DLE) {
			dubhe->in_frame = true;
			dubhe->rx_len = 0;
		}
	} else if (c == DUBHE_DLE) {
		dubhe->escape = true;
		return;
	}

	if (!dubhe->in_frame)
		return;

	if (dubhe->rx_len == sizeof(dubhe->rx)) {
		dubhe->in_frame = false;
		return;
	}
	dubhe->rx[dubhe->rx_len++] = c;
}

static void dubhe_receive_boot(struct dubhe *dubhe, u8 c)
{
	u16 size, inv;

	if (!dubhe->req_len && c != DUBHE_BOOT_REQ)
		return;

	dubhe->req[dubhe->req_len++] = c;
	if (dubhe->req_len < DUBHE_BOOT_REQ_LEN)
		return;
	dubhe->req_len = 0;

	size = get_unaligned_le16(dubhe->req + 1);
	inv = get_unaligned_le16(dubhe->req + 3);
	dubhe->req_size = (size ^ inv) == 0xffff ? size : -EBADMSG;
	complete(&dubhe->req_done);
}

static size_t dubhe_receive_buf(struct serdev_device *serdev, const u8 *buf,
				size_t count)
{
	struct dubhe *dubhe = serdev_device_get_drvdata(serdev);
	size_t i;

	for (i = 0; i < count; i++) {
		if (READ_ONCE(dubhe->booting))
			dubhe_receive_boot(dubhe, buf[i]);
		else
			dubhe_receive_frame(dubhe, buf[i]);
	}

	return count;
}

static const struct serdev_device_ops dubhe_serdev_ops = {
	.receive_buf	= dubhe_receive_buf,
	.write_wakeup	= serdev_device_write_wakeup,
};

static int dubhe_boot_write(struct dubhe *dubhe, const u8 *buf, size_t len)
{
	ssize_t ret;

	ret = serdev_device_write(dubhe->serdev, buf, len, DUBHE_TIMEOUT);
	if (ret < 0)
		return ret;

	return ret == len ? 0 : -ETIMEDOUT;
}

static int dubhe_load_firmware(struct dubhe *dubhe, const u8 *data, size_t len)
{
	const u8 ack = DUBHE_BOOT_ACK, nak = DUBHE_BOOT_NAK;
	size_t pos = 0, last = 0;
	int size, ret;

	for (;;) {
		if (!wait_for_completion_timeout(&dubhe->req_done,
						 DUBHE_TIMEOUT))
			return -ETIMEDOUT;
		if (READ_ONCE(dubhe->stopping))
			return -ECANCELED;

		size = dubhe->req_size;
		if (size < 0) {
			ret = dubhe_boot_write(dubhe, &nak, 1);
			if (ret)
				return ret;
			continue;
		}

		if (!size)
			break;

		/* An odd length, one more than last time, asks for a resend */
		if (last && size == last + 1) {
			size = last;
			pos -= last;
		}
		if (size > len - pos)
			return -EINVAL;

		ret = dubhe_boot_write(dubhe, &ack, 1);
		if (ret)
			return ret;
		ret = dubhe_boot_write(dubhe, data + pos, size);
		if (ret)
			return ret;

		pos += size;
		last = size;
	}

	if (pos != len)
		return -EINVAL;

	/*
	 * The firmware reports at the high speed almost at once, so there is
	 * only time to let the acknowledgment out before switching.
	 */
	WRITE_ONCE(dubhe->booting, false);
	ret = serdev_device_write_buf(dubhe->serdev, &ack, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	usleep_range(100, 150);
	serdev_device_set_baudrate(dubhe->serdev, DUBHE_RUN_BAUD);

	return 0;
}

static void dubhe_pulse_wakeup(struct dubhe *dubhe)
{
	gpiod_set_value_cansleep(dubhe->wakeup, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(dubhe->wakeup, 0);
}

static int dubhe_run(struct dubhe *dubhe)
{
	int ret;

	if (READ_ONCE(dubhe->stopping))
		return -ECANCELED;

	ret = dubhe_send_config(dubhe);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&dubhe->running, DUBHE_TIMEOUT))
		return -ETIMEDOUT;

	return READ_ONCE(dubhe->stopping) ? -ECANCELED : 0;
}

static int dubhe_sleep(struct dubhe *dubhe)
{
	u8 msg[DUBHE_MSG_SLEEP_LEN] = {};
	int ret;

	msg[8] = DUBHE_SLEEP_AUTO;
	reinit_completion(&dubhe->sleeping);
	ret = dubhe_send(dubhe, DUBHE_MSG_SLEEP, msg, sizeof(msg));
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&dubhe->sleeping, DUBHE_SLEEP_TIMEOUT))
		return -ETIMEDOUT;

	return 0;
}

static int dubhe_wake(struct dubhe *dubhe)
{
	reinit_completion(&dubhe->running);
	dubhe_pulse_wakeup(dubhe);

	/* It does not listen before it says so */
	if (!wait_for_completion_timeout(&dubhe->awake, DUBHE_SLEEP_TIMEOUT))
		return -ETIMEDOUT;

	return dubhe_run(dubhe);
}

static int dubhe_start(struct dubhe *dubhe, const u8 *data, size_t len)
{
	int ret;

	gpiod_set_value_cansleep(dubhe->reset, 1);
	usleep_range(2000, 3000);

	serdev_device_set_baudrate(dubhe->serdev, DUBHE_BOOT_BAUD);
	dubhe->req_len = 0;
	dubhe->in_frame = false;
	dubhe->escape = false;
	reinit_completion(&dubhe->req_done);
	reinit_completion(&dubhe->ready);
	reinit_completion(&dubhe->running);
	WRITE_ONCE(dubhe->booting, true);

	dubhe_pulse_wakeup(dubhe);
	gpiod_set_value_cansleep(dubhe->reset, 0);

	ret = dubhe_load_firmware(dubhe, data, len);
	if (ret)
		return ret;

	/* The ready message is sent once and may be lost: configure anyway */
	wait_for_completion_timeout(&dubhe->ready, msecs_to_jiffies(200));

	return dubhe_run(dubhe);
}

/* The receiver starts from nothing, but the driver knows more */
static void dubhe_reset_state(struct dubhe *dubhe)
{
	scoped_guard(mutex, &dubhe->nav_lock) {
		if (ktime_get_boottime_seconds() - dubhe->nav_time >
		    DUBHE_NAV_MAX_AGE)
			dubhe_nav_init(&dubhe->nav);
		else
			dubhe_nav_restart(&dubhe->nav);
	}

	dubhe->last_msec = 0;
	dubhe->search_msec = 0;
	dubhe->sbas_msec = 0;
	dubhe->predictions = 0;
}

static void dubhe_start_work(struct work_struct *work)
{
	struct dubhe *dubhe = container_of(to_delayed_work(work), struct dubhe,
					   start_work);
	struct device *dev = &dubhe->serdev->dev;
	const struct firmware *fw;
	u32 skip, len;
	int i, ret;

	if (dubhe->started) {
		dev_warn(dev, "receiver stopped responding, restarting\n");
		dubhe->started = false;
		gpiod_set_value_cansleep(dubhe->reset, 1);
		/* Let what was received before arrive */
		msleep(20);
		dubhe_reset_state(dubhe);
	}

	if (dubhe->asleep) {
		dubhe->asleep = false;
		ret = dubhe_wake(dubhe);
		if (!ret) {
			dubhe->started = true;
			schedule_delayed_work(&dubhe->start_work,
					      DUBHE_SILENT_TIME);
			dev_dbg(dev, "receiver woke up\n");
		}
		if (!ret || ret == -ECANCELED)
			return;
		dev_dbg(dev, "failed to wake up: %d\n", ret);
	}

	ret = request_firmware(&fw, DUBHE_FIRMWARE, dev);
	if (ret) {
		dev_err(dev, "failed to load " DUBHE_FIRMWARE ": %d\n", ret);
		return;
	}

	ret = -EINVAL;
	if (fw->size < DUBHE_FW_HDR_LEN ||
	    memcmp(fw->data, DUBHE_FW_MAGIC, sizeof(DUBHE_FW_MAGIC)))
		goto out;

	/* The first part of the file is not needed for a normal start */
	skip = get_unaligned_le32(fw->data + 16);
	len = get_unaligned_le32(fw->data + 20);
	if (skip > fw->size - DUBHE_FW_HDR_LEN ||
	    len > fw->size - DUBHE_FW_HDR_LEN - skip)
		goto out;

	for (i = 0; i < DUBHE_START_TRIES; i++) {
		ret = dubhe_start(dubhe, fw->data + DUBHE_FW_HDR_LEN + skip,
				  len);
		if (!ret || ret == -ECANCELED)
			break;
		dev_dbg(dev, "start attempt %d failed: %d\n", i + 1, ret);
	}

	if (ret)
		gpiod_set_value_cansleep(dubhe->reset, 1);
	/* When closing, the work is disabled and this does nothing */
	schedule_delayed_work(&dubhe->start_work,
			      ret ? DUBHE_RETRY_TIME : DUBHE_SILENT_TIME);

out:
	if (ret && ret != -ECANCELED)
		dev_err(dev, "failed to start receiver: %d\n", ret);
	else if (!ret)
		dev_dbg(dev, "receiver running\n");
	dubhe->started = !ret;
	release_firmware(fw);
}

static void dubhe_power_off(struct dubhe *dubhe)
{
	gpiod_set_value_cansleep(dubhe->reset, 1);
	regulator_disable(dubhe->vcc);
	dubhe->asleep = false;
}

static void dubhe_sleep_work(struct work_struct *work)
{
	struct dubhe *dubhe = container_of(to_delayed_work(work), struct dubhe,
					   sleep_work);

	guard(mutex)(&dubhe->lock);

	if (!dubhe->active && dubhe->asleep) {
		dubhe_power_off(dubhe);
		dev_dbg(&dubhe->serdev->dev, "power off\n");
	}
}

static int dubhe_begin(struct dubhe *dubhe)
{
	int ret;

	cancel_delayed_work(&dubhe->sleep_work);

	if (!dubhe->asleep) {
		ret = regulator_enable(dubhe->vcc);
		if (ret)
			return ret;
		msleep(20);
	}

	dubhe_reset_state(dubhe);
	WRITE_ONCE(dubhe->stopping, false);
	WRITE_ONCE(dubhe->booting, false);
	reinit_completion(&dubhe->awake);
	dubhe->started = false;
	dubhe->in_frame = false;
	dubhe->escape = false;

	ret = serdev_device_open(dubhe->serdev);
	if (ret) {
		dubhe_power_off(dubhe);
		return ret;
	}
	serdev_device_set_flow_control(dubhe->serdev, false);
	serdev_device_set_baudrate(dubhe->serdev, DUBHE_RUN_BAUD);

	/* Loading the firmware takes over ten seconds */
	enable_delayed_work(&dubhe->start_work);
	schedule_delayed_work(&dubhe->start_work, 0);

	return 0;
}

static void dubhe_end(struct dubhe *dubhe, bool may_sleep)
{
	WRITE_ONCE(dubhe->stopping, true);
	complete(&dubhe->req_done);
	complete(&dubhe->ready);
	complete(&dubhe->running);
	complete(&dubhe->awake);
	disable_delayed_work_sync(&dubhe->start_work);

	dubhe->asleep = may_sleep && dubhe->started && !dubhe_sleep(dubhe);
	serdev_device_close(dubhe->serdev);

	if (dubhe->asleep)
		schedule_delayed_work(&dubhe->sleep_work, DUBHE_SLEEP_TIME);
	else
		dubhe_power_off(dubhe);
}

static int dubhe_open(struct gnss_device *gdev)
{
	struct dubhe *dubhe = gnss_get_drvdata(gdev);
	int ret;

	guard(mutex)(&dubhe->lock);

	ret = dubhe_begin(dubhe);
	if (!ret)
		dubhe->active = true;

	return ret;
}

static void dubhe_close(struct gnss_device *gdev)
{
	struct dubhe *dubhe = gnss_get_drvdata(gdev);

	guard(mutex)(&dubhe->lock);

	if (dubhe->active)
		dubhe_end(dubhe, true);
	dubhe->active = false;
}

static const struct gnss_operations dubhe_gnss_ops = {
	.open	= dubhe_open,
	.close	= dubhe_close,
};

static struct dubhe *kobj_to_dubhe(struct kobject *kobj)
{
	return gnss_get_drvdata(container_of(kobj_to_dev(kobj),
					     struct gnss_device, dev));
}

/*
 * User space can keep these data over a reboot, or make them from downloaded
 * orbits, for a faster start. The layout is part of the ABI, see
 * Documentation/ABI/testing/sysfs-class-gnss-dubhe.
 */
static ssize_t navigation_data_read(struct file *file, struct kobject *kobj,
				    const struct bin_attribute *attr,
				    char *buf, loff_t off, size_t count)
{
	struct dubhe *dubhe = kobj_to_dubhe(kobj);
	bool ok;

	struct dubhe_saved *saved __free(kfree) = kzalloc(sizeof(*saved),
							  GFP_KERNEL);
	if (!saved)
		return -ENOMEM;

	scoped_guard(mutex, &dubhe->nav_lock)
		ok = dubhe_nav_save(&dubhe->nav,
				    ktime_to_ms(ktime_get_boottime()),
				    ktime_to_ms(ktime_get_real()), saved);
	if (!ok)
		return -ENODATA;

	return memory_read_from_buffer(buf, count, &off, saved, sizeof(*saved));
}

static ssize_t navigation_data_write(struct file *file, struct kobject *kobj,
				     const struct bin_attribute *attr,
				     char *buf, loff_t off, size_t count)
{
	struct dubhe *dubhe = kobj_to_dubhe(kobj);
	s64 now = ktime_to_ms(ktime_get_boottime());

	/* All of it has to come at once */
	BUILD_BUG_ON(sizeof(struct dubhe_saved) > PAGE_SIZE);
	if (off || count != sizeof(struct dubhe_saved))
		return -EINVAL;

	struct dubhe_saved *saved __free(kfree) = kmemdup(buf, count,
							  GFP_KERNEL);
	if (!saved)
		return -ENOMEM;

	guard(mutex)(&dubhe->lock);
	guard(mutex)(&dubhe->nav_lock);
	if (dubhe->active) {
		if (!dubhe_nav_assist(&dubhe->nav, now,
				      ktime_to_ms(ktime_get_real()), saved))
			return -EINVAL;
		WRITE_ONCE(dubhe->assisted, true);
		return count;
	}

	if (!dubhe_nav_restore(&dubhe->nav, now, ktime_to_ms(ktime_get_real()),
			       saved))
		return -EINVAL;
	dubhe->nav_time = div_s64(dubhe->nav.ref_now, MSEC_PER_SEC);

	return count;
}

static const BIN_ATTR_ADMIN_RW(navigation_data, sizeof(struct dubhe_saved));

static const struct bin_attribute *const dubhe_bin_attrs[] = {
	&bin_attr_navigation_data,
	NULL
};

static const struct attribute_group dubhe_group = {
	.bin_attrs = dubhe_bin_attrs,
};

static const struct attribute_group *dubhe_groups[] = {
	&dubhe_group,
	NULL
};

static int dubhe_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct gnss_device *gdev;
	struct dubhe *dubhe;
	int ret;

	if (!kernel_fpu_available())
		return dev_err_probe(dev, -ENODEV, "no floating point unit\n");

	dubhe = devm_kzalloc(dev, sizeof(*dubhe), GFP_KERNEL);
	if (!dubhe)
		return -ENOMEM;

	dubhe->serdev = serdev;
	dubhe_nav_init(&dubhe->nav);
	INIT_DELAYED_WORK(&dubhe->start_work, dubhe_start_work);
	disable_delayed_work(&dubhe->start_work);	/* until it is opened */
	INIT_DELAYED_WORK(&dubhe->sleep_work, dubhe_sleep_work);
	init_completion(&dubhe->req_done);
	init_completion(&dubhe->ready);
	init_completion(&dubhe->running);
	init_completion(&dubhe->awake);
	init_completion(&dubhe->sleeping);
	ret = devm_mutex_init(dev, &dubhe->lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &dubhe->nav_lock);
	if (ret)
		return ret;

	dubhe->vcc = devm_regulator_get(dev, "vcc");
	if (IS_ERR(dubhe->vcc))
		return dev_err_probe(dev, PTR_ERR(dubhe->vcc),
				     "failed to get supply\n");

	dubhe->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(dubhe->reset))
		return dev_err_probe(dev, PTR_ERR(dubhe->reset),
				     "failed to get reset GPIO\n");

	dubhe->wakeup = devm_gpiod_get(dev, "wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(dubhe->wakeup))
		return dev_err_probe(dev, PTR_ERR(dubhe->wakeup),
				     "failed to get wakeup GPIO\n");

	serdev_device_set_drvdata(serdev, dubhe);
	serdev_device_set_client_ops(serdev, &dubhe_serdev_ops);

	gdev = gnss_allocate_device(dev);
	if (!gdev)
		return -ENOMEM;

	gdev->type = GNSS_TYPE_NMEA;
	gdev->ops = &dubhe_gnss_ops;
	gdev->dev.groups = dubhe_groups;
	gnss_set_drvdata(gdev, dubhe);
	dubhe->gdev = gdev;

	ret = gnss_register_device(gdev);
	if (ret)
		gnss_put_device(gdev);

	return ret;
}

static void dubhe_remove(struct serdev_device *serdev)
{
	struct dubhe *dubhe = serdev_device_get_drvdata(serdev);

	gnss_deregister_device(dubhe->gdev);
	cancel_delayed_work_sync(&dubhe->sleep_work);
	if (dubhe->asleep)
		dubhe_power_off(dubhe);
	gnss_put_device(dubhe->gdev);
}

static int dubhe_suspend(struct device *dev)
{
	struct dubhe *dubhe = dev_get_drvdata(dev);

	guard(mutex)(&dubhe->lock);

	if (dubhe->active)
		dubhe_end(dubhe, false);
	else if (dubhe->asleep)
		dubhe_power_off(dubhe);

	return 0;
}

static int dubhe_resume(struct device *dev)
{
	struct dubhe *dubhe = dev_get_drvdata(dev);
	int ret = 0;

	guard(mutex)(&dubhe->lock);

	if (dubhe->active) {
		ret = dubhe_begin(dubhe);
		if (ret)
			dubhe->active = false;
	}

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(dubhe_pm_ops, dubhe_suspend, dubhe_resume);

static const struct of_device_id dubhe_of_match[] = {
	{ .compatible = "marvell,dubhe-gnss" },
	{ }
};
MODULE_DEVICE_TABLE(of, dubhe_of_match);

static struct serdev_device_driver dubhe_driver = {
	.driver	= {
		.name		= "gnss-dubhe",
		.of_match_table	= dubhe_of_match,
		.pm		= pm_sleep_ptr(&dubhe_pm_ops),
	},
	.probe	= dubhe_probe,
	.remove	= dubhe_remove,
};
module_serdev_device_driver(dubhe_driver);

MODULE_DESCRIPTION("Marvell Dubhe GNSS receiver driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(DUBHE_FIRMWARE);
