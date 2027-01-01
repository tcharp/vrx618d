// SPDX-License-Identifier: GPL-2.0-only
/*
 * vrx618d - control daemon for the MaxLinear VRX618/VRX619 DSL chips
 *
 * Copyright (C) 2026 Marc Torlo <github@torlo.de>
 *
 * Brings a DSL line up and keeps it up, using nothing but the ioctl
 * interface of the open PMI driver (drv_dsl_pmi_interface.h):
 *
 *   - sets the driver up and lets it load the chip's firmware
 *   - configures the firmware and activates the line
 *   - tells the datapath driver when the line enters and leaves showtime
 *   - activates the line again when the firmware falls back to "ready"
 *   - writes the state of the line to a JSON file and drives an LED
 *   - notices when the datapath stops moving packets although the line is
 *     in showtime, and restarts first the datapath and then everything
 *
 * The firmware (xcpe_fw.bin, aca_fw.bin in /lib/firmware/09AA) is not part
 * of this program and has to be taken from a vendor's image.
 *
 * Usage: vrx618d [-d device] [-s status.json] [-l led] [-n netdev]
 *                [-i seconds] [-v]
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/stat.h>

#include "drv_dsl_pmi_interface.h"
#include "vrx618_tables.h"

#define MAX_WORDS		248	/* 496 bytes of payload */

/* Messages that are not in the open header; names are ours. */
#define MSG_MODEM_STATE_GET	0x0200
#define MSG_XTSE_STATUS		0x0201	/* word 1 bit 2: the line runs VDSL2 */
#define MSG_FAIL_REASON		0x0205	/* event when the line fails */
#define MSG_MODEM_STATE_SET	0x8100
#define MSG_OPERATOR_CONFIG	0x8106
#define MSG_SHOWTIME_START	0x8108	/* 1 when showtime begins, 0 after it has ended */
#define MSG_TX_ERROR_CONTROL	0x8913
#define MSG_TEST_PARAMS_REQUEST	0x835A
#define MSG_LINE_STATUS_US	0x0344
#define MSG_LINE_STATUS_DS	0x0345
#define MSG_BEARER_STATUS_US	0x0602
#define MSG_BEARER_STATUS_DS	0x0604
#define MSG_LINE_COUNTERS_NE	0x0A03
#define MSG_LINE_COUNTERS_FE	0x0A05
#define MSG_CHAN_COUNTERS_NE	0x0A09
#define MSG_RTX_COUNTERS_US	0x0A2D	/* retransmission, upstream */
#define MSG_RTX_COUNTERS_DS	0x0A2F	/* retransmission, downstream */
#define MSG_CHAN_COUNTERS_FE	0x0A0B
#define MSG_SELECTED_PROFILE	0x03CD
#define MSG_RA_MODE_US		0x03D9	/* rate adaptation mode as in G.997.1 */
#define MSG_RA_MODE_DS		0x03DB
#define MSG_TEST_PARAMS_EVT	0x035B	/* event: values measured by the other end */
#define MSG_OLR_STATS_US	0x035F
#define MSG_RTX_PM_DS		0x0A0C	/* retransmission, receiving side here */
#define MSG_RTX_PM_US		0x0A2B
#define MSG_DATAPATH_COUNTERS	0x1333
#define MSG_OLR_STATS_DS	0x0360
#define MSG_TEMP_READ		0x0362	/* temperatures of the DSL chip */

/*
 * The modem state is one bit of a 32 bit word (words 0 and 1 of the state
 * message, low word first). The names of the states between "handshake"
 * and "showtime" are guesses from the order they appear in.
 */
#define ST_BOOT		0x00000001
#define ST_RESET	0x00000002
#define ST_READY	0x00000004
#define ST_ACTIVATE	0x00000008	/* what is written to start the handshake */
#define ST_HANDSHAKE	0x00000068	/* 0x8, 0x20, 0x40 */
#define ST_FAIL		0x00000010	/* between two tries, and after a loss */
#define ST_TRAINING	0x00007400	/* 0x400, 0x1000, 0x2000, 0x4000 */
#define ST_PRE_SHOWTIME	0x00010000
#define ST_SHOWTIME	0x00020000
#define ST_NONE		0xffffffff

#define FW_DIR		"/lib/firmware/09AA"

static const char *dev_path = "/dev/dsl_pmi_dev0";
static const char *status_path = "/var/run/vrx618/status.json";
static const char *led_path = "/sys/class/leds/green:dsl";
static const char *netdev = "ptm0";
static const char *dp_stat_path = "/sys/class/dsl_dp/dsl_dp_0/dev_statistic_info";
static int verbose, interval = 5;

static int fd_cmd = -1, fd_evt = -1;
static volatile sig_atomic_t stop, resync;
static unsigned state = ST_NONE;
static double t_showtime;	/* now() when the line came up */
static int dp_down;		/* showtime, but the datapath has refused it */
static unsigned n_showtime, n_activate;
static char fw_version[64] = "";
static unsigned short fail_words[12];
static unsigned n_fail_words, n_stall;

/*
 * HLOG, QLN and SNR of the upstream direction are measured by the other end.
 * The firmware fetches them when asked with MSG_TEST_PARAMS_REQUEST (bit 0
 * HLOG, bit 1 QLN, bit 2 SNR) and hands them over in pieces as events:
 *
 *   word 0   bits 0..7 the kind (1, 2, 4), bit 15 last piece, bit 14 nothing
 *            to hand over (seen for the SNR right after the line came up)
 *   word 1   first group of this piece
 *   word 2   last group of this piece
 *   word 3   seen as 1
 *   then     HLOG: 16 bit per group, high byte first, 0x3FF none
 *            QLN, SNR: one byte per group, 0xFF none
 *
 * 512 groups each. They are kept in a file for vrx618stat.
 */
#define US_GROUPS	512
#define US_KINDS	3	/* 0 HLOG, 1 QLN, 2 SNR */
#define US_QUIET	20	/* s at most in which nothing is sent, see us_quiet() */
#define SNR_RETRY	120	/* s between two requests while there is no SNR */
#define SNR_AGAIN	900	/* and once there is one */

static const char *us_path = "/var/run/vrx618/upstream_params";
static short us_val[US_KINDS][US_GROUPS];
static unsigned us_have;	/* bit per kind: a whole set has arrived */
static double t_snr_req;
static int us_wait;		/* HLOG and QLN have been asked for, the line just came up */

static void say(int prio, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vsyslog(prio, fmt, ap);
	va_end(ap);
}

static double now(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec + t.tv_nsec / 1e9;
}

static const char *state_name(unsigned s)
{
	if (s == ST_NONE)
		return "unknown";
	if (s & ST_SHOWTIME)
		return "showtime";
	if (s & ST_PRE_SHOWTIME)
		return "entering showtime";
	if (s & ST_TRAINING)
		return "training";
	if (s & ST_HANDSHAKE)
		return "handshake";
	if (s & ST_FAIL)
		return "fail";
	if (s & ST_READY)
		return "ready";
	if (s & ST_RESET)
		return "reset";
	if (s & ST_BOOT)
		return "boot";
	return "other";
}

static void led(const char *mode)
{
	char p[160];
	FILE *f;

	snprintf(p, sizeof(p), "%s/trigger", led_path);
	f = fopen(p, "w");
	if (!f)
		return;
	fputs(!strcmp(mode, "blink") ? "timer" : "none", f);
	fclose(f);
	if (!strcmp(mode, "blink"))
		return;
	snprintf(p, sizeof(p), "%s/brightness", led_path);
	f = fopen(p, "w");
	if (!f)
		return;
	fputs(!strcmp(mode, "on") ? "255" : "0", f);
	fclose(f);
}

/* What the firmware returned for the last message, 0 if it took it */
static unsigned msg_ret;

/* Sends a message and reads its answer. Returns the bytes of the answer, <0 on error. */
static int msg_send(unsigned id, const unsigned short *wr, unsigned nwords, unsigned short *ack)
{
	struct dsl_pmi_ioctl_dev_message_send_s a;
	unsigned short wbuf[MAX_WORDS], abuf[MAX_WORDS];
	int r;

	if (nwords > MAX_WORDS)
		return -1;
	memset(&a, 0, sizeof(a));
	memset(wbuf, 0, sizeof(wbuf));
	memset(abuf, 0, sizeof(abuf));
	memcpy(wbuf, wr, nwords * 2);
	a.cntrl.nlength = sizeof(a);
	a.wrmsg.cntrl.nlength = sizeof(a.wrmsg);
	a.wrmsg.msgid = id;
	a.wrmsg.ppayload = wbuf;
	a.wrmsg.paylsize_byte = nwords * 2;
	a.wrmsg.paylbufsize_byte = nwords * 2;
	a.ackmsg.cntrl.nlength = sizeof(a.ackmsg);
	a.ackmsg.ppayload = abuf;
	a.ackmsg.paylsize_byte = sizeof(abuf);
	a.ackmsg.paylbufsize_byte = sizeof(abuf);

	r = ioctl(fd_cmd, FIO_DSL_PMI_OP_MSG_SEND, &a);
	if (r < 0 || a.cntrl.nerror) {
		say(LOG_ERR, "message %04X failed: %s, nerror=%d, ack nerror=%d", id,
		    r < 0 ? strerror(errno) : "-", a.cntrl.nerror, a.ackmsg.cntrl.nerror);
		return -1;
	}
	msg_ret = a.ackmsg.ret_code;
	if (a.ackmsg.ret_code && verbose)
		say(LOG_DEBUG, "message %04X: firmware returns %04X", id, a.ackmsg.ret_code);
	if (ack)
		memcpy(ack, abuf, sizeof(abuf));
	return a.ackmsg.paylsize_byte;
}

/*
 * Settings of the line, named as in the section "dsl" of /etc/config/network
 * of the other DSL drivers of OpenWrt. One that is not given leaves the
 * message of the tables as it is, so without any of them the firmware gets
 * what it got before there were settings.
 *
 * The messages and their fields are those of the open header
 * lib_dsl_orion_msg_hmh_host_messages.h, which standards and tones belong
 * to a value is taken from the script dsl_control of the VRX518.
 */
static const char *opt_annex, *opt_tone, *opt_line_mode, *opt_xfer_mode;
static int opt_snr_offset;

#define MSG_MULTIMODE_PRIO	0x8501	/* a priority for each standard, FFFF: not used */
#define MSG_HS_TONE_GROUP	0x882A	/* word 0: the carrier sets of the handshake */

enum {	/* the words of MSG_MULTIMODE_PRIO */
	P_FAST, P_VECTOR, P_VFRIENDLY, P_V2, P_A2P_M, P_A1_A, P_A1_B, P_A2_I, P_A2_J,
	P_A2P_I, P_A2P_J, P_A2_A, P_A2_B, P_A2_L1, P_A2_L2, P_A2_M, P_A2P_B, P_A2P_A,
	P_T1413, P_T1413_ETSI_C, P_T1413_TI, P_A1LITE_A, P_WORDS
};
#define P_END	P_WORDS

#define TONE_A43	0x0001
#define TONE_A43C	0x0002
#define TONE_B43	0x0004
#define TONE_B43C	0x0008
#define TONE_J43	0x0020
#define TONE_V43	0x0040

static const struct {
	const char *name;
	int vdsl;			/* VDSL2 is part of it */
	unsigned char adsl[10];		/* best first, P_END at the end */
} annexes[] = {
	{ "a", 1, { P_A2P_A, P_A2P_M, P_A2_A, P_A2_M, P_A2_L1, P_A2_L2, P_A1_A, P_A1LITE_A,
		    P_T1413, P_END } },
	{ "b", 1, { P_A2P_B, P_A2_B, P_A1_B, P_END } },
	{ "j", 1, { P_A2P_J, P_A2P_B, P_A2_J, P_A2_B, P_A1_B, P_END } },
	{ "m", 0, { P_A2P_M, P_A2_M, P_END } },
	{ "at1", 0, { P_T1413, P_END } },
	{ "admt", 0, { P_A1_A, P_END } },
	{ "bdmt", 0, { P_A1_B, P_END } },
	{ "alite", 0, { P_A1LITE_A, P_END } },
	{ "a2", 0, { P_A2_A, P_END } },
	{ "b2", 0, { P_A2_B, P_END } },
	{ "l", 0, { P_A2_L1, P_A2_L2, P_END } },
	{ "m2", 0, { P_A2_M, P_END } },
	{ "a2p", 0, { P_A2P_A, P_END } },
	{ "b2p", 0, { P_A2P_B, P_END } },
	{ "m2p", 0, { P_A2P_M, P_END } },
};

static const struct {
	const char *name;
	unsigned short adsl, vdsl;
} tones[] = {
	{ "a", TONE_A43C | TONE_J43 | TONE_A43, TONE_A43C | TONE_J43 | TONE_A43 },
	{ "av", TONE_A43C | TONE_J43 | TONE_A43, TONE_A43C | TONE_J43 | TONE_A43 | TONE_V43 },
	{ "b", TONE_B43 | TONE_B43C, TONE_B43 },
	{ "bv", TONE_B43 | TONE_B43C, TONE_B43 | TONE_V43 },
};

static int given(const char *o)
{
	return o && *o;
}

/* 1: the line may come up with ADSL / with VDSL2 */
static void line_modes(const unsigned short *prio, int *adsl, int *vdsl)
{
	unsigned i;

	*adsl = *vdsl = 0;
	for (i = 0; i < P_WORDS; i++)
		if (prio[i] != 0xFFFF) {
			if (i == P_VECTOR || i == P_VFRIENDLY || i == P_V2)
				*vdsl = 1;
			else if (i != P_FAST)
				*adsl = 1;
		}
}

/* The standards the line may use. Returns 0 when a value is not known. */
static int build_prio(const unsigned short *tab, unsigned short *w)
{
	unsigned i, k, next = 1;
	int adsl, vdsl;

	memcpy(w, tab, P_WORDS * sizeof(*w));
	if (given(opt_annex)) {
		for (k = 0; k < sizeof(annexes) / sizeof(annexes[0]); k++)
			if (!strcmp(annexes[k].name, opt_annex))
				break;
		if (k == sizeof(annexes) / sizeof(annexes[0]))
			return 0;
		for (i = 0; i < P_WORDS; i++)
			w[i] = 0xFFFF;
		if (annexes[k].vdsl) {
			/* as in the tables: vectoring first, then plain VDSL2 */
			w[P_VECTOR] = next++;
			w[P_V2] = next++;
		}
		for (i = 0; annexes[k].adsl[i] != P_END; i++)
			w[annexes[k].adsl[i]] = next++;
	}
	if (given(opt_line_mode)) {
		int want_adsl = !strcmp(opt_line_mode, "adsl");

		if (!want_adsl && strcmp(opt_line_mode, "vdsl"))
			return 0;
		for (i = 0; i < P_WORDS; i++)
			if ((i == P_VECTOR || i == P_VFRIENDLY || i == P_V2) == want_adsl)
				w[i] = 0xFFFF;
	}
	/* what is left, numbered from 1 in the order it had */
	for (next = 1; next <= P_WORDS; next++) {
		for (k = P_WORDS, i = 0; i < P_WORDS; i++)
			if (w[i] != 0xFFFF && w[i] >= next && (k == P_WORDS || w[i] < w[k]))
				k = i;
		if (k == P_WORDS)
			break;
		w[k] = next;
	}
	line_modes(w, &adsl, &vdsl);
	return adsl || vdsl;
}

/* What is sent for a message of the tables: the message itself, or with
 * the settings worked in. NULL: a setting can not be used.
 */
static const unsigned short *with_settings(const struct vrx618_msg *m, unsigned short *buf)
{
	if (m->id == MSG_MULTIMODE_PRIO && m->nwords == P_WORDS &&
	    (given(opt_annex) || given(opt_line_mode)))
		return build_prio(m->w, buf) ? buf : NULL;
	if (m->id == MSG_HS_TONE_GROUP && m->nwords >= 1 && given(opt_tone)) {
		unsigned short prio[P_WORDS];
		const struct vrx618_msg *p = NULL;
		unsigned k, i;
		int adsl = 1, vdsl = 1;

		for (k = 0; k < sizeof(tones) / sizeof(tones[0]); k++)
			if (!strcmp(tones[k].name, opt_tone))
				break;
		if (k == sizeof(tones) / sizeof(tones[0]))
			return NULL;
		/* the tones of the kinds of line that are in use */
		for (i = 0; i < sizeof(vrx618_activate) / sizeof(vrx618_activate[0]); i++)
			if (vrx618_activate[i].id == MSG_MULTIMODE_PRIO &&
			    vrx618_activate[i].nwords == P_WORDS)
				p = &vrx618_activate[i];
		if (p && build_prio(p->w, prio))
			line_modes(prio, &adsl, &vdsl);
		memcpy(buf, m->w, m->nwords * sizeof(*buf));
		buf[0] = (adsl ? tones[k].adsl : 0) | (vdsl ? tones[k].vdsl : 0);
		return buf;
	}
	return m->w;
}

static int dump_only;	/* print the messages instead of sending them */
static int attach;	/* take over a line that is up instead of starting one */
static volatile sig_atomic_t handover;	/* end without taking the line down */
static int test_reads;	/* only read the status of a running line this often */

static int send_table(const char *name, const struct vrx618_msg *t, unsigned n)
{
	unsigned short buf[VRX618_MSG_MAX_WORDS];
	const unsigned short *w;
	unsigned i, k;

	for (i = 0; i < n; i++) {
		w = with_settings(&t[i], buf);
		if (!w) {
			say(LOG_ERR, "%s: a setting of the line is not known (annex %s, tone %s, line mode %s)",
			    name, given(opt_annex) ? opt_annex : "-", given(opt_tone) ? opt_tone : "-",
			    given(opt_line_mode) ? opt_line_mode : "-");
			return -1;
		}
		if (dump_only) {
			printf("%s %04X %u", name, t[i].id, t[i].nwords);
			for (k = 0; k < t[i].nwords; k++)
				printf(" %04X", w[k]);
			putchar('\n');
			continue;
		}
		if (msg_send(t[i].id, w, t[i].nwords, NULL) < 0) {
			say(LOG_ERR, "%s: message %u of %u (%04X) failed", name, i + 1, n, t[i].id);
			return -1;
		}
	}
	return 0;
}

static void note_state(unsigned s, const char *src)
{
	if (s == state)
		return;
	/*
	 * The firmware tries the handshake again and again (0x8, 0x20, 0x10)
	 * until the other end answers: only the first step of a new phase
	 * is worth a line in the log.
	 */
	if (verbose || state == ST_NONE || strcmp(state_name(s), state_name(state))) {
		int retry = (s & (ST_FAIL | ST_HANDSHAKE)) && state != ST_NONE &&
			    (state & (ST_FAIL | ST_HANDSHAKE));

		if (verbose || !retry)
			say(LOG_INFO, "state %05X (%s) after %05X [%s]", s, state_name(s),
			    state == ST_NONE ? 0 : state, src);
	}
	state = s;
}

static void us_write(void)
{
	static const char *const name[US_KINDS] = { "hlog", "qln", "snr" };
	char tmp[256];
	unsigned k, i;
	FILE *f;

	snprintf(tmp, sizeof(tmp), "%s.new", us_path);
	f = fopen(tmp, "w");
	if (!f)
		return;
	for (k = 0; k < US_KINDS; k++) {
		if (!(us_have & (1u << k)))
			continue;
		fputs(name[k], f);
		for (i = 0; i < US_GROUPS; i++)
			fprintf(f, " %d", us_val[k][i]);
		fputc('\n', f);
	}
	fclose(f);
	rename(tmp, us_path);
}

static void us_forget(void)
{
	us_have = 0;
	unlink(us_path);
}

/*
 * The firmware fetches HLOG and QLN only right after the line came up, which
 * takes about 11 s. What is sent to it in this time can make it give up: it
 * then says that there are none, and says so again until the line comes up
 * the next time. So nothing is sent until both are there, or for US_QUIET
 * seconds. The events are still taken, a line that goes down is seen.
 */
static int us_quiet(void)
{
	return us_wait && (us_have & 3) != 3 && now() - t_showtime < US_QUIET;
}

static const char *const us_name[] = { "HLOG", "QLN", "SNR" };

static void test_params_evt(const unsigned short *w, unsigned nbytes)
{
	unsigned kind, k, first, last, i, n;

	if (nbytes < 6)
		return;
	kind = w[0] & 0xff;
	k = kind == 1 ? 0 : kind == 2 ? 1 : kind == 4 ? 2 : US_KINDS;
	if (k == US_KINDS)
		return;
	if (w[0] & 0x4000) {
		say(LOG_INFO, "upstream %s of the other end: the firmware has none (%04X)",
		    us_name[k], w[0]);
		return;
	}
	if (nbytes < 8)
		return;
	if (w[1] == 0)
		say(LOG_INFO, "upstream %s of the other end: first piece", us_name[k]);
	first = w[1];
	last = w[2];
	if (first == 0) {
		for (i = 0; i < US_GROUPS; i++)
			us_val[k][i] = -1;
	}
	n = (nbytes - 8) / (k == 0 ? 2 : 1);
	for (i = 0; i < n && first + i <= last && first + i < US_GROUPS; i++) {
		unsigned v;

		if (k == 0) {
			v = ((w[4 + i] & 0xff) << 8) | (w[4 + i] >> 8);
			us_val[k][first + i] = v == 0x3FF ? -1 : (short)v;
		} else {
			v = (w[4 + i / 2] >> (8 * (i & 1))) & 0xff;
			us_val[k][first + i] = v == 0xFF ? -1 : (short)v;
		}
	}
	if (w[0] & 0x8000) {
		if (!(us_have & (1u << k)))
			say(LOG_INFO, "upstream %s of the other end received", us_name[k]);
		us_have |= 1u << k;
		us_write();
	}
}

static void drain_events(int timeout_ms)
{
	struct pollfd p = { .fd = fd_evt, .events = POLLIN };
	unsigned short payl[MAX_WORDS];
	double end = now() + timeout_ms / 1000.0;

	for (;;) {
		struct dsl_pmi_ioctl_dev_message_s m;
		int left = (int)((end - now()) * 1000);

		if (stop || poll(&p, 1, left > 0 ? left : 0) <= 0) {
			if (stop || now() >= end)
				break;
			continue;
		}
		memset(&m, 0, sizeof(m));
		memset(payl, 0, sizeof(payl));
		m.cntrl.nlength = sizeof(m);
		m.ppayload = payl;
		m.paylsize_byte = sizeof(payl);
		m.paylbufsize_byte = sizeof(payl);
		if (ioctl(fd_evt, FIO_DSL_PMI_OP_AUTOMSG_READ, &m) < 0)
			return;
		if (!m.paylsize_byte && !m.msgid)
			return;
		if (m.msgid == MSG_MODEM_STATE_GET && m.paylsize_byte >= 4) {
			note_state(payl[0] | ((unsigned)payl[1] << 16), "event");
		} else if (m.msgid == MSG_FAIL_REASON) {
			n_fail_words = m.paylsize_byte / 2;
			if (n_fail_words > sizeof(fail_words) / sizeof(fail_words[0]))
				n_fail_words = sizeof(fail_words) / sizeof(fail_words[0]);
			memcpy(fail_words, payl, n_fail_words * 2);
		} else if (m.msgid == MSG_TEST_PARAMS_EVT) {
			test_params_evt(payl, m.paylsize_byte);
		}
	}
}

static int state_get(void)
{
	unsigned short req = 6, ack[MAX_WORDS];
	int n = msg_send(MSG_MODEM_STATE_GET, &req, 1, ack);

	if (n < 4)
		return -1;
	note_state(ack[0] | ((unsigned)ack[1] << 16), "poll");
	return 0;
}

static int state_set(unsigned s)
{
	unsigned short w[2] = { s, 0 };

	return msg_send(MSG_MODEM_STATE_SET, w, 2, NULL) < 0 ? -1 : 0;
}

/* Waits until the state has one of the bits in mask. */
static int wait_state(unsigned mask, int sec)
{
	double end = now() + sec;

	while (!stop && now() < end) {
		drain_events(100);
		if (state_get() == 0 && (state & mask))
			return 0;
	}
	if (!stop)
		say(LOG_ERR, "state %05X not reached in %d s, still %05X", mask, sec,
		    state == ST_NONE ? 0 : state);
	return -1;
}

static int dp_state_set(unsigned st, unsigned tc)
{
	struct dsl_pmi_ioctl_dp_dev_cfg_state_s a;

	memset(&a, 0, sizeof(a));
	a.cntrl.nlength = sizeof(a);
	a.dp_dev_cfg_state = st;
	a.dp_dev_tc_mode = tc;
	if (ioctl(fd_cmd, FIO_DSL_PMI_DP_DEV_CFG_STATE_SET, &a) < 0 || a.cntrl.nerror) {
		say(LOG_ERR, "datapath state %u: %s, nerror=%d, dp=%d", st, strerror(errno),
		    a.cntrl.nerror, a.dp_op_nerror);
		return -1;
	}
	return 0;
}

static int dp_showtime(unsigned on)
{
	struct dsl_pmi_ioctl_dp_showtime_cfg_s a;

	memset(&a, 0, sizeof(a));
	a.cntrl.nlength = sizeof(a);
	a.dp_showtime_cfg = on;
	if (ioctl(fd_cmd, FIO_DSL_PMI_DP_SHOWTIME_STATE_SET, &a) < 0 || a.cntrl.nerror) {
		say(LOG_ERR, "datapath showtime %u: %s, nerror=%d, dp=%d", on, strerror(errno),
		    a.cntrl.nerror, a.dp_op_nerror);
		return -1;
	}
	return 0;
}

/* A second handle that gets the events of the firmware. It belongs to the
 * handle only and sends nothing to the firmware.
 */
static int events_init(void)
{
	struct dsl_pmi_ioctl_dev_auto_msg_ctrl_s e;

	fd_evt = open(dev_path, O_RDWR);
	if (fd_evt < 0) {
		say(LOG_ERR, "%s: %s", dev_path, strerror(errno));
		return -1;
	}
	memset(&e, 0, sizeof(e));
	e.cntrl.nlength = sizeof(e);
	e.n_evt_buffers = 8;	/* the pieces of the upstream values come in a row */
	e.devicemsg_mask = 1;
	if (ioctl(fd_evt, FIO_DSL_PMI_DEV_AUTOMSG_CTRL_SET, &e) < 0 || e.cntrl.nerror) {
		say(LOG_ERR, "event setup: %s, nerror=%d", strerror(errno), e.cntrl.nerror);
		return -1;
	}
	return 0;
}

static int driver_init(void)
{
	struct dsl_pmi_ioctl_drv_config_set_s d;
	struct dsl_pmi_ioctl_dev_config_s c;
	struct dsl_pmi_ioctl_dev_fw_download_s f;

	memset(&d, 0, sizeof(d));
	d.cntrl.nlength = sizeof(d);
	d.n_used_devices = 1;
	d.drvcmd_last = DSL_PMI_IOCTL_DRV_CMD_LAST_ENTRY;
	d.devcmd_last = DSL_PMI_IOCTL_DEV_CMD_LAST_ENTRY;
	d.opcmd_last = DSL_PMI_IOCTL_OP_CMD_LAST_ENTRY;
	d.dpcmd_last = DSL_PMI_IOCTL_DP_CMD_LAST_ENTRY;
	d.drrcmd_last = DSL_PMI_IOCTL_DRR_CMD_LAST_ENTRY;
	if (ioctl(fd_cmd, FIO_DSL_PMI_DRV_CONFIG_SET, &d) < 0 || d.cntrl.nerror) {
		say(LOG_ERR, "driver setup: %s, nerror=%d (driver not freshly loaded?)",
		    strerror(errno), d.cntrl.nerror);
		return -1;
	}
	memset(&c, 0, sizeof(c));
	c.cntrl.nlength = sizeof(c);
	c.pcie_devif_num = 0;
	c.n_irq = 99;	/* the driver polls the chip itself */
	if (ioctl(fd_cmd, FIO_DSL_PMI_DEV_CONFIG_SET, &c) < 0 || c.cntrl.nerror) {
		say(LOG_ERR, "device setup: %s, nerror=%d", strerror(errno), c.cntrl.nerror);
		return -1;
	}
	if (events_init() < 0)
		return -1;
	/* No image passed: the driver loads xcpe_fw.bin through request_firmware. */
	memset(&f, 0, sizeof(f));
	f.cntrl.nlength = sizeof(f);
	if (ioctl(fd_cmd, FIO_DSL_PMI_DEV_FW_DOWNLOAD, &f) < 0 || f.cntrl.nerror) {
		say(LOG_ERR, "firmware download: %s, nerror=%d", strerror(errno), f.cntrl.nerror);
		return -1;
	}
	return 0;
}

/* The version is a string like "Rel_V12.9.1.2.1.6" inside the firmware file. */
static void read_fw_version(void)
{
	static const char key[] = "Rel_V";
	char buf[65536];
	size_t n, i, k = 0;
	FILE *f = fopen(FW_DIR "/xcpe_fw.bin", "rb");

	if (!f)
		return;
	while ((n = fread(buf, 1, sizeof(buf), f)) > 0) {
		for (i = 0; i < n; i++) {
			if (k < sizeof(key) - 1) {
				k = (buf[i] == key[k]) ? k + 1 : (buf[i] == key[0]);
				continue;
			}
			if ((buf[i] >= '0' && buf[i] <= '9') || buf[i] == '.') {
				size_t l = strlen(fw_version);

				if (l + 1 < sizeof(fw_version)) {
					fw_version[l] = buf[i];
					fw_version[l + 1] = '\0';
				}
				continue;
			}
			fclose(f);
			return;
		}
	}
	fclose(f);
}

struct dir_status {
	unsigned net_rate, act_rate;	/* kbit/s */
	unsigned inp;			/* 0.1 symbols */
	unsigned delay;			/* as the firmware gives it */
	int retx;			/* retransmission is in use */
	int latn, satn, snr, actatp;	/* 0.1 dB, 0.1 dBm */
	unsigned attndr;		/* bit/s */
	unsigned fecs, es, ses, loss, uas, cv, fec;
	unsigned mineftr;		/* kbit/s, 0 = not known */
	int dp_zero;			/* all data path counters are 0 */
	int bitswap;			/* bit swaps were carried out */
	unsigned snr_mode;		/* ACTSNRMODE of G.997.1, 0 = not known */
	unsigned tones;			/* subcarriers in use, 0 = not known */
	unsigned ra_mode;		/* RA-MODE of G.997.1, 0 = not known */
};

static unsigned u32(const unsigned short *w, unsigned i)
{
	return w[i] | ((unsigned)w[i + 1] << 16);
}

/*
 * The firmware counts errors in intervals of 3276.8 s. An answer has the
 * time within the running interval in 0.1 s, the counters of the running
 * interval and those of the interval before. The sums since the line came
 * up are kept here: the interval before is added when a new one has begun,
 * and what the running interval had counted before showtime is left out.
 * For that an answer has to be read at least once in an interval.
 */
#define ACC_MAX		5

struct acc {
	unsigned long long done[ACC_MAX];	/* intervals that are over */
	unsigned cur[ACC_MAX], base[ACC_MAX];	/* running interval; what it had at showtime */
	unsigned ts;
	int valid;
};

static struct acc acc_line[2];		/* 0 this end, 1 the other end */
static struct acc acc_chan[2][2];	/* the same, and the bearer channel */
static struct acc acc_rtx[2];		/* 0 downstream, 1 upstream */
static double t_rtx;

static void acc_forget(void)
{
	memset(acc_line, 0, sizeof(acc_line));
	memset(acc_chan, 0, sizeof(acc_chan));
	memset(acc_rtx, 0, sizeof(acc_rtx));
	t_rtx = 0;
}

/* a: the answer; the words where the time, the n counters of the running
 * interval and those of the interval before begin; a counter has two words
 */
static void acc_take(struct acc *r, const unsigned short *a, unsigned ts_at,
		     unsigned cur_at, unsigned prev_at, unsigned n)
{
	unsigned ts = u32(a, ts_at), k, v;

	for (k = 0; k < n; k++) {
		if (r->valid && ts < r->ts) {
			/* a new interval: the last one is complete now */
			v = u32(a, prev_at + 2 * k);
			r->done[k] += v > r->base[k] ? v - r->base[k] : 0;
			r->base[k] = 0;
		}
		r->cur[k] = u32(a, cur_at + 2 * k);
		if (!r->valid)
			r->base[k] = r->cur[k];
	}
	r->ts = ts;
	r->valid = 1;
}

static unsigned long long acc_sum(const struct acc *r, unsigned k)
{
	return r->done[k] + (r->cur[k] > r->base[k] ? r->cur[k] - r->base[k] : 0);
}

/*
 * Retransmission counters (G.998.4): words 0-1 the time, 2-3 the
 * retransmitted, 4-5 the corrected and 6-7 the uncorrected DTUs of the
 * running interval, 10-15 the same three of the interval before. Which
 * message is which direction was found on a line: its uncorrected DTUs go
 * up together with the code violations of that end.
 */
#define RTX_PERIOD	30	/* seconds between two readings; far below an interval */

static void rtx_poll(void)
{
	static const unsigned short id[2] = { MSG_RTX_COUNTERS_DS, MSG_RTX_COUNTERS_US };
	unsigned short req = 0x0024, a[MAX_WORDS];
	unsigned d;

	if (t_rtx && now() - t_rtx < RTX_PERIOD)
		return;
	t_rtx = now();
	for (d = 0; d < 2; d++)
		if (msg_send(id[d], &req, 1, a) >= 32)
			acc_take(&acc_rtx[d], a, 0, 2, 10, 3);
}

/* Reads the values of one direction. Word positions were found by comparing. */
static void read_dir(struct dir_status *d, int downstream)
{
	unsigned short req[2], a[MAX_WORDS];
	unsigned ch;
	int n;

	memset(d, 0, sizeof(*d));
	req[0] = 0x000E;
	if (msg_send(downstream ? MSG_BEARER_STATUS_DS : MSG_BEARER_STATUS_US, req, 1, a) >= 12) {
		d->net_rate = u32(a, 0);
		d->act_rate = u32(a, 2);
		d->delay = a[4];
		d->inp = a[5];
		/* This is the status of the bearer channel with retransmission
		 * (G.998.4): the expected throughput, the delay and the impulse
		 * noise protection of the retransmission function. With a rate
		 * in it retransmission is in use. Without one nothing is said.
		 */
		d->retx = d->net_rate != 0;
	}
	req[0] = 0x002A;
	n = msg_send(downstream ? MSG_LINE_STATUS_DS : MSG_LINE_STATUS_US, req, 1, a);
	if (n >= 16) {
		d->latn = a[0];
		d->satn = a[1];
		d->snr = (short)a[2];
		d->actatp = (short)a[5];
		d->attndr = u32(a, 6);
		/* Word 4 is ACTSNRMODE and word 17 the number of subcarriers
		 * in use: both as the vendor's daemon showed them on the same
		 * line (mode 1, and ACTPS = ACTATP over the band of that many
		 * subcarriers, within 0.05 dB in both directions).
		 */
		d->snr_mode = a[4];
		if (n >= 36)
			d->tones = a[17];
	}
	/* One word. The lower number is taken for the upstream as with the
	 * other pairs of messages; the two could not be told apart, both
	 * were 3 on the line they were read on, as with the vendor's daemon.
	 */
	req[0] = 0x0002;
	if (msg_send(downstream ? MSG_RA_MODE_DS : MSG_RA_MODE_US, req, 1, a) >= 2 && !msg_ret)
		d->ra_mode = a[0];
	/* near end counters describe the downstream, far end ones the upstream */
	req[0] = downstream ? 0x0070 : 0x004C;
	/* words 0-1 the time, 2-11 the five counters of the running interval,
	 * 20-29 those of the interval before
	 */
	if (msg_send(downstream ? MSG_LINE_COUNTERS_NE : MSG_LINE_COUNTERS_FE, req, 1, a) >= 60) {
		struct acc *l = &acc_line[!downstream];

		acc_take(l, a, 0, 2, 20, 5);
		d->fecs = acc_sum(l, 0);
		d->es = acc_sum(l, 1);
		d->ses = acc_sum(l, 2);
		d->loss = acc_sum(l, 3);
		d->uas = acc_sum(l, 4);
	}
	for (ch = 0; ch < 2; ch++) {
		req[0] = downstream ? 0x0038 : 0x0018;
		req[1] = ch;
		/* words 2-3 the time, 4-7 code violations and corrections of
		 * the running interval; those of the interval before follow
		 * at 12 in the answer of this end and at 8 in the short one
		 * of the other end
		 */
		if (msg_send(downstream ? MSG_CHAN_COUNTERS_NE : MSG_CHAN_COUNTERS_FE, req, 2, a) >=
		    (downstream ? 32 : 24)) {
			struct acc *c = &acc_chan[!downstream][ch];

			acc_take(c, a, 2, 4, downstream ? 12 : 8, 2);
			d->cv += acc_sum(c, 0);
			d->fec += acc_sum(c, 1);
		}
	}
	/* Retransmission (G.998.4): words 0-1 a time stamp, 2-3 the error
	 * free bits, 4-5 the minimum error free throughput in kbit/s. Only
	 * that one is used: compared with the vendor's daemon on two lines
	 * of values. All ones or 0: no retransmission in this direction.
	 */
	req[0] = 0x0040;
	if (msg_send(downstream ? MSG_RTX_PM_DS : MSG_RTX_PM_US, req, 1, a) >= 12 &&
	    u32(a, 4) != 0xFFFFFFFF)
		d->mineftr = u32(a, 4);
	/* Counters of the data path (TPS-TC) of the near end, per bearer
	 * channel: words 2-3 a time stamp, then the counters. Which word is
	 * which counter is not known, they have always been 0 so far. As long
	 * as all of them are 0, each of them is.
	 */
	if (downstream) {
		d->dp_zero = 1;
		for (ch = 0; ch < 2; ch++) {
			int n, i;

			req[0] = 0x0020;
			req[1] = ch;
			n = msg_send(MSG_DATAPATH_COUNTERS, req, 2, a);
			if (n < 32)
				d->dp_zero = 0;
			for (i = 4; i < n / 2; i++)
				if (a[i])
					d->dp_zero = 0;
		}
	}
	/* word 3: bit swaps carried out. If there were any, bit swapping is on. */
	req[0] = 0x0022;
	if (msg_send(downstream ? MSG_OLR_STATS_DS : MSG_OLR_STATS_US, req, 1, a) >= 8 && a[3])
		d->bitswap = 1;
}

/*
 * What the handshake selected, message 0x03CD. Its words are those of
 * ACK_HS_SelectedProfileVDSL2Get in the open headers of the VRX518 driver:
 * word 0 vectoring (bit 0 G.993.5 in both directions, bit 1 downstream
 * only), word 1 the profile, words 2 and 3 the upstream band 0 of Annex A,
 * word 4 that of Annex B and word 5 that of Annex C. The profile was
 * checked on lines with 17a and 35b, the rest on one vectored line of
 * Annex B.
 */
struct line_mode {
	const char *profile;	/* NULL: not known */
	int vector;		/* 0 none, 1 downstream, 2 both directions, -1 not known */
	char annex;		/* 'A', 'B', 'C', 0: not known */
	int vdsl2;
};

static void mode_read(struct line_mode *m)
{
	static const char *const names[] = { "8a", "8b", "8c", "8d", "12a", "12b", "17a", "30a", "35b" };
	unsigned short req = 0x000C, a[MAX_WORDS];
	unsigned i;
	int n;

	memset(m, 0, sizeof(*m));
	m->vector = -1;
	n = msg_send(MSG_SELECTED_PROFILE, &req, 1, a);
	if (n >= 4) {
		for (i = 0; i < sizeof(names) / sizeof(names[0]); i++)
			if (a[1] & (1u << i)) {
				m->profile = names[i];
				break;
			}
		m->vector = a[0] & 1 ? 2 : a[0] & 2 ? 1 : 0;
	}
	if (n >= 12)
		m->annex = a[2] | a[3] ? 'A' : a[4] ? 'B' : a[5] ? 'C' : 0;
	req = 0x0004;
	if (msg_send(MSG_XTSE_STATUS, &req, 1, a) >= 4 && !msg_ret)
		m->vdsl2 = !!(a[1] & 0x0004);
}

/* vector: what is known about vectoring in this direction, -1 nothing */
static void json_dir(FILE *f, const char *name, const struct dir_status *d, int vector,
		     double spacing)
{
	static const char *const ra[] = { "Manual", "At initialization", "Dynamic", "Dynamic with SOS" };

	/* rates in bit/s; a 64 bit product, and no "0000" for a rate of 0 */
	fprintf(f, "\"%s\":{\"data_rate\":%llu,\"actual_data_rate\":%llu,\"inp\":%.1f,"
		"\"latn\":%.1f,\"satn\":%.1f,\"snr\":%.1f,\"actatp\":%.1f,\"attndr\":%u",
		name, d->net_rate * 1000ULL, d->act_rate * 1000ULL, d->inp / 10.0, d->latn / 10.0, d->satn / 10.0,
		d->snr / 10.0, d->actatp / 10.0, d->attndr);
	/* the mean transmit PSD over the subcarriers in use, dBm/Hz */
	if (d->tones)
		fprintf(f, ",\"actps\":%.1f", d->actatp / 10.0 - 10 * log10(d->tones * spacing));
	if (d->mineftr)
		fprintf(f, ",\"mineftr\":%llu", d->mineftr * 1000ULL);
	if (d->retx)
		/* microseconds, from units of 0.01 ms as with the VRX518 */
		fprintf(f, ",\"retx\":true,\"interleave_delay\":%u", d->delay * 10);
	if (d->bitswap)
		fputs(",\"bitswap\":true", f);
	if (vector >= 0)
		fprintf(f, ",\"vector\":%s", vector ? "true" : "false");
	/* 1: virtual noise is not in use; 2 to 4: one of its kinds is */
	if (d->snr_mode >= 1 && d->snr_mode <= 4)
		fprintf(f, ",\"virtual_noise\":%s", d->snr_mode > 1 ? "true" : "false");
	if (d->ra_mode >= 1 && d->ra_mode <= 4)
		fprintf(f, ",\"ra_mode\":\"%s\",\"ra_mode_num\":%u", ra[d->ra_mode - 1], d->ra_mode - 1);
	fputs("},", f);
}

/* far: 0 for this end (it receives downstream), 1 for the other end */
static void json_err(FILE *f, const char *name, const struct dir_status *d, int far, int last)
{
	const struct acc *rx = &acc_rtx[far], *tx = &acc_rtx[!far];

	fprintf(f, "\"%s\":{\"es\":%u,\"ses\":%u,\"loss\":%u,\"uas\":%u,\"fecs\":%u,"
		"\"cv_c\":%u,\"fec_c\":%u",
		name, d->es, d->ses, d->loss, d->uas, d->fecs, d->cv, d->fec);
	if (d->dp_zero)
		fputs(",\"hec\":0,\"ibe\":0,\"crc_p\":0,\"crcp_p\":0,\"cv_p\":0,\"cvp_p\":0", f);
	/* as the other DSL drivers of OpenWrt give them: what an end has
	 * received and corrected or not, and what it has sent again, which
	 * is counted with the direction it sends in
	 */
	if (rx->valid)
		fprintf(f, ",\"rx_corrupted\":%llu,\"rx_uncorrected_protected\":%llu,\"rx_corrected\":%llu",
			acc_sum(rx, 1) + acc_sum(rx, 2), acc_sum(rx, 2), acc_sum(rx, 1));
	if (tx->valid)
		fprintf(f, ",\"tx_retransmitted\":%llu", acc_sum(tx, 0));
	fprintf(f, "}%s", last ? "" : ",");
}

/* Returns -1 if the counter cannot be read; a zero in *v is a count of zero. */
static int net_stat(const char *name, unsigned long long *v)
{
	char p[160];
	int ok;
	FILE *f;

	*v = 0;
	snprintf(p, sizeof(p), "/sys/class/net/%s/statistics/%s", netdev, name);
	f = fopen(p, "r");
	if (!f)
		return -1;
	ok = fscanf(f, "%llu", v) == 1;
	fclose(f);
	if (!ok)
		*v = 0;
	return ok ? 0 : -1;
}

/* "tx stalls" of the datapath driver: how often it saw the chip stop. */
static long dp_stalls(void)
{
	char line[128];
	long v = -1;
	FILE *f = fopen(dp_stat_path, "r");

	if (!f)
		return -1;
	while (fgets(line, sizeof(line), f))
		if (!strncmp(line, "tx stalls:", 10))
			v = atol(line + 10);
	fclose(f);
	return v;
}

/*
 * Counter messages whose layout is not known yet: kept as hex words in the
 * status file, so that they can be compared once they are not zero.
 */
static void json_raw(FILE *f)
{
	static const struct { unsigned short id, n, w[2]; } q[] = {
		{ 0x0A0C, 1, { 0x0040, 0 } }, { 0x0A2B, 1, { 0x0040, 0 } },
		{ 0x0A2D, 1, { 0x0024, 0 } }, { 0x0A2F, 1, { 0x0024, 0 } },
		{ 0x0A2C, 1, { 0x0014, 0 } },
		{ 0x1333, 2, { 0x0020, 0 } }, { 0x1333, 2, { 0x0020, 1 } },
	};
	static char cache[2048];
	static double t_cache;
	unsigned short a[MAX_WORDS];
	size_t len = 0;
	unsigned i;
	int n, k;

	if (!cache[0] || now() - t_cache >= 60) {
		t_cache = now();
		cache[0] = '\0';
		for (i = 0; i < sizeof(q) / sizeof(q[0]); i++) {
			n = msg_send(q[i].id, q[i].w, q[i].n, a);
			if (n < 0)
				n = 0;
			/* at most 16 for the name, 5 for each word, 1 for the
			 * quote: an answer that does not fit is left out whole
			 */
			if (len + 16 + (size_t)(n / 2) * 5 + 2 > sizeof(cache))
				continue;
			len += snprintf(cache + len, sizeof(cache) - len, "%s\"%04X_%u\":\"",
					len ? "," : "", q[i].id, q[i].w[1]);
			for (k = 0; k < n / 2; k++)
				len += snprintf(cache + len, sizeof(cache) - len, "%s%04X",
						k ? " " : "", a[k]);
			len += snprintf(cache + len, sizeof(cache) - len, "\"");
		}
	}
	fprintf(f, ",\"raw\":{%s}", cache);
}

/* Counters of the changes of the bit allocation while the line is up: word 0
 * requested, word 2 rejected, word 3 carried out bit swaps, checked against
 * the vendor's daemon. The words behind them are named as in
 * ACK_OLR_DS_StatsGet of the open headers of the VRX518 driver, whose first
 * four words are these: 4 bit swaps that timed out, then SOS (5 requested,
 * 7 rejected, 8 done, 9 timed out) and SRA (10, 12, 13, 14). All of those
 * were 0 on the lines seen so far.
 */
static void olr_dir(FILE *f, const char *name, const unsigned short *w, int n)
{
	fprintf(f, "\"%s\":{\"bitswap\":{\"requested\":%u,\"executed\":%u,\"rejected\":%u",
		name, w[0], w[3], w[2]);
	if (n >= 30)
		fprintf(f, ",\"timeout\":%u},"
			"\"sra\":{\"requested\":%u,\"executed\":%u,\"rejected\":%u,\"timeout\":%u},"
			"\"sos\":{\"requested\":%u,\"executed\":%u,\"rejected\":%u,\"timeout\":%u}}",
			w[4], w[10], w[13], w[12], w[14], w[5], w[8], w[7], w[9]);
	else
		fputs("}}", f);
}

static void json_olr(FILE *f)
{
	static const unsigned short req[1] = { 0x0022 };
	unsigned short ds[MAX_WORDS], us[MAX_WORDS];
	int nd, nu;

	nd = msg_send(MSG_OLR_STATS_DS, req, 1, ds);
	nu = msg_send(MSG_OLR_STATS_US, req, 1, us);
	if (nd < 8 || nu < 8)
		return;
	fputs(",\"olr\":{", f);
	olr_dir(f, "downstream", ds, nd);
	fputc(',', f);
	olr_dir(f, "upstream", us, nu);
	fputc('}', f);
}

/*
 * Temperatures of the DSL chip, CMD_Temp_Read of the PMI driver's
 * drv_dsl_pmi_fw_include.h: after the symbol counter in words 0 and 1 come
 * four sensors in half degrees Celsius, 250 for one that has no reading.
 * A firmware that does not know the message returns an error for it, and
 * then there are no temperatures in the status. Read every ten seconds.
 */
static void json_temp(FILE *f)
{
	static const unsigned short req[1] = { 12 };
	static const char *const name[4] = { "top", "arc0", "arc1", "pmd" };
	static char cache[96];
	static double t_cache;
	unsigned short a[MAX_WORDS];
	size_t len = 0;
	unsigned i;

	if (!t_cache || now() - t_cache >= 10) {
		t_cache = now();
		cache[0] = '\0';
		if (msg_send(MSG_TEMP_READ, req, 1, a) >= 12 && !msg_ret) {
			for (i = 0; i < 4; i++) {
				int v = (short)a[2 + i];

				if (v == 250 || v < -80 || v > 300)
					continue;
				len += snprintf(cache + len, sizeof(cache) - len,
						"%s\"%s\":%s%d.%d", len ? "," : "",
						name[i], v < 0 ? "-" : "",
						abs(v) / 2, abs(v) & 1 ? 5 : 0);
			}
		}
	}
	if (cache[0])
		fprintf(f, ",\"temperature\":{%s}", cache);
}

/* The version of the PMI driver as it names itself, NULL if it does not. */
static const char *drv_version(void)
{
	static char v[64];
	static int asked;
	struct dsl_pmi_ioctl_drv_version_s d;
	unsigned i;

	if (!asked) {
		asked = 1;
		memset(&d, 0, sizeof(d));
		d.cntrl.nlength = sizeof(d);
		if (ioctl(fd_cmd, FIO_DSL_PMI_DRV_VERSION_GET, &d) >= 0 && !d.cntrl.nerror) {
			d.versionstr[sizeof(d.versionstr) - 1] = '\0';
			for (i = 0; d.versionstr[i]; i++)
				v[i] = d.versionstr[i] < 0x20 || d.versionstr[i] == '"' ||
				       d.versionstr[i] == '\\' ? ' ' : d.versionstr[i];
		}
	}
	return v[0] ? v : NULL;
}

/* Writes the status file. In showtime the values are read from the firmware. */
static void write_status(void)
{
	char tmp[256];
	FILE *f;
	int up = state != ST_NONE && (state & ST_SHOWTIME) && !dp_down;

	snprintf(tmp, sizeof(tmp), "%s.new", status_path);
	f = fopen(tmp, "w");
	if (!f)
		return;
	fprintf(f, "{\"api_version\":\"vrx618d 1\",\"firmware_version\":\"%s\",\"chipset\":\"VRX618/VRX619\",",
		fw_version);
	if (drv_version())
		fprintf(f, "\"driver_version\":\"%s\",", drv_version());
	fprintf(f, "\"state\":\"%s\",\"state_num\":%u,\"fw_state\":\"%05X\",\"up\":%s,\"uptime\":%ld,"
		"\"activations\":%u,\"showtimes\":%u,\"stalls\":%u,"
		"\"power_state\":\"%s\",\"power_state_num\":%d,\"atu_c\":{}",
		up ? "Showtime with TC-Layer sync" :
		dp_down ? "showtime, datapath failed" : state_name(state), up ? 7 : 0,
		state == ST_NONE ? 0 : state, up ? "true" : "false",
		up ? (long)(now() - t_showtime) : 0L, n_activate, n_showtime, n_stall,
		up ? "L0 - Synchronized" : "L3 - No power", up ? 0 : 3);
	if (n_fail_words) {
		unsigned i;

		fputs(",\"last_fail\":\"", f);
		for (i = 0; i < n_fail_words; i++)
			fprintf(f, "%s%04X", i ? " " : "", fail_words[i]);
		fputc('"', f);
	}
	if (up) {
		struct dir_status ds, us;
		struct line_mode m;
		double spacing;

		mode_read(&m);
		/* subcarrier spacing in Hz */
		spacing = m.profile && !strcmp(m.profile, "30a") ? 8625 : 4312.5;
		read_dir(&ds, 1);
		read_dir(&us, 0);
		rtx_poll();
		/* Octet 8 of the XTSE of G.997.1 has a bit for VDSL2 in each
		 * region; the region is the annex of the upstream band 0.
		 */
		if (m.vdsl2 && m.annex)
			fprintf(f, ",\"xtse\":[0,0,0,0,0,0,0,%u],\"annex\":\"%c\"",
				1u << (m.annex - 'A'), m.annex);
		if (m.profile)
			fprintf(f, ",\"standard\":\"G.993.2\",\"profile\":\"%s\","
				"\"mode\":\"G.993.2 (VDSL2, Profile %s%s)\"", m.profile, m.profile,
				m.vector == 2 ? ", with down- and upstream vectoring" :
				m.vector == 1 ? ", with downstream vectoring" : "");
		fputc(',', f);
		json_dir(f, "downstream", &ds, m.vector < 0 ? -1 : m.vector > 0, spacing);
		json_dir(f, "upstream", &us, m.vector < 0 ? -1 : m.vector == 2, spacing);
		fputs("\"errors\":{", f);
		json_err(f, "near", &ds, 0, 0);
		json_err(f, "far", &us, 1, 1);
		fputs("}", f);
		json_olr(f);
		json_temp(f);
		json_raw(f);
	} else {
		fputs(",\"downstream\":{},\"upstream\":{},\"errors\":{\"near\":{},\"far\":{}}", f);
	}
	fputs("}\n", f);
	fclose(f);
	rename(tmp, status_path);
}

/* Configures the line and asks the firmware to bring it up. */
static int activate(void)
{
	if (send_table("activate", vrx618_activate,
		       sizeof(vrx618_activate) / sizeof(vrx618_activate[0])) < 0)
		return -1;
	if (state_set(ST_ACTIVATE) < 0)
		return -1;
	n_activate++;
	say(LOG_INFO, "line activated (%u)", n_activate);
	return 0;
}

/* Tells the datapath that the line is in showtime, for a line that has just
 * come up and for one that is given back to the datapath after a stall alike.
 * One more try, in case it was a matter of the moment. Returns -1 if the
 * datapath does not take the line.
 */
static int dp_attach(void)
{
	if (dp_showtime(1) < 0) {
		sleep(1);
		if (dp_showtime(1) < 0)
			return -1;
	}
	return 0;
}

/* Returns -1 if the datapath does not take the line; then nothing else is
 * done and the line is not up as far as this daemon is concerned.
 */
static int showtime_enter(void)
{
	static const unsigned short start[2] = { 1, 0 };
	static const unsigned short txerr[6] = { 0x03FF, 0, 0, 0, 0, 0 };
	static const unsigned short tparm[1] = { 0x0007 };

	if (dp_attach() < 0)
		return -1;
	/* what the vendor's daemon sends at this point; not all may be needed */
	msg_send(MSG_SHOWTIME_START, start, 2, NULL);
	msg_send(MSG_TX_ERROR_CONTROL, txerr, 6, NULL);
	msg_send(MSG_TEST_PARAMS_REQUEST, tparm, 1, NULL);
	t_showtime = now();
	acc_forget();
	t_snr_req = now() + US_QUIET - SNR_RETRY;	/* not before US_QUIET */
	us_wait = 1;
	n_showtime++;
	led("on");
	say(LOG_NOTICE, "line is up (%u)", n_showtime);
	return 0;
}

static void showtime_leave(void)
{
	static const unsigned short end[2] = { 0, 0 };

	dp_showtime(0);
	us_forget();
	/* the counterpart of what was sent when showtime began */
	msg_send(MSG_SHOWTIME_START, end, 2, NULL);
	led("blink");
	if (n_fail_words >= 2)
		say(LOG_NOTICE, "line is down after %ld s, fail reason %04X %04X %04X %04X",
		    (long)(now() - t_showtime), fail_words[0], fail_words[1],
		    n_fail_words > 2 ? fail_words[2] : 0, n_fail_words > 3 ? fail_words[3] : 0);
	else
		say(LOG_NOTICE, "line is down after %ld s", (long)(now() - t_showtime));
}

/*
 * The datapath can stop moving packets while the line stays in showtime:
 * the driver then logs the state of its rings, once for each stall, and
 * leaves the cure to others. Two signs are watched here: the driver's own
 * stall counter, and packets being sent for a while with none received
 * although some had been received before.
 *
 * Step 1 tells the datapath "no showtime" and "showtime" again, which costs
 * nothing. Step 2 ends the daemon so that it is started afresh with newly
 * loaded drivers: the one cure that is known to work, at the price of a new
 * training of the line. Because every training is seen by the provider,
 * there are at most MAX_RESTARTS of them in RESTART_WINDOW seconds.
 *
 * A step has helped once RECOVERED packets have come in since it was taken,
 * however slowly: a quiet line brings one packet every few seconds, and it
 * must not stay at step 1 for that, or the next stall, days later, would go
 * straight to step 2.
 *
 * Returns 0, -1 when the daemon has to end for a restart, and 1 when the
 * datapath did not take the line back in step 1: then the line is where it
 * is when the datapath refuses it as it comes up, see dp_refused().
 */
#define MAX_RESTARTS	3
#define RESTART_WINDOW	(6 * 3600)
#define RESTART_PAUSE	3600
#define RECOVERED	3
#define DP_RETRY	60

/* Notes this restart; false if there were too many already. */
static int restart_allowed(void)
{
	char path[256];
	long t, nowt = (long)now(), keep[MAX_RESTARTS + 1];
	int n = 0, i;
	FILE *f;

	snprintf(path, sizeof(path), "%s.restarts", status_path);
	f = fopen(path, "r");
	if (f) {
		while (n < MAX_RESTARTS && fscanf(f, "%ld", &t) == 1)
			if (nowt - t < RESTART_WINDOW && t <= nowt)
				keep[n++] = t;
		fclose(f);
	}
	if (n >= MAX_RESTARTS)
		return 0;
	keep[n++] = nowt;
	f = fopen(path, "w");
	if (f) {
		for (i = 0; i < n; i++)
			fprintf(f, "%ld\n", keep[i]);
		fclose(f);
	}
	return 1;
}

static struct {
	long stalls;			/* driver counter when showtime began */
	unsigned long long rx, tx, rx0;	/* last seen, and at showtime */
	unsigned long long rx_step;	/* when the last step was taken */
	double rx_moved, acted;
	int step;
	int based;			/* the counts above have been read */
} sw;

/* All that is counted from is counted from here. */
static void stall_base(unsigned long long rx, unsigned long long tx)
{
	sw.rx = sw.rx0 = sw.rx_step = rx;
	sw.tx = tx;
	sw.rx_moved = now();
	sw.based = 1;
}

static void stall_reset(void)
{
	unsigned long long rx, tx;

	sw.stalls = dp_stalls();
	sw.acted = 0;
	sw.step = 0;
	/* The counters of the interface run on from one showtime to the next.
	 * If they cannot be read now, there is nothing to count from: zero
	 * would make all that was received before look received on this
	 * line. The first check that can read them takes them as the base.
	 */
	sw.based = 0;
	sw.rx_moved = now();
	if (net_stat("rx_packets", &rx) == 0 && net_stat("tx_packets", &tx) == 0)
		stall_base(rx, tx);
}

static int stall_check(void)
{
	unsigned long long rx, tx;
	long stalls = dp_stalls();
	int stalled;

	/* Without the counters there is nothing to judge by this time. A read
	 * that fails is not a count of zero: taken for one, it would look
	 * like new packets below, where unsigned numbers are subtracted.
	 */
	if (net_stat("rx_packets", &rx) < 0 || net_stat("tx_packets", &tx) < 0)
		return 0;
	/* No base yet, see stall_reset(), or counters that went back: the
	 * interface has been set up anew. All that was counted from is
	 * counted from here, and a step that was taken stays taken.
	 */
	if (!sw.based || rx < sw.rx || rx < sw.rx0 || rx < sw.rx_step || tx < sw.tx) {
		stall_base(rx, tx);
		return 0;
	}
	if (rx != sw.rx) {
		sw.rx = rx;
		sw.tx = tx;
		sw.rx_moved = now();
	}
	if (sw.step && rx - sw.rx_step >= RECOVERED) {
		say(LOG_NOTICE, "datapath moves again after step %d", sw.step);
		sw.step = 0;
		sw.stalls = stalls;
	}
	stalled = (stalls >= 0 && sw.stalls >= 0 && stalls > sw.stalls) ||
		  (sw.rx - sw.rx0 >= 10 && tx - sw.tx >= 5 && now() - sw.rx_moved >= 45);
	if (!stalled || now() - sw.acted < 25)
		return 0;

	sw.acted = now();
	sw.stalls = stalls;
	sw.rx_moved = now();
	sw.rx_step = rx;
	sw.tx = tx;
	sw.step++;
	if (sw.step == 1) {
		n_stall++;
		say(LOG_ERR, "datapath stalled in showtime (driver counts %ld stalls, "
		    "rx %llu tx %llu): step 1, showtime off and on", stalls, rx, tx);
		dp_showtime(0);
		sleep(1);
		if (dp_attach() < 0) {
			say(LOG_ERR, "the datapath does not take the line back");
			return 1;
		}
	} else if (restart_allowed()) {
		say(LOG_ERR, "datapath still stalled: step 2, restarting everything");
		return -1;
	} else {
		say(LOG_ERR, "datapath still stalled, but %d restarts in the last %d h: "
		    "waiting %d min before the next one", MAX_RESTARTS, RESTART_WINDOW / 3600,
		    RESTART_PAUSE / 60);
		sw.acted = now() + RESTART_PAUSE - 25;
		sw.step = 1;
	}
	return 0;
}

/* The firmware has the line in showtime and the datapath does not take it:
 * no packet gets through, so the line is not reported as up. The cure that
 * is known is the one for a stall, a start afresh with newly loaded drivers,
 * under the same limit. Up to the limit the datapath is asked again every
 * DP_RETRY seconds, with all that belongs to a line coming up.
 *
 * Returns -1 when the daemon has to end for a restart.
 */
static int dp_refused(void)
{
	if (restart_allowed()) {
		say(LOG_ERR, "the line is in showtime, but the datapath "
		    "does not take it: restarting everything");
		return -1;
	}
	if (!dp_down)
		say(LOG_ERR, "the line is in showtime, but the datapath "
		    "does not take it, and %d restarts in the last %d h: "
		    "asking again every %d s", MAX_RESTARTS,
		    RESTART_WINDOW / 3600, DP_RETRY);
	dp_down = 1;
	return 0;
}

static void on_sig(int s)
{
	if (s == SIGUSR1) {
		resync = 1;
	} else {
		if (s == SIGUSR2)
			handover = 1;
		stop = 1;
	}
}

/* What the instance before knew of the line, from its status file: when it
 * came up and how often. Without the file the line counts from now.
 */
static void takeover_restore(void)
{
	char buf[1024];
	const char *q;
	long up = 0;
	size_t n;
	FILE *f = fopen(status_path, "r");

	n_showtime = 1;
	n_activate = 1;
	if (f) {
		n = fread(buf, 1, sizeof(buf) - 1, f);
		buf[n] = '\0';
		fclose(f);
		if ((q = strstr(buf, "\"uptime\":")))
			up = atol(q + 9);
		if ((q = strstr(buf, "\"activations\":")) && atoi(q + 14) > 0)
			n_activate = atoi(q + 14);
		if ((q = strstr(buf, "\"showtimes\":")) && atoi(q + 12) > 0)
			n_showtime = atoi(q + 12);
		if ((q = strstr(buf, "\"stalls\":")))
			n_stall = atoi(q + 9);
	}
	t_showtime = now() - (up > 0 ? up : 0);
}

static int have_file(const char *p)
{
	struct stat st;

	return stat(p, &st) == 0 && st.st_size > 0;
}

int main(int argc, char **argv)
{
	double t_status = 0, t_poll = 0, t_ready = 0, t_stall = 0, t_dp_fail = 0;
	int c, was_up = 0, rc = 1;
	char dir[256], *slash;

	while ((c = getopt(argc, argv, "d:s:l:n:i:va:t:m:x:o:DT:A")) != -1) {
		if (c == 'd')
			dev_path = optarg;
		else if (c == 's')
			status_path = optarg;
		else if (c == 'l')
			led_path = optarg;
		else if (c == 'n')
			netdev = optarg;
		else if (c == 'i')
			interval = atoi(optarg) > 0 ? atoi(optarg) : 5;
		else if (c == 'v')
			verbose = 1;
		else if (c == 'a')
			opt_annex = optarg;
		else if (c == 't')
			opt_tone = optarg;
		else if (c == 'm')
			opt_line_mode = optarg;
		else if (c == 'x')
			opt_xfer_mode = optarg;
		else if (c == 'o')
			opt_snr_offset = atoi(optarg);
		else if (c == 'D')
			dump_only = 1;
		else if (c == 'T')
			test_reads = atoi(optarg);
		else if (c == 'A')
			attach = 1;
		else
			return 2;
	}
	if (dump_only) {
		/* what the settings make of the tables, for tests */
		return send_table("boot", vrx618_boot, sizeof(vrx618_boot) / sizeof(vrx618_boot[0])) < 0 ||
		       send_table("init", vrx618_init, sizeof(vrx618_init) / sizeof(vrx618_init[0])) < 0 ||
		       send_table("activate", vrx618_activate,
				  sizeof(vrx618_activate) / sizeof(vrx618_activate[0])) < 0;
	}
	if (test_reads > 0) {
		/* Reads the status of a line that another instance of this
		 * program keeps up, and sends nothing that changes the line:
		 * for trying a new version next to the one that runs. The
		 * status goes to the file given with -s.
		 */
		if (!strcmp(status_path, "/var/run/vrx618/status.json")) {
			fprintf(stderr, "-T needs a status file of its own (-s)\n");
			return 2;
		}
		fd_cmd = open(dev_path, O_RDWR);
		if (fd_cmd < 0) {
			fprintf(stderr, "%s: %s\n", dev_path, strerror(errno));
			return 1;
		}
		if (state_get() < 0) {
			fprintf(stderr, "no answer of the firmware\n");
			return 1;
		}
		t_showtime = now();
		while (test_reads-- > 0) {
			write_status();
			if (test_reads)
				sleep(2);
		}
		close(fd_cmd);
		return 0;
	}
	openlog("vrx618d", LOG_PID | LOG_PERROR, LOG_DAEMON);
	signal(SIGINT, on_sig);
	signal(SIGTERM, on_sig);
	signal(SIGUSR1, on_sig);
	signal(SIGUSR2, on_sig);
	signal(SIGPIPE, SIG_IGN);

	snprintf(dir, sizeof(dir), "%s", status_path);
	slash = strrchr(dir, '/');
	if (slash && slash != dir) {
		*slash = '\0';
		mkdir(dir, 0755);
	}
	led("off");

	if (!have_file(FW_DIR "/xcpe_fw.bin") || !have_file(FW_DIR "/aca_fw.bin")) {
		say(LOG_ERR, "firmware missing: " FW_DIR "/xcpe_fw.bin and aca_fw.bin have to be "
		    "taken from a vendor's firmware image");
		write_status();
		return 3;
	}
	read_fw_version();

	fd_cmd = open(dev_path, O_RDWR);
	if (fd_cmd < 0) {
		say(LOG_ERR, "%s: %s (drivers loaded?)", dev_path, strerror(errno));
		return 1;
	}
	say(LOG_INFO, "starting, firmware %s", fw_version[0] ? fw_version : "of unknown version");
	if (given(opt_annex) || given(opt_tone) || given(opt_line_mode))
		say(LOG_INFO, "settings of the line: annex %s, tone %s, line mode %s",
		    given(opt_annex) ? opt_annex : "as built in", given(opt_tone) ? opt_tone : "as built in",
		    given(opt_line_mode) ? opt_line_mode : "as built in");
	/* what the datapath and the firmware do not offer here */
	if (given(opt_xfer_mode) && strcmp(opt_xfer_mode, "ptm"))
		say(LOG_WARNING, "encapsulation %s is not supported, the line uses PTM", opt_xfer_mode);
	if (opt_snr_offset)
		say(LOG_WARNING, "a downstream SNR offset is not supported, the line uses none");
	if (attach) {
		/* Another instance has brought the line up and has left it as
		 * it is: go on from there. Nothing is sent that configures or
		 * activates the line, and the drivers are not set up again.
		 */
		if (events_init() < 0 || state_get() < 0) {
			rc = 1;
			goto leave;
		}
		if (!(state & ST_SHOWTIME)) {
			say(LOG_ERR, "no line in showtime to take over (state %05X)",
			    state == ST_NONE ? 0 : state);
			rc = 4;
			goto leave;
		}
		takeover_restore();
		acc_forget();
		stall_reset();
		us_wait = 0;
		t_snr_req = now() - SNR_RETRY + 5;
		was_up = 1;
		led("on");
		say(LOG_NOTICE, "took over the line in showtime, up for %ld s",
		    (long)(now() - t_showtime));
	} else {
		led("blink");

		if (driver_init() < 0 || wait_state(ST_RESET, 20) < 0)
			goto out;
		{
			static const unsigned short zero[1] = { 0 };

			if (msg_send(MSG_OPERATOR_CONFIG, zero, 1, NULL) < 0)
				goto out;
		}
		if (send_table("boot", vrx618_boot, sizeof(vrx618_boot) / sizeof(vrx618_boot[0])) < 0 ||
		    state_set(ST_READY) < 0 || wait_state(ST_READY, 15) < 0)
			goto out;

		/* The datapath driver registers with the PMI driver when it is loaded. */
		if (system("modprobe dsl_gfast_drv_dp") != 0) {
			say(LOG_ERR, "loading the datapath driver failed");
			goto out;
		}
		sleep(1);
		if (dp_state_set(PMI_DP_ACC_DEV_CFG_STATE_DEV_RUN, PMI_DP_ACC_DEV_CFG_TC_MODE_PTM) < 0)
			goto out;
		if (send_table("init", vrx618_init, sizeof(vrx618_init) / sizeof(vrx618_init[0])) < 0)
			goto out;
		if (activate() < 0)
			goto out;
	}
	write_status();

	while (!stop) {
		int up;

		drain_events(250);
		if (stop)
			break;
		if (!(was_up && us_quiet()) && now() - t_poll >= 1) {
			t_poll = now();
			if (state_get() < 0) {
				say(LOG_ERR, "the firmware does not answer any more");
				goto out;
			}
		}
		up = !!(state & ST_SHOWTIME);
		if (!up) {
			dp_down = 0;
			t_dp_fail = 0;
		}
		if (up && !was_up && dp_down && now() - t_dp_fail < DP_RETRY) {
			/* showtime, and waiting to try the datapath again */
			up = 0;
		} else if (up && !was_up && showtime_enter() < 0) {
			t_dp_fail = now();
			if (dp_refused() < 0)
				goto out;
			up = 0;
			t_status = 0;
		} else if (up && !was_up) {
			dp_down = 0;
			stall_reset();
			t_status = 0;
		} else if (!up && was_up) {
			showtime_leave();
			t_status = 0;
		}
		was_up = up;
		if (up && us_quiet())
			continue;
		/* The SNR of the upstream is not there when the line comes up,
		 * and it changes: ask for it after a while and now and then.
		 */
		if (up && now() - t_snr_req >= ((us_have & 4) ? SNR_AGAIN : SNR_RETRY)) {
			static const unsigned short snr[1] = { 0x0004 };

			t_snr_req = now();
			msg_send(MSG_TEST_PARAMS_REQUEST, snr, 1, NULL);
		}
		/* The vendor's daemon asks again for HLOG and QLN after some
		 * seconds; so does this one if they have not arrived.
		 */
		if (up && us_wait) {
			static const unsigned short hq[1] = { 0x0003 };

			us_wait = 0;
			if ((us_have & 3) != 3) {
				say(LOG_INFO, "upstream HLOG/QLN not complete (%X), asking again", us_have);
				msg_send(MSG_TEST_PARAMS_REQUEST, hq, 1, NULL);
			}
		}
		if (up && now() - t_stall >= 5) {
			int r;

			t_stall = now();
			r = stall_check();
			if (r < 0)
				goto out;
			if (r > 0) {
				/* The line is taken down as far as this daemon
				 * is concerned, and from here on it is a line
				 * in showtime that the datapath has refused.
				 */
				showtime_leave();
				t_dp_fail = now();
				if (dp_refused() < 0)
					goto out;
				up = was_up = 0;
				t_status = 0;
			}
		}

		if (state & (ST_BOOT | ST_RESET)) {
			/* the firmware has started again: everything from the beginning */
			say(LOG_ERR, "the firmware has restarted (state %05X)", state);
			goto out;
		}
		if (resync) {
			resync = 0;
			if (!(state & ST_READY)) {
				say(LOG_NOTICE, "resync requested");
				state_set(ST_READY);
			}
		}
		/*
		 * The firmware retries the handshake on its own. Only when it has
		 * given up and sits in "ready" does it need a new activation.
		 */
		if (state & ST_READY) {
			if (!t_ready)
				t_ready = now();
			else if (now() - t_ready >= 2) {
				t_ready = 0;
				if (activate() < 0)
					goto out;
			}
		} else {
			t_ready = 0;
		}
		if (now() - t_status >= (up ? interval : 2)) {
			t_status = now();
			write_status();
		}
	}
	rc = 0;
	if (handover) {
		/* asked to end without touching the line: another instance
		 * takes it over
		 */
		say(LOG_NOTICE, "leaving the line as it is");
		goto leave;
	}
out:
	if (was_up || (state != ST_NONE && (state & ST_SHOWTIME)))
		dp_showtime(0);
	if (fd_cmd >= 0 && state != ST_NONE && !(state & (ST_BOOT | ST_RESET)))
		state_set(ST_READY);	/* take the line down */
	state = ST_NONE;
	write_status();
	led("off");
	say(LOG_INFO, "stopped%s", rc ? " after an error" : "");
leave:
	if (fd_evt >= 0)
		close(fd_evt);
	if (fd_cmd >= 0)
		close(fd_cmd);
	closelog();
	return rc;
}
