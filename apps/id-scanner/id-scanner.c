/* ID SCANNER (WHO'S ON until 0.2): a scanner that shows who is talking, for Open-UV5R-Mini 1.0.27 and newer. Receive only: PTT is taken and does
 * nothing while this is open.
 *
 * It scans the radio's own memory channels: those of the zone the main screen is in, or all of them, and of these the ones
 * marked for the channel scan (V/M: every one). It changes none of them. Weather channels are always on and are left out, and
 * so are a digital mode's. On a signal it stops and looks for an ID in it:
 *   MDC1200  the unit number many Motorola radios send when PTT goes down or up (four characters, 0-9 A-F)
 *   DTMF     touch-tones sent as an ID (PTT-ID), three digits and more
 *   TONE     the CTCSS or DCS tone under the voice: that is a repeater or a group, not one person
 * An ID with a name shows the name; one without shows the ID, to be named with MENU. A radio that sends no ID can't be told
 * from another. The names and the IDs heard stay in the radio (app/appdata.h);
 * radio_lists.py on the PC reads and sends the names as a list.
 *
 * MDC1200's decoding follows MDC ID from UV-5R-Mini-Apps; the sweep follows the firmware's fast scan.
 *
 * Keys: UP/DN next channel; * hold, or scan on; digits a channel's number; V/M the scan's channels, all of them, or
 * the radio's own channel; = leaves this channel out until the app closes; MENU the lists. There: MENU names an ID,
 * * adds one by hand, V/M goes between IDs heard and names. */
#include "app/userapp.h"
#include "app/monitor.h"
#include "app/zone.h"
#include "bt/bt.h"
#include "driver/extflash.h"
#include "driver/bk4819.h"
#include "radio/fskrx.h"
#include "radio/tones.h"
#include "store/channels.h"
#include "store/zones.h"

#define APP_VERSION "1.0"
#define APP_SYSTEM  "1.0.28"

/* ---- the channels, as the radio's memory has them: g->ch, 0 for an empty one or one outside the zone */
#define DOT  0x80000000u                 /* in the channel scan */
#define DIGI 0x40000000u                 /* a digital mode's: only noise here */
#define WIDE 0x20000000u
#define WX   0x10000000u                 /* a weather channel: always on */
#define FREQ 0x0FFFFFFFu
#define CHS  ((int)CHANNEL_COUNT)

#define NAMES 64
#define LOGS  16
#define ROWS  9
#define KEY_STORE 0x57484F31u            /* "WHO1" */
#define SILENT_MS 300u                   /* no carrier this long: the transmission is over */
#define STAY_MS   3000u                  /* then wait for an answer */
#define TRY_MS    300u                   /* a level that never opens the squelch */
#define DIGITS_MS 700u                   /* DTMF: the ID is over */
#define TONE_AT   1500u                  /* look for the tone this long into it: an ID at its start is over by then */
#define AUTOSAVE  300000u

enum { M_SCAN, M_ALL, M_MINE };
enum { P_MAIN, P_HEARD, P_NAMES, P_ID, P_NAME };

typedef struct { char id[12], name[12]; } Name_t;
typedef struct { char id[12]; uint32_t at; int16_t ch; uint16_t n; } Log_t;   /* ch: -1 the radio's own; at 0: from before */
typedef struct { uint8_t names, logs, spare[2]; Name_t name[NAMES]; Log_t log[LOGS]; } Keep_t;
typedef struct {
	Keep_t   k;
	uint32_t ch[CHANNEL_COUNT];
	char     zone[ZONES_NAME_LEN + 1u]; /* "" all channels */
	uint8_t  pen[CHANNEL_COUNT];                   /* levels here that opened nothing: what the next has to be over */
	uint8_t  skip[125], in[125];           /* left out by hand; in this scan */
	char     line[14][24];               /* what the screen shows */
	uint16_t ink[14];
	Name_t  *in_names;                   /* a list on its way in */
} Big_t;

static Big_t   *g;
static const MenuFeature_t    *s_menu;
static const StorageFeature_t *s_store;
static const InputFeature_t   *s_input;
static Vfo_t    s_was;                   /* the radio's own side, put back */
static uint8_t  s_mode, s_page, s_back, s_sel, s_count;
static bool     s_hold, s_sweep, s_live, s_named_live, s_full, s_dirty, s_new, s_leaving, s_mdc, s_all_tone, s_urgent;
static int16_t  s_ch, s_dir;
static uint16_t s_noise[2];              /* VHF, UHF: 8ths of a raw level */
static uint8_t  s_looks[2];
static uint32_t s_tuned, s_heard, s_from, s_next, s_saved, s_leave_by, s_note_to, s_in_at, s_ease;
static char     s_id[12];                /* who talks now, or "" */
static bool     s_maybe;
static char     s_dtmf[12];
static uint8_t  s_dtmf_n, s_dtmf_was;
static uint32_t s_dtmf_at, s_tone_at;
static uint16_t s_tone, s_tone_n;
static char     s_tone_id[12];
static uint16_t s_syncs, s_w0;
static bool     s_wait;
static char     s_in[4];
static uint8_t  s_in_n;
static const char *s_note;
static TextEntry_t s_text;
static char     s_buf[12];
static char     s_edit[12];              /* the ID being named */

/* ---- small things */
static bool same(const char *a, const char *b)
{
	while (*a && *a == *b)
		a++, b++;
	return *a == *b;
}
static unsigned len(const char *a)
{
	unsigned n = 0;

	while (a[n])
		n++;
	return n;
}
static void copy(char *to, const char *from, unsigned size)
{
	while (*from && --size)
		*to++ = *from++;
	*to = 0;
}
static bool bit(const uint8_t *m, int i) { return m[i >> 3] >> (i & 7) & 1; }
static void note(const char *t) { s_note = t; s_note_to = gAppsUptimeMs + 1800u; s_next = 0; }
static void put_ch(char b[13], int i)
{
	Channel_t c;

	copy(b, CHANNEL_Load((uint16_t)i, &c) ? c.name : "", 13);
}
static bool list(void) { return s_mode != M_MINE; }

/* ---- names */
static Name_t *find(const char *id)
{
	for (unsigned i = 0; i < g->k.names; i++)
		if (same(g->k.name[i].id, id))
			return &g->k.name[i];
	return 0;
}
static const char *name_of(const char *id)
{
	const Name_t *n = find(id);

	return n ? n->name : 0;
}
static bool set_name(const char *id, const char *name)
{
	Name_t *n = find(id);

	if (!name[0]) {
		if (n) {
			for (unsigned i = (unsigned)(n - g->k.name); i + 1u < g->k.names; i++)
				g->k.name[i] = g->k.name[i + 1u];
			g->k.names--;
		}
		return true;
	}
	if (!n) {
		if (g->k.names >= NAMES)
			return false;
		n = &g->k.name[g->k.names++];
		copy(n->id, id, sizeof n->id);
	}
	copy(n->name, name, sizeof n->name);
	return true;
}

/* ---- keeping them */
static bool save(void)
{
	if (!s_store || !s_store->save(KEY_STORE, &g->k, sizeof g->k))
		return false;
	s_dirty = s_new = false;
	s_saved = gAppsUptimeMs;
	return true;
}
static void load(void)
{
	Keep_t *k = &g->k;
	bool ok = s_store && s_store->load(KEY_STORE, k, sizeof *k) == sizeof *k && k->names <= NAMES && k->logs <= LOGS;

	if (!ok)
		memset(k, 0, sizeof *k);
	for (unsigned i = 0; i < NAMES; i++)
		k->name[i].id[11] = k->name[i].name[10] = 0;
	for (unsigned i = 0; i < LOGS; i++) {
		k->log[i].id[11] = 0;
		k->log[i].at = 0;                /* the clock starts again with the radio */
		if (k->log[i].ch >= CHS)
			k->log[i].ch = -1;
	}
}

/* the radio's channels, those of the main screen's zone if it is in one */
static bool channels(void)
{
	const ZoneFeature_t *z = (const ZoneFeature_t *)SYS_Feature(SYS_FEATURE_ZONE, 1);
	unsigned zone = z ? z->get(APP_Side() == 'B') : 0;
	uint8_t in[ZONES_BITS_LEN];
	Channel_t c;

	s_ch = -1;
	memset(in, 0xFF, sizeof in);
	if (zone && zone <= ZONES_MAX) {
		EXTFLASH_Read(ZONES_BITS + (zone - 1u) * ZONES_BITS_LEN, in, sizeof in);
		EXTFLASH_Read(ZONES_NAMES + (zone - 1u) * 16u, (uint8_t *)g->zone, ZONES_NAME_LEN);
	}
	for (int i = 0; i < CHS; i++) {
		if (!bit(in, i) || !CHANNEL_Load((uint16_t)i, &c))
			continue;
		g->ch[i] = c.rx | (c.scan ? DOT : 0) | (c.has_ext && c.mode ? DIGI : 0) | (c.narrow ? 0 : WIDE) |
			(c.rx >= 16240000u && c.rx <= 16255000u ? WX : 0);
		if (s_ch < 0)
			s_ch = (int16_t)i;
	}
	return s_ch >= 0;
}

/* ---- who it is */
static void log_id(const char *id)
{
	Log_t *l = g->k.log, was;
	unsigned i = 0;

	while (i < g->k.logs && !same(l[i].id, id))
		i++;
	if (i < g->k.logs)
		was = l[i];
	else {
		memset(&was, 0, sizeof was);
		copy(was.id, id, sizeof was.id);
		if (g->k.logs < LOGS)
			g->k.logs++;
		else {                           /* the oldest one with a name goes first: the others are still to be named */
			i = LOGS - 1u;
			for (unsigned j = LOGS; j-- > 0;)
				if (name_of(l[j].id)) {
					i = j;
					break;
				}
		}
		s_new = true;
	}
	was.n += was.n < 65535u;
	was.at = gAppsUptimeMs | 1u;
	was.ch = list() ? s_ch : -1;
	for (; i > 0; i--)
		l[i] = l[i - 1u];
	l[0] = was;
}
static void heard_id(const char *id, bool maybe)
{
	s_heard = gAppsUptimeMs;
	s_next = 0;
	s_maybe = maybe;
	if (s_live && same(s_id, id))        /* the same at the start and the end: once */
		return;
	copy(s_id, id, sizeof s_id);
	log_id(id);
}

/* the digits of one ID are in: as they are, or, with the first lost while the squelch opened, the only name they fit */
static void digits_done(void)
{
	const Name_t *fit = 0;
	unsigned n = s_dtmf_n, fits = 0;

	s_dtmf[n + 1u] = 0;
	s_dtmf_n = 0;
	s_dtmf[0] = 'D';
	if (n < 2)
		return;
	if (name_of(s_dtmf)) {
		heard_id(s_dtmf, false);
		return;
	}
	if (n < 3)                           /* a voice can sound like a digit or two */
		return;
	for (unsigned i = 0; i < g->k.names; i++) {
		const Name_t *k = &g->k.name[i];

		if (k->id[0] == 'D' && len(k->id) == n + 2u && same(k->id + 2, s_dtmf + 1))
			fits++, fit = k;
	}
	if (fits == 1)
		heard_id(fit->id, true);
	else
		heard_id(s_dtmf, false);
}
static void dtmf(void)
{
	const char *h = s_menu ? s_menu->dtmf() : "";
	unsigned n = len(h);

	if (n && n != s_dtmf_was) {          /* the system's line grows by one, or starts again */
		if (s_dtmf_n < 10u)
			s_dtmf[1u + s_dtmf_n++] = h[n - 1u];
		s_dtmf_at = gAppsUptimeMs;
	}
	s_dtmf_was = (uint8_t)n;
	if (s_dtmf_n && gAppsUptimeMs - s_dtmf_at >= DIGITS_MS)
		digits_done();
}

static uint16_t crc(const uint8_t *p, int n)               /* CCITT, low bit first */
{
	uint16_t c = 0;

	while (n--) {
		c ^= *p++;
		for (int i = 0; i < 8; i++)
			c = (uint16_t)(c >> 1 ^ (c & 1 ? 0x8408 : 0));
	}
	return (uint16_t)~c;
}
/* raw: the 7 words after the sync word; how: bit 0 the bytes of a word swapped, bit 1 the bits of a byte, bit 2 all inverted.
 * Each bit is sent as the change from the one before; 16 x 7 interleaved, 7 bytes of data and 7 of checks. */
static bool mdc_decode(const uint16_t *raw, int how, uint8_t out[7])
{
	uint8_t bits[112], sent = 1;         /* the last bit of the sync word */

	for (int i = 0; i < 112; i++) {
		uint16_t w = raw[i / 16];
		int at = i % 16;

		if (how & 1)
			at ^= 8;
		if (how & 2)
			at ^= 7;
		sent ^= (uint8_t)((w >> (15 - at) & 1) ^ (how >> 2 & 1));
		bits[i] = sent;
	}
	memset(out, 0, 7);
	for (int i = 0; i < 56; i++)
		out[i / 8] |= (uint8_t)(bits[i % 7 * 16 + i / 7] << (i % 8));
	return crc(out, 4) == (out[4] | out[5] << 8) && (out[0] | out[1] | out[2] | out[3]);
}
static void mdc(void)
{
	const FskRxStat_t *st = FSKRX_Stat();
	const uint8_t *f;
	uint16_t before = st->words;

	(void)FSKRX_Poll(&f);                /* also sets the modem again after the system took the chip */
	if (st->syncs != s_syncs) {
		s_syncs = st->syncs;
		s_w0 = before;
		s_wait = true;
	}
	/* words come four at a time, so eight are there once the seven are */
	if (s_wait && (uint16_t)(st->words - s_w0) >= 8u) {
		uint16_t raw[FSKRX_RAW];
		uint8_t d[7];
		unsigned n = FSKRX_Raw(raw), back = (uint16_t)(st->words - s_w0);

		s_wait = false;
		if (back <= n)
			for (int how = 0; how < 16; how++)            /* the sync word's second half may still be there */
				if (mdc_decode(raw + n - back + how / 8, how & 7, d)) {
					if (d[0] <= 1u) {                     /* PTT, or an emergency: the sender's own number. Others may be the called one's */
						char id[8] = "M";

						UI_FormatHex(id + 1, (uint32_t)(d[2] << 8 | d[3]), 4);
						s_urgent = d[0] == 0;
						heard_id(id, false);
					}
					break;
				}
	}
}

/* the tone under the voice, once a transmission is under way */
static void tone(void)
{
	uint32_t v;
	uint16_t t = 0;

	if (RADIO_State() != RADIO_RX_OPEN)
		return;
	if (gVfo.rx_tone)
		t = gVfo.rx_tone, s_tone_n = 2, s_tone = t;       /* the squelch opened on it */
	else {
		if (gAppsUptimeMs - s_from < TONE_AT || s_wait || s_dtmf_n || gAppsUptimeMs < s_tone_at)
			return;
		if (!s_all_tone) {
			s_all_tone = true;
			BK4819_CssScanStart();
			s_tone_at = gAppsUptimeMs + 300u;
			return;
		}
		s_tone_at = gAppsUptimeMs + 100u;
		switch (BK4819_CssScanRead(&v)) {
		case BK4819_TONE_CTCSS: t = TONE_FromCtcss(v); break;
		case BK4819_TONE_DCS_N: t = TONE_FromDcsWord(v); break;
		default: break;
		}
	}
	s_tone_n = t && t == s_tone ? (uint16_t)(s_tone_n + 1u) : 0;
	s_tone = t;
	if (s_tone_n >= 2 && !s_tone_id[0]) {
		s_tone_id[0] = 'T';
		TONE_Format(s_tone_id + 1, t);
		s_next = 0;
	}
}

static void talk_start(void)
{
	s_live = true;
	s_from = gAppsUptimeMs;
	if (list())
		g->pen[s_ch] = 0;
	s_id[0] = s_tone_id[0] = 0;
	s_maybe = s_all_tone = s_urgent = false;
	s_tone = s_tone_n = 0;
	s_next = 0;
}
static void talk_end(void)
{
	if (s_dtmf_n)
		digits_done();
	if (!s_id[0] && s_tone_id[0]) {      /* nothing better */
		log_id(s_tone_id);
		copy(s_id, s_tone_id, sizeof s_id);
	}
	s_live = false;
	s_next = 0;
}

/* ---- the receiver */
static void sweep_end(void)
{
	if (s_sweep) {
		s_sweep = false;
		RADIO_ProbeEnd();
	}
}
static void set_vfo(int i)
{
	gVfo.freq = g->ch[i] & FREQ;
	gVfo.tx_freq = 0;
	gVfo.rx_tone = gVfo.tx_tone = 0;
	gVfo.rx_only = true;
	gVfo.narrow = !(g->ch[i] & WIDE);
	gVfo.mod = MOD_FM;
	gVfo.wfm = false;
	gVfo.ptt_id = 0;
	gVfo.squelch = s_was.squelch ? s_was.squelch : 3;
}
static void tune(int i)                  /* and stay a moment */
{
	if (s_live)
		talk_end();
	s_ch = (int16_t)i;
	set_vfo(i);
	if (s_sweep)
		sweep_end();                     /* applies it */
	else
		RADIO_Apply();
	s_tuned = s_heard = gAppsUptimeMs;
	s_wait = false;
	s_id[0] = 0;
	s_next = 0;
}
static void pick(void)                   /* the channels of this scan, one for each frequency */
{
	s_count = 0;
	memset(g->in, 0, sizeof g->in);
	for (int i = 0; i < CHS; i++) {
		uint32_t f = g->ch[i];
		bool twin = false;

		if (!f || f & (WX | DIGI) || (s_mode == M_SCAN && !(f & DOT)) || bit(g->skip, i))
			continue;
		for (int j = 0; j < i && !twin; j++)
			twin = bit(g->in, j) && !((g->ch[j] ^ f) & FREQ);
		if (!twin) {
			g->in[i >> 3] |= (uint8_t)(1u << (i & 7));
			s_count++;
		}
	}
}
static int next_of(int i, int dir)
{
	for (int n = 0; n < CHS; n++) {
		i = (i + dir + CHS) % CHS;
		if (bit(g->in, i))
			return i;
	}
	return -1;
}
/* A look at the next few. A level counts when it stands out of the band's noise, which is an average of the looks that found
 * nothing. */
static void sweep(void)
{
	if (!s_count) {
		s_hold = true;
		tune(s_ch);
		note("NO SCAN CHANNELS");
		return;
	}
	if (!s_sweep) {
		RADIO_ProbeBegin();
		s_sweep = true;
		s_next = 0;
	}
	for (int k = 0; k < 4; k++) {
		int i = next_of(s_ch, s_dir), b;
		uint16_t r, no;

		s_ch = (int16_t)i;
		set_vfo(i);
		b = gVfo.freq >= 30000000u;
		r = RADIO_ProbeRssi(gVfo.freq, 3200);
		no = s_noise[b];
		if (s_looks[b] < 24u) {          /* at first the quietest is the noise */
			s_looks[b]++;
			if (!no || r * 8u < no)
				s_noise[b] = (uint16_t)(r * 8u);
			if (s_looks[b] < 6u)
				continue;
			no = s_noise[b];
		}
		if (r >= no / 8u + 12u + g->pen[i]) {   /* 6 dB */
			tune(i);
			return;
		}
		s_noise[b] = (uint16_t)(no - no / 8u + r);
	}
}
static void step(int dir)
{
	int i = s_ch;

	if (s_hold) {                        /* every channel of the list */
		do
			i = (i + dir + CHS) % CHS;
		while (!g->ch[i]);
		tune(i);
	} else {
		if (s_live)
			talk_end();
		s_dir = (int16_t)dir;
		sweep();
	}
}
static void own(void)                    /* the radio's own side again, but for the volume */
{
	uint8_t volume = gVfo.volume;

	gVfo = s_was;
	gVfo.volume = volume;
}
static void mode(uint8_t m)
{
	if (s_live)
		talk_end();
	sweep_end();
	s_mode = m = s_ch < 0 ? M_MINE : m;  /* no channels: the radio's own only */
	s_id[0] = 0;
	s_full = true;
	s_hold = m == M_MINE;
	if (m == M_MINE) {
		own();
		gVfo.rx_only = true;             /* here only: VOX must not send either */
		RADIO_Apply();
	} else {
		pick();
		sweep();
	}
}

static void listen(void)
{
	uint32_t now = gAppsUptimeMs;
	bool on;

	if (RADIO_State() == RADIO_TX)       /* never by this app; VOX on the radio's own channel */
		return;
	if (now - s_ease >= 30000u) {        /* and slowly less again */
		s_ease = now;
		for (int i = 0; i < CHS; i++)
			g->pen[i] -= g->pen[i] != 0;
	}
	if (list() && !s_hold && s_sweep) {
		sweep();
		if (s_sweep)
			return;
	}
	mdc();
	on = RADIO_Carrier();                /* also before the squelch's tone is heard: an ID may come first */
	if (on) {
		s_heard = now;
		if (!s_live)
			talk_start();
	}
	dtmf();
	if (s_live) {
		if (on)
			tone();
		else if (now - s_heard >= SILENT_MS)
			talk_end();
	}
	if (!list() || s_hold || s_live)
		return;
	if (s_heard == s_tuned ? now - s_tuned >= TRY_MS : now - s_heard >= STAY_MS) {
		if (s_heard == s_tuned) {        /* a level, but nothing the squelch opens for: 4 dB more next time */
			if (g->pen[s_ch] < 60u)
				g->pen[s_ch] = (uint8_t)(g->pen[s_ch] + 8u);
			s_noise[gVfo.freq >= 30000000u] += 8u;
		}
		sweep();
	}
}

/* ---- the screen: a row is drawn when it changed */
static void row(unsigned i, int x, int y, const char *t, unsigned cols, uint16_t ink, uint16_t bg)
{
	char *was = g->line[i];

	if (same(was, t) && g->ink[i] == (uint16_t)(ink ^ bg))
		return;
	copy(was, t, sizeof g->line[i]);
	g->ink[i] = (uint16_t)(ink ^ bg);
	UI_PrintPadded(t, (uint8_t)x, (uint8_t)y, ink, bg, (uint8_t)cols);
}
static char *ago(char *o, uint32_t at)   /* four characters at most */
{
	uint32_t s = (gAppsUptimeMs - at) / 1000u;

	if (!at)
		return Put(o, "OLD");
	if (s < 60u)
		return Put(PutInt(o, (int)s), "S");
	if (s < 3600u)
		return Put(PutInt(o, (int)(s / 60u)), "M");
	return Put(PutInt(o, (int)(s / 3600u > 999u ? 999u : s / 3600u)), "H");
}
static void pad(char *b, unsigned to)
{
	unsigned n = len(b);

	while (n < to)
		b[n++] = ' ';
	b[to] = 0;
}
static char *mhz(char *b, uint32_t f)    /* "446.0000" */
{
	uint32_t r = f % 100000u / 10u;

	b = Put(PutInt(b, (int)(f / 100000u)), ".");
	for (uint32_t d = 1000u; d; d /= 10u)
		*b++ = (char)('0' + r / d % 10u);
	*b = 0;
	return b;
}
static const char *kind(const char *id) { return id[0] == 'M' ? "MDC " : id[0] == 'D' ? "DTMF " : "TONE "; }

static void draw_main(bool full)
{
	RadioState_t st = RADIO_State();
	bool sweeping = list() && s_sweep;
	const char *who = s_id[0] ? s_id : s_live ? s_tone_id : "", *nm = who[0] ? name_of(who) : 0;
	uint16_t bg = s_live ? RGB565(0, 60, 24) : RGB565(16, 24, 40), ink;
	char b[40], *o;

	if (full) {
		Clear("ID SCANNER", "");
		memset(g->line, 1, sizeof g->line);
		for (unsigned i = 0; i < 14; i++)
			g->line[i][23] = 0;
		ST7735S_FillRect(0, 77, 128, 1, COLOR_FAINT);
	}
	o = s_mode == M_MINE ? "MAIN" : s_hold ? "HOLD" : s_mode == M_SCAN ? "SCAN" : "ALL";
	if (!same(g->line[0], o)) {
		copy(g->line[0], o, sizeof g->line[0]);
		UI_TitleRight(o, s_hold ? COLOR_WARN : COLOR_INFO);
	}

	/* the channel */
	o = b;
	if (s_in_n) {
		o = Put(Put(o, "CHANNEL "), s_in);
		Put(o, "_");
	} else if (s_mode == M_MINE) {
		int c = APP_Channel();

		if (c >= 0) {
			o = Put(PutInt(o, c + 1), " ");
			Put(o, APP_ChannelName());
		} else
			Put(o, "VFO");
	} else if (sweeping)
		Put(PutInt(Put(o, "SCANNING "), s_count), " CHANNELS");
	else {
		o = Put(PutInt(o, s_ch + 1), " ");
		put_ch(o, s_ch);
	}
	row(1, 2, 14, b, 21, s_in_n ? COLOR_WARN : sweeping ? COLOR_DIM : COLOR_TEXT, COLOR_BG);
	o = b;
	*o = 0;
	if (s_note && gAppsUptimeMs < s_note_to)
		Put(o, s_note);
	else if (!sweeping) {
		o = mhz(o, gVfo.freq);
		pad(b, 10);
		o = b + 10;
		if (s_mode != M_MINE && g->ch[s_ch] & DIGI)
			Put(o, "DIGITAL");
		else if (st == RADIO_RX_OPEN)
			Put(PutInt(Put(o, " "), RADIO_Rssi() / 2 - 160), " DBM");
	}
	else if (g->zone[0])
		Put(Put(o, "ZONE "), g->zone);
	row(2, 2, 25, b, 21, s_note && gAppsUptimeMs < s_note_to ? COLOR_WARN : COLOR_INFO, COLOR_BG);

	/* who */
	if (full || g->ink[13] != bg) {
		g->ink[13] = bg;
		ST7735S_FillRect(0, 37, 128, 38, bg);
		g->line[3][0] = g->line[4][0] = 1;
	}
	ink = s_live ? COLOR_TEXT : COLOR_DIM;
	if (who[0]) {
		copy(b, nm ? nm : who + 1, 11);
		if (!nm)
			ink = s_live ? COLOR_WARN : COLOR_DIM;
	} else
		Put(b, s_live ? "NO ID" : sweeping ? "" : "NO SIGNAL");
	if (!who[0])
		ink = COLOR_DIM;
	pad(b, 10);
	if (!same(g->line[3], b) || g->ink[3] != ink) {
		copy(g->line[3], b, sizeof g->line[3]);
		g->ink[3] = ink;
		UI_PrintString(b, 4, 42, ink, bg, 2);
	}
	b[0] = 0;
	if (who[0]) {
		bool sos = s_urgent && who[0] == 'M';

		o = Put(b, kind(who));
		if (nm || sos || who[0] == 'T')
			o = Put(o, who + 1);
		Put(o, sos ? " EMERGENCY" : who[0] == 'T' ? " GROUP" : !nm ? "ID, UNNAMED" : s_maybe ? "?" : "");
	}
	row(4, 4, 62, b, 20, s_urgent && s_id[0] == 'M' ? COLOR_WARN : s_live ? COLOR_TEXT : COLOR_DIM, bg);

	/* the last ones */
	for (unsigned i = 0; i < 5; i++) {
		b[0] = 0;
		if (i < g->k.logs) {
			const Log_t *l = &g->k.log[i];
			const char *n = name_of(l->id);

			copy(b, n ? n : l->id, 11);
			pad(b, 11);
			o = b + 11;
			o = l->ch >= 0 ? PutInt(Put(o, "CH"), l->ch + 1) : Put(o, "MAIN");
			pad(b, 17);
			ago(b + 17, l->at);
		} else if (!i)
			Put(b, "NO IDS RECEIVED");
		row(5 + i, 2, (int)(80 + 10 * i), b, 21, i < g->k.logs && name_of(g->k.log[i].id) ? COLOR_TEXT : COLOR_DIM, COLOR_BG);
	}
}

static unsigned items(void) { return s_page == P_NAMES ? g->k.names : g->k.logs; }
static void draw_list(bool full)
{
	unsigned n = items(), top;
	char b[40], *o;

	if (n && s_sel >= n)
		s_sel = (uint8_t)(n - 1u);
	top = s_sel < ROWS ? 0 : s_sel - (ROWS - 1u);
	if (full) {
		Clear(s_page == P_NAMES ? "NAMES" : "ID LOG", "");
		memset(g->line, 1, sizeof g->line);
		for (unsigned i = 0; i < 14; i++)
			g->line[i][23] = 0;
	}
	o = PutInt(b, n ? s_sel + 1 : 0);
	PutInt(Put(o, "/"), (int)n);
	if (!same(g->line[0], b)) {
		copy(g->line[0], b, sizeof g->line[0]);
		UI_TitleRight(b, COLOR_INFO);
	}
	for (unsigned i = 0; i < ROWS; i++) {
		unsigned k = top + i;
		bool sel = n && k == s_sel;
		const char *nm = 0;

		b[0] = 0;
		if (k < n) {
			const char *id = s_page == P_NAMES ? g->k.name[k].id : g->k.log[k].id;

			nm = name_of(id);
			o = Put(b, id);
			if (nm) {
				pad(b, len(b) < 11u ? 11u : len(b));
				copy(b + 11, nm, 11);
			} else {
				const Log_t *l = &g->k.log[k];

				pad(b, 11);
				o = Put(PutInt(b + 11, l->n), "X ");
				if (l->ch >= 0)
					PutInt(Put(o, "CH"), l->ch + 1);
			}
		} else if (!n && i == 1)
			Put(b, s_page == P_NAMES ? "NO SAVED NAMES" : "NO IDS RECEIVED");
		row(1 + i, 1, (int)(14 + 11 * i), b, 21, sel ? COLOR_BG : nm ? COLOR_TEXT : COLOR_INFO, sel ? COLOR_ACCENT : COLOR_BG);
	}
	Put(b, s_note && gAppsUptimeMs < s_note_to ? s_note : "MENU NAME * ADD  V/M");
	row(11, 1, 118, b, 21, COLOR_DIM, COLOR_BG);
}
static void draw_text(bool full)
{
	char b[24];

	if (full) {
		Clear(s_page == P_ID ? "ADD AN ID" : "NAME", "");
		memset(g->line, 1, sizeof g->line);
		for (unsigned i = 0; i < 14; i++)
			g->line[i][23] = 0;
		if (s_page == P_ID) {
			Print(6, s_mdc ? "4 DIGITS, 0-9 A-F" : "3 TO 10 DIGITS", COLOR_DIM);
			Print(7, "V/M  MDC OR DTMF", COLOR_DIM);
		} else
			Print(7, "BLANK: REMOVE NAME", COLOR_DIM);
		Print(8, "#  CHANGE MODE", COLOR_DIM);
		Print(9, "* DELETE  MENU SAVE", COLOR_DIM);
	}
	if (s_page == P_ID)
		Put(b, s_mdc ? "MDC1200 UNIT" : "DTMF ID");
	else
		Put(Put(b, kind(s_edit)), s_edit + 1);
	row(1, 2, 18, b, 21, COLOR_INFO, COLOR_BG);
	TEXT_Line(&s_text, b, 10);
	pad(b, 10);
	if (!same(g->line[2], b)) {
		copy(g->line[2], b, sizeof g->line[2]);
		UI_PrintString(b, 4, 38, COLOR_TEXT, COLOR_BG, 2);
	}
	row(3, 2, 62, s_note && gAppsUptimeMs < s_note_to ? s_note : TEXT_ModeName(&s_text), 21,
	    s_note && gAppsUptimeMs < s_note_to ? COLOR_WARN : COLOR_DIM, COLOR_BG);
}

/* ---- the keys */
static void go(uint8_t page)
{
	s_page = page;
	s_full = true;
	s_in_n = 0;
	s_note = 0;
}
static void type_id(void)
{
	s_buf[0] = 0;
	TEXT_Start(&s_text, s_buf, s_mdc ? 4 : 10, TEXT_NAME);
	s_text.numbers = true;
	go(P_ID);
}
static void type_name(const char *id)
{
	const char *n = name_of(id);

	copy(s_edit, id, sizeof s_edit);
	copy(s_buf, n ? n : "", 11);
	TEXT_Start(&s_text, s_buf, 10, TEXT_NAME);
	go(P_NAME);
}
static bool id_ok(void)
{
	unsigned n = len(s_buf);

	for (unsigned i = 0; i < n; i++) {
		char c = s_buf[i];

		if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= (s_mdc ? 'F' : 'D')) || (!s_mdc && (c == '*' || c == '#'))))
			return false;
	}
	return s_mdc ? n == 4 : n >= 3 && n <= 10;
}
static void key_text(KEY_Code_t k)
{
	TextResult_t r;

	if (s_page == P_ID && k == KEY_VM) {
		s_mdc = !s_mdc;
		TEXT_End();
		type_id();
		return;
	}
	r = TEXT_Key(&s_text, k, gAppsUptimeMs);
	if (r == TEXT_CANCEL)
		go(s_back);
	else if (r == TEXT_DONE && s_page == P_ID) {
		if (id_ok()) {
			char id[12];

			id[0] = s_mdc ? 'M' : 'D';
			copy(id + 1, s_buf, 11);
			type_name(id);
		} else {
			gTextActive = true;          /* go on typing */
			note("INVALID ID");
		}
	} else if (r == TEXT_DONE) {
		while (s_text.len && s_buf[s_text.len - 1u] == ' ')
			s_buf[--s_text.len] = 0;
		go(s_back);
		if (set_name(s_edit, s_buf)) {
			s_dirty = true;
			note(s_buf[0] ? "NAME SAVED" : "NAME REMOVED");
		} else
			note("LIST FULL (64)");
	}
}
static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k), dir = k == KEY_ACT_UP ? 1 : k == KEY_ACT_DOWN ? -1 : 0;

	if (!g)
		return APPS_EXIT;
	s_next = 0;
	if (s_leaving)
		return APPS_STAY;
	if (s_page == P_ID || s_page == P_NAME) {
		key_text(k);
		return APPS_STAY;
	}
	if (s_page != P_MAIN) {
		unsigned n = items();

		if (k == KEY_ACT_EXIT)
			go(P_MAIN);
		else if (k == KEY_VM) {
			s_sel = 0;
			go(s_page == P_HEARD ? P_NAMES : P_HEARD);
		} else if (dir && n)             /* UP is up the list */
			s_sel = (uint8_t)((s_sel + n - (unsigned)dir) % n);
		else if (k == KEY_ACT_MENU && n) {
			s_back = s_page;
			type_name(s_page == P_NAMES ? g->k.name[s_sel].id : g->k.log[s_sel].id);
		} else if (k == KEY_STAR) {
			s_back = s_page;
			type_id();
		}
		return APPS_STAY;
	}
	if (k == KEY_ACT_EXIT) {
		if (s_in_n) {
			s_in_n = 0;
			return APPS_STAY;
		}
		if ((!s_dirty && !s_new) || save())
			return APPS_EXIT;
		s_leaving = true;                /* saves are 5 s apart: wait for it */
		s_leave_by = gAppsUptimeMs + 7000u;
		note("SAVING");
		s_note_to = s_leave_by;
	} else if (k == KEY_ACT_MENU) {
		s_sel = 0;
		go(P_HEARD);
	} else if (k == KEY_VM)
		mode((uint8_t)((s_mode + 1u) % 3u));
	else if (s_mode == M_MINE) {
		if (dir) {
			if (s_live)
				talk_end();
			own();
			APP_Step(dir);
			s_was = gVfo;
			gVfo.rx_only = true;
			s_id[0] = 0;
		}
	} else if (dir)
		step(dir);
	else if (k == KEY_STAR) {
		s_hold = !s_hold;
		if (s_hold && s_sweep)
			tune(s_ch);
		else if (!s_hold && !s_live)
			sweep();
	} else if (k == KEY_EQUALS && !s_sweep) {
		g->skip[s_ch >> 3] |= (uint8_t)(1u << (s_ch & 7));
		for (int i = 0; i < CHS; i++)    /* and its twins */
			if (!((g->ch[i] ^ g->ch[s_ch]) & FREQ))
				g->skip[i >> 3] |= (uint8_t)(1u << (i & 7));
		pick();
		note("CHANNEL SKIPPED");
		s_hold = false;
		step(s_dir);
	} else if (d >= 0 && s_in_n < 3) {
		s_in[s_in_n++] = (char)('0' + d);
		s_in[s_in_n] = 0;
		s_in_at = gAppsUptimeMs;
	}
	return APPS_STAY;
}
static void typed(void)                  /* a channel's number: three digits, or two and a pause */
{
	int n = 0;

	if (!s_in_n || (s_in_n < 3 && gAppsUptimeMs - s_in_at < 1500u))
		return;
	for (unsigned i = 0; i < s_in_n; i++)
		n = n * 10 + s_in[i] - '0';
	s_in_n = 0;
	s_next = 0;
	if (n < 1 || n > CHS || !g->ch[n - 1]) {
		note(g->zone[0] ? "NOT IN THIS ZONE" : "NO SUCH CHANNEL");
		return;
	}
	s_hold = true;
	tune(n - 1);
}

#if MON_ENABLE
#define LIST_KIND "ID"
#define LIST_MOST NAMES
/* ---- A list from the PC (radio_lists.py). This part is the same in MINI SAT, ID SCANNER and TONE OUT. */
/*   list            answers "@list KIND ROWS MOST SAVED *HHHH" */
/*   list get I      "@row I TEXT *HHHH", up to 8 rows from I on */
/*   list begin N    then  list row I TEXT  for each, then  list end CRC : nothing changes before that, or if anything is wrong */
static bool        list_begin(unsigned n);              /* the app's own side of it */
static bool        list_row(const char *text);
static bool        list_end(void);
static unsigned    list_rows(void);
static void        list_text(char *b, unsigned i);
static uint32_t    s_lcrc;
static uint16_t    s_ln, s_lwant;
static bool        s_lopen;

static const char *list_word(const char *s, const char *w)   /* what follows w, or 0 */
{
	while (*w)
		if (*s++ != *w++)
			return 0;
	return *s && *s != ' ' ? 0 : *s ? s + 1 : s;
}

static bool list_num(const char **s, uint32_t *v)      /* a number, and the blank after it */
{
	uint32_t r = 0;
	const char *a = *s;

	for (; **s >= '0' && **s <= '9'; ++*s) {
		if (r > 429496728u)
			return false;
		r = r * 10u + (uint32_t)(**s - '0');
	}
	if (*s == a || (**s && **s != ' '))
		return false;
	if (**s)
		++*s;
	*v = r;
	return true;
}

static bool list_name(char *to, unsigned size, const char *s)   /* the rest of the line: 1 to size - 1 letters the screen has */
{
	unsigned n = 0;

	for (; s[n]; n++) {
		if (n + 1u >= size || s[n] < ' ' || s[n] > '_')
			return false;
		to[n] = s[n];
	}
	to[n] = 0;
	return n && s[0] != ' ' && s[n - 1u] != ' ';
}

static void list_say(char *b)                          /* the cable flips bits: a sum at the end, x = 31 x + letter */
{
	unsigned x = 0;
	char *o = b;

	while (*o)
		x = x * 31u + (uint8_t)*o++;
	o = Put(o, " *");
	for (int k = 12; k >= 0; k -= 4)
		*o++ = "0123456789ABCDEF"[x >> k & 15u];
	*o = 0;
	MON_Line(b);
}

static bool list_line(const char *s)
{
	char b[160];
	uint32_t i;
	const char *a = list_word(s, "list");

	if (!a)
		return false;
	if (!*a) {
		PutInt(Put(PutInt(Put(PutInt(Put(b, "@list " LIST_KIND " "), (int)list_rows()), " "), LIST_MOST), " "), !s_dirty);
		list_say(b);
		return true;
	}
	if ((s = list_word(a, "get")) != 0) {
		if (!list_num(&s, &i))
			return false;
		for (uint32_t e = i + 8u; i < e && i < list_rows(); i++) {
			list_text(Put(PutInt(Put(b, "@row "), (int)i), " "), i);
			list_say(b);
		}
		return true;
	}
	if ((s = list_word(a, "begin")) != 0) {
		s_lopen = list_num(&s, &i) && i <= LIST_MOST && list_begin(i);
		s_lwant = (uint16_t)i;
		s_ln = 0;
		s_lcrc = 0xFFFFFFFFu;
		return s_lopen;
	}
	if (!s_lopen)
		return false;
	if ((s = list_word(a, "row")) != 0) {
		if (!list_num(&s, &i))
			return false;
		if (i + 1u == s_ln)                            /* again: its answer was lost */
			return true;
		if (i != s_ln || i >= s_lwant || !list_row(s))
			return false;
		s_ln++;
		do {
			s_lcrc ^= *s ? (uint8_t)*s : 10u;
			for (int k = 0; k < 8; k++)
				s_lcrc = s_lcrc >> 1 ^ (s_lcrc & 1u ? 0xEDB88320u : 0u);
		} while (*s++);
		return true;
	}
	if ((s = list_word(a, "end")) != 0) {
		s_lopen = false;
		return list_num(&s, &i) && s_ln == s_lwant && i == ~s_lcrc && list_end();
	}
	return false;
}

/* its rows: ID NAME, such as  M1A2B ENGINE 5  or  D12345 BASE */
static bool list_begin(unsigned n)
{
	(void)n;
	if (!g->in_names)
		g->in_names = (Name_t *)malloc(NAMES * sizeof(Name_t));
	return g->in_names != 0;
}

static bool list_row(const char *s)
{
	Name_t *n = &g->in_names[s_ln];
	unsigned k = 0;

	for (; s[k] && s[k] != ' '; k++) {
		if (k >= 11u || !(s[k] == '.' || s[k] == '*' || s[k] == '#' || (s[k] >= '0' && s[k] <= '9') || (s[k] >= 'A' && s[k] <= 'Z')))
			return false;
		n->id[k] = s[k];
	}
	n->id[k] = 0;
	if (k < 2u || !s[k] || (s[0] != 'M' && s[0] != 'D' && s[0] != 'T'))
		return false;
	for (unsigned i = 0; i < s_ln; i++)
		if (same(g->in_names[i].id, n->id))
			return false;
	return list_name(n->name, 11, s + k + 1u);
}

static bool list_end(void)
{
	memset(g->k.name, 0, sizeof g->k.name);
	memcpy(g->k.name, g->in_names, s_ln * sizeof(Name_t));
	g->k.names = (uint8_t)s_ln;
	s_dirty = true;
	s_next = 0;
	return true;
}

static unsigned list_rows(void) { return g->k.names; }
static void list_text(char *b, unsigned i) { Put(Put(Put(b, g->k.name[i].id), " "), g->k.name[i].name); }
#endif

/* ---- the app */
static void enter(void)
{
	s_menu = (const MenuFeature_t *)SYS_Feature(SYS_FEATURE_MENU, 2);
	s_store = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 2);
	s_input = (const InputFeature_t *)SYS_Feature(SYS_FEATURE_INPUT, INPUT_FEATURE_REV);
	g = (Big_t *)malloc(sizeof *g);
	if (!g)
		return;
	memset(g, 0, sizeof *g);
	load();
	(void)channels();
#if MON_ENABLE
	gMonApp = list_line;
#endif
	if (s_input)
		s_input->claim(INPUT_PTT);
	s_page = P_MAIN;
	s_dirty = s_new = s_leaving = s_live = s_sweep = s_wait = false;
	s_id[0] = s_tone_id[0] = 0;
	s_in_n = s_dtmf_n = 0;
	s_note = 0;
	s_noise[0] = s_noise[1] = 0;
	s_looks[0] = s_looks[1] = 0;
	s_dir = 1;
	s_saved = s_ease = gAppsUptimeMs;
	s_dtmf_was = (uint8_t)(s_menu ? len(s_menu->dtmf()) : 0);
	APP_OwnSide();
	s_was = gVfo;
	APP_HoldSaves(true);
	FSKRX_Start(0);
	FSKRX_SetSync(0x8DBF, 0x6658);       /* the end of MDC1200's sync word 07 09 2A 44 6F as it is sent */
	s_syncs = FSKRX_Stat()->syncs;
	mode(M_SCAN);
	if (s_ch < 0)
		note("NO MEMORY CHANNELS");
}
static void leave(void)
{
#if MON_ENABLE
	gMonApp = 0;
#endif
	if (!g)
		return;
	if (s_page == P_ID || s_page == P_NAME)
		TEXT_End();
	if (s_dirty || s_new)
		save();
	sweep_end();
	FSKRX_SetSync(0, 0);
	FSKRX_Stop();
	own();
	RADIO_Apply();
	APP_HoldSaves(false);
	if (s_input)
		s_input->release(INPUT_PTT);
	free(g->in_names);
	free(g);
	g = 0;
}
static AppsResult_t tick(bool full)
{
	uint32_t now = gAppsUptimeMs;

	if (!g) {
		if (full) {
			Clear("ID SCANNER", "");
			Print(4, "NOT ENOUGH MEMORY", COLOR_WARN);
		}
		return APPS_STAY;
	}
	if (s_leaving && (save() || now >= s_leave_by))
		return APPS_EXIT;
	typed();
	listen();
	if ((s_dirty && now - s_saved >= 5500u) || (s_new && now - s_saved >= AUTOSAVE))
		save();
	full = full || s_full;
	if (full || now >= s_next) {
		s_full = false;
		s_next = now + 250u;
		if (s_page == P_MAIN)
			draw_main(full);
		else if (s_page == P_HEARD || s_page == P_NAMES)
			draw_list(full);
		else
			draw_text(full);
	}
	return APPS_STAY;
}

USER_APP_RX("ID SCANNER", enter, key, tick, leave,
            "UP/DN  NEXT CHANNEL\n*  HOLD / SCAN\n0-9  CHANNEL NUMBER\nV/M  CHANNEL SET\n=  SKIP CHANNEL\nMENU  IDS AND NAMES\nEXIT  CLOSE APP\nRECEIVE ONLY");
