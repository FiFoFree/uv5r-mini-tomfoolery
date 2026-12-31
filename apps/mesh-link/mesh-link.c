/* MESH LINK 0.6: keeps the radio connected to a node that runs Meshtastic firmware while other apps are open. It is chosen and paired
 * with here once; after EXIT it goes on in the background (apps.h APP_Background), comes back by itself when the link is lost, keeps
 * the node list and the messages, beeps for a new one, and gives the node's time and place to the system (SYS_FEATURE_FIX). Text
 * messages go out through it too: written here, or by an app that is open beside it (Door_t). One waits while there is no link, up to
 * LATE. Nothing else goes over the air. MINI MESH from 1.1 on is the screens to it: it reads what is here where it is (Door_t).
 *
 * Its RAM is its own (APP_RESIDENT, 12 KB at 0x9000), taken from the Bluetooth heap. In the emulator JieLi's controller, scanning and
 * calling a node, had 14,816 bytes of that heap in use with 19,496 there on KS10 (32 receive buffers, bt_le.c start()), and 8,344 on KS9
 * and KS8 (10 buffers); without the app 19,520 of 31,784 (48).
 *
 * The link itself (rings, L2CAP, GATT, legacy pairing by passkey, protobufs) is MINI MESH 0.9's, where its sources are named.
 *
 * Meshtastic(R) is a registered trademark of Meshtastic LLC. This is not affiliated with or endorsed by the Meshtastic project. */
#include "app/userapp.h"
#include "bt/bt.h"
#include "platform/jl_sdk/bt_le.h"
#include "store/name.h"
#include "ui/textentry.h"
#include "board.h"
#include "driver/gpio.h"

#define APP_VERSION "0.6"
#define APP_NEEDS "BT_HciSend"
#define APP_BT 1                         /* it needs the radio block: others of that kind let go of it first */
#define APP_RESIDENT 1                   /* RAM of its own: it goes on while other apps are open */

typedef uint32_t u32;
#define C_GRN RGB565(103, 234, 148)

/* ------------------------------------------------------------------ sizes and state */
#define RING    1024u                    /* a power of two. One answer is open at a time: at most 251 bytes, 10 packets */
#define MTU     247                      /* the most the nRF52 nodes take */
#define L2MAX   (MTU + 8)
#define VALUE   520                      /* a FromRadio: 512 at most */
#define TXQ     292                      /* the largest frame is one with a text in it, MTU + 4; and a short answer beside it */
#define NODES   146
#define MSGS    200                      /* at most, however short */
#define TEXT    200                      /* of a message, kept */
#define AROUND  29                       /* of a write with a message in it: all but its text, at most */
#define LATE    900000u                  /* ms a message waits for the link, then it is not sent any more */
#define WAITING 4                        /* messages that wait at once */
#define NAME    18                       /* of a node's name, kept */
#define FOUND   8
/* Looking and calling go in pieces, each started anew: on one radio 47 of 63 calls of 10 s got no answer (0.1, 2026-12-30, the node in a
 * pocket). Why isn't known; one that hangs costs 1.5 s this way. The key 5 page tells if the node was heard meanwhile, and how strong */
#define SLICE   1500u
#define SLICES  5u
#define AGAIN   12u                      /* calls in one try, see call() */
#define TO_ALL  0xFFFFFFFFu
#define COLS    21

/* The store: one piece of RAM. The nodes are at its start, one after another, each as long as its names need; the messages at its end, the
 * newest first, each as long as its text. What is between them is free. A new node or message that doesn't fit pushes messages out
 * (make_room); all NODES nodes with the longest names leave MSG_LEAST for messages.
 *
 * heard: UTC, 0 not known. snr: 1/4 dB, -128 not known. hops, batt: 255 not known. bits: how much of its place it tells, 32 all; 0 no place.
 * at: when it was there. key: its own key is known, so what is sent to it alone only it can read. net: heard over the internet. fav: a favorite, as our node keeps them. text: the short name, then the long one, no 0 */
typedef struct { u32 num, heard, at; int32_t lat, lon; int8_t snr; uint8_t hops, batt, bits : 6, fav : 1, net : 1, short_n : 4, key : 1, name_n; char text[2]; } Node_t;
/* from whom, when it came (gAppsUptimeMs), its number on the mesh. kind: 0 to all, 1 to us, 2 a reaction. text: n bytes and a 0.
 * mine: from us, from: to whom it is (TO_ALL: channel ch), st: what became of it. key: it came, or went, encrypted with the keys of the
 * two (MeshPacket.pki_encrypted), not only with the channel's */
typedef struct { u32 from, ms, id; uint8_t ch : 4, key : 1, n, kind : 2, direct : 1, seen : 1, mine : 1, st : 3; char text[1]; } Msg_t;
enum { S_WAIT, S_GIVEN, S_SENT, S_HEARD, S_THERE, S_FAILED, S_ALONE, S_NOKEY };
#define NODE_HEAD 26u
#define MSG_HEAD  15u
_Static_assert(__builtin_offsetof(Node_t, text) == NODE_HEAD && __builtin_offsetof(Msg_t, text) == MSG_HEAD, "sizes");
#define MSG_SIZE(n) UP4(MSG_HEAD + (n) + 1u)
#define UP4(n)    (((n) + 3u) & ~3u)
#define STORE     8960u
#define NODE_MOST UP4(NODE_HEAD + 4u + NAME)
#define MSG_LEAST 1950u
_Static_assert(STORE % 4u == 0 && NODES * NODE_MOST + MSG_LEAST <= STORE, "too many nodes for the store");

typedef struct { uint8_t addr[6], type, mesh; int8_t rssi; u32 ms; char name[20]; } Found_t;   /* addr least significant first */
typedef struct { uint8_t addr[6], type, on : 1, quiet : 1; u32 pin; char name[20]; } Keep_t;

typedef struct {
	/* from the controller, in its order: length, kind, handle (2), bytes */
	volatile uint16_t ring_w, ring_r;
	volatile bool lost;
	uint8_t  ring[RING];
	uint8_t  l2[L2MAX];
	uint8_t  txq[TXQ];                   /* L2CAP frames going out, one after another */
	union {
		uint8_t val[VALUE];              /* the FromRadio being read */
		Found_t found[FOUND];            /* while looking, when nothing is read */
	};
	char     chan[8][12];
	char     edit[TEXT + 1];             /* what is being written; it stays when the page is left */
	u32      store[STORE / 4u];
} Work_t;

enum { V_LIST, V_MAIN, V_PIN, V_TEST, V_TO, V_WRITE, V_ABOUT, V_HELP };
enum { P_OFF, P_LOOK, P_CONNECT, P_FIND, P_PAIR, P_SYNC, P_READY, P_WAIT, P_STOP };   /* how far */
enum { A_NONE, A_MTU, A_SERVICE, A_CHARS, A_CCCD, A_ON, A_WANT, A_READ, A_MORE, A_TIME, A_SEND, A_FAV, A_TRACE };   /* the question to its server that is open */
enum { K_MORE, K_FIRST, K_UP, K_DOWN, K_ENC };

/* The door for an app that is open beside this one: the start of its RAM, MAP_RES_RAM (the only variable that isn't 0 at first, so
 * .data is this alone). It is there if magic is right and alive is gAppsUptimeMs of not long ago; that app's own copy of Ask_t is in its
 * own RAM, and ask is where. It is taken within a tick: ask is 0 again then, id is the message's number (0: not taken: none of 1 to
 * TEXT letters, or WAITING wait already) and st what becomes of it from then on. */
typedef struct { u32 check, to; uint8_t ch, n; char text[2]; } Ask_t;       /* check: DOOR ^ to ^ n */
#define DOOR 0x324B4C4Du                 /* "MLK2": MINI MESH 1.0 and MESH LINK 0.3 had "MLK1", with other Node_t and Msg_t */
/* the way to a node and back (TRACEROUTE_APP): the nodes between, 0xFFFFFFFF one that didn't say; how well each heard the one before it,
 * 1/4 dB, -128 not known: one more than nodes, the last is the end's. st as a message's: S_THERE, the answer is here */
#define HOPS 8
typedef struct { u32 to, id, ms; uint8_t st, there, back, back_told; u32 way[2][HOPS]; int8_t snr[2][HOPS + 1]; } Trace_t;
typedef struct {
	u32 magic, alive;
	Ask_t *volatile ask;
	u32 id;
	uint8_t st, linked;
	uint8_t rev, most;                       /* from here on for rev 3 (0.3), 4 (0.4). most: letters a text may have now */
	u32 change;                              /* another number when something here may look different */
	const uint8_t *store;                    /* Node_t up to low, Msg_t from high on, newest first: seen may be set there. Good until this app's next tick */
	const char (*chan)[12];
	const void *fix;                         /* Fix_t: the node's time (right at fix_at) and place */
	const char *name, *note;
	u32 fix_at, me, air, ready_ms;           /* air: packets heard over the air, in all */
	uint16_t low, high, volt;
	uint8_t nodes, msgs, chans, phase, batt, gps, rough, tries;
	uint8_t exact, fixed, asking, waits;
	uint8_t keys, spare[3];                  /* our node has keys of its own, and uses them */
	const void *trace;                       /* Trace_t */
	u32 reader;                              /* set by an app that shows the messages, every tick: gAppsUptimeMs | 1 */
} Door_t;
Door_t gMeshDoor = { .magic = DOOR, .rev = 4 };
/* From rev 3 an Ask_t whose check has OP in it too is not a text: ch says what. id is then 1: done, 0: not */
#define OP 0x00504F00u
enum { OP_FAV = 1, OP_NO_FAV, OP_AGAIN, OP_CLEAR, OP_CALL, OP_TRACE };    /* to: the node; read its settings again; to, n: a conversation's messages, n 255 all; try the link again */

static Work_t  s_w;
#define W (&s_w)
static Keep_t  s_keep;
static bool    s_alive;                  /* opened again with the RAM as it was left */
static bool    s_behind;                 /* in the background: nothing is drawn */
static bool    s_bt;                     /* Bluetooth is on for us */
static uint8_t s_view, s_back, s_phase, s_sel, s_nfound, s_nodes, s_msgs, s_scroll;
static bool    s_dirty, s_full, s_scan, s_trying, s_up, s_ks8, s_unsaved;
static bool    s_enc, s_sub, s_more, s_done, s_exact;
static u32     s_trying_ms, s_since, s_retry, s_poll, s_ask_ms, s_draw_ms, s_ready_ms, s_bt_ms;
static uint16_t s_low, s_high;           /* the store's free part: from, to */
static uint8_t s_own[6];                 /* our address, as on the air */
static volatile bool s_own_ok;
static uint16_t s_handle, s_mtu, s_l2_n, s_val_n;
static volatile uint8_t s_gone;          /* packets the controller has sent */
static uint8_t  s_sent;
static u32      s_tx_ms;
static uint16_t s_tx_n, s_tx_at, s_tx_left;
static uint8_t  s_ask;
static uint16_t s_from, s_to, s_num, s_last;   /* handles: fromradio, toradio, fromnum's value, the service's end */
static u32      s_me, s_nonce;
static uint8_t  s_tries, s_reason, s_att_err;
static uint8_t  s_again_n;               /* calls it didn't hear, one after another */
static bool     s_call, s_heard;         /* a call is due at s_call_at; something came over this link */
static u32      s_call_at;
static bool     s_had;                   /* the node chosen has been read to the end at least once */
static const char *s_note;
static char     s_pin[7];
static uint8_t  s_pin_n;
/* what the TEST page counts, until 0 is pressed there */
static u32      s_t0, s_linked, s_longest, s_packets, s_reads;   /* ms, ms, ms */
static uint16_t s_drops, s_calls, s_missed, s_texts, s_bad;
static uint8_t  s_ends[3], s_ends_n;     /* why the last links ended, newest first */
static int8_t  s_ends_at[3];             /* and how strong it was when it was found again; 0 not yet */
static u32      s_out_ms, s_longest_out, s_ticked, s_slow;       /* when the link went (0: it is there), the longest without; the longest between two ticks */
static uint16_t s_looks, s_seen_n;       /* looked for it, and it was there */
static int8_t   s_rssi;                  /* the last time */
static uint8_t  s_slice;                 /* pieces of this call that are over */
static u32      s_look_ms;
static bool     s_seek;                  /* looking for the node chosen, before calling it */
static u32      s_read_ms;               /* when its node list was read to the end; 0: never */
/* sending */
static TextEntry_t s_te;
static u32      s_to_num, s_sent_ms, s_id;       /* s_id: the message that is being written to the node */
static uint8_t  s_to_ch, s_waits, s_chans;
static bool     s_tapping;
static u32      s_boot_ms;               /* START WITH RADIO was changed */
static u32      s_note_ms;               /* "4 WAIT ALREADY" since */
static u32      s_heap;                  /* the largest free piece of the Bluetooth heap */
/* pairing */
static uint8_t  s_smp, s_preq[7], s_pres[7], s_tk[16], s_mrand[16], s_sconf[16], s_smp_err;

/* the time and the place, as app/fix.h has them (copied: older systems don't have the file) */
#ifndef FIX_FEATURE_REV
#define FIX_FEATURE_REV 1u
enum { FIX_TIME = 1, FIX_PLACE = 2, FIX_ZONE = 4 };
typedef struct { u32 have, utc; uint16_t ms; int16_t zone; int32_t lat, lon; int16_t alt; uint8_t us_dst, spare; u32 place_utc; } Fix_t;
typedef struct { uint16_t size, rev; bool (*get)(Fix_t *f); void (*set)(const Fix_t *f); } FixFeature_t;
#endif
#ifndef SYS_FEATURE_FIX
#define SYS_FEATURE_FIX 54554u
#endif
static Fix_t    s_fix;                   /* s_fix.utc was right at s_fix_at */
static u32      s_fix_at, s_time_id, s_time_ms;
static uint8_t  s_time_n;                /* how often it has been asked what time it has */
static uint8_t  s_batt, s_gps;           /* percent, over 100 on outside power, 255 not known; GpsMode + 1: 1 off, 2 on, 3 none in it, 0 not known */
static uint16_t s_volt;                  /* 1/100 V, 0 not known */
static bool     s_fixed, s_again;        /* its place is one set by hand; its settings are to be read again */
static Trace_t  s_trace;
static u32      s_trace_ms;              /* when the last one was given to the node */
static bool     s_keys;                  /* our node has a key, and is not in ham mode, where nothing is encrypted */
static u32      s_fav, s_air;            /* the node ours is still to be told about, a favorite or not any more; packets heard over the air */
static uint8_t  s_rough;                 /* its place is a rounded one: to this many bits */
static const uint8_t SERVICE[16] = { 0xfd,0xea,0x73,0xe2,0xca,0x5d,0xa8,0x9f,0x1f,0x46,0xa8,0x15,0x18,0xb2,0xa1,0x6b };
static const uint8_t U_FROM[16]  = { 0x02,0x00,0x12,0xac,0x42,0x02,0x78,0xb8,0xed,0x11,0x93,0x49,0x9e,0xe6,0x55,0x2c };
static const uint8_t U_TO[16]    = { 0xe7,0x01,0x44,0x12,0x66,0x78,0xdd,0xa1,0xad,0x4d,0x9e,0x12,0xd2,0x76,0x5c,0xf7 };
static const uint8_t U_NUM[16]   = { 0x53,0x44,0xe3,0x47,0x75,0xaa,0x70,0xa6,0x66,0x4f,0x00,0xa8,0x8c,0xa1,0x9d,0xed };

static bool same(const uint8_t *a, const uint8_t *b, unsigned n)
{
	while (n--)
		if (*a++ != *b++)
			return false;
	return true;
}
static unsigned len_of(const char *s) { unsigned n = 0; while (s[n]) n++; return n; }
static void move(uint8_t *to, const uint8_t *from, unsigned n)      /* they may overlap */
{
	if (to < from)
		while (n--)
			*to++ = *from++;
	else
		while (n--)
			to[n] = from[n];
}

/* ------------------------------------------------------------------ AES-128 and the pairing functions c1 and s1 (little-endian values) */
static uint8_t xt(uint8_t x) { return (uint8_t)(x << 1 ^ (x & 0x80 ? 0x1B : 0)); }
static uint8_t sbox(uint8_t x)           /* the inverse in GF(2^8), then the affine step: a few hundred steps, only while pairing */
{
	uint8_t r = 1, b = x, e = 254;

	for (; e; e >>= 1) {
		uint8_t p = 0, q = b, m = b;
		if (e & 1) {
			for (uint8_t t = r, k = b; k; k >>= 1, t = xt(t))
				if (k & 1)
					p ^= t;
			r = p;
		}
		for (p = 0; m; m >>= 1, q = xt(q))
			if (m & 1)
				p ^= q;
		b = p;
	}
	return (uint8_t)(r ^ (r << 1 | r >> 7) ^ (r << 2 | r >> 6) ^ (r << 3 | r >> 5) ^ (r << 4 | r >> 4) ^ 0x63);
}
/* e(k, p): AES works most significant byte first, the values here are the other way round */
static void e_le(const uint8_t key[16], const uint8_t in[16], uint8_t out[16])
{
	uint8_t s[16], t[16], k[16], rc = 1;

	for (int i = 0; i < 16; i++) {
		k[i] = key[15 - i];
		s[i] = (uint8_t)(in[15 - i] ^ k[i]);
	}
	for (int round = 1; round <= 10; round++) {
		for (int c = 0; c < 4; c++)
			for (int r = 0; r < 4; r++)
				t[4 * c + r] = sbox(s[4 * ((c + r) & 3) + r]);
		if (round < 10)
			for (int c = 0; c < 4; c++) {
				uint8_t *p = t + 4 * c, a = p[0], all = (uint8_t)(p[0] ^ p[1] ^ p[2] ^ p[3]);
				p[0] ^= (uint8_t)(all ^ xt((uint8_t)(p[0] ^ p[1])));
				p[1] ^= (uint8_t)(all ^ xt((uint8_t)(p[1] ^ p[2])));
				p[2] ^= (uint8_t)(all ^ xt((uint8_t)(p[2] ^ p[3])));
				p[3] ^= (uint8_t)(all ^ xt((uint8_t)(p[3] ^ a)));
			}
		k[0] ^= (uint8_t)(sbox(k[13]) ^ rc);
		k[1] ^= sbox(k[14]);
		k[2] ^= sbox(k[15]);
		k[3] ^= sbox(k[12]);
		for (int i = 4; i < 16; i++)
			k[i] ^= k[i - 4];
		rc = xt(rc);
		for (int i = 0; i < 16; i++)
			s[i] = (uint8_t)(t[i] ^ k[i]);
	}
	for (int i = 0; i < 16; i++)
		out[i] = s[15 - i];
}
static void c1(const uint8_t rnd[16], uint8_t out[16])   /* we are the initiator, from a public address */
{
	uint8_t p[16];

	p[0] = 0;
	p[1] = s_keep.type;
	memcpy(p + 2, s_preq, 7);
	memcpy(p + 9, s_pres, 7);
	for (int i = 0; i < 16; i++)
		p[i] ^= rnd[i];
	e_le(s_tk, p, out);
	memset(p, 0, 16);
	memcpy(p, s_keep.addr, 6);
	memcpy(p + 6, s_own, 6);
	for (int i = 0; i < 16; i++)
		p[i] ^= out[i];
	e_le(s_tk, p, out);
}

/* ------------------------------------------------------------------ from the controller: only kept, in its call */
static void put(uint8_t kind, const uint8_t *handle, const uint8_t *p, unsigned n)
{
	Work_t *w = W;
	uint16_t at = w->ring_w;
	uint8_t h[4] = { (uint8_t)n, kind, handle[0], (uint8_t)(handle[1] & 0x0Fu) };

	if ((uint16_t)(at - w->ring_r) + n + 4u + (kind <= K_FIRST ? 64u : 0u) > RING) {
		w->lost = true;
		return;
	}
	for (unsigned i = 0; i < n + 4u; i++)
		w->ring[at++ & (RING - 1u)] = i < 4 ? h[i] : p[i - 4];
	w->ring_w = at;
}
static bool acl(const uint8_t *p, uint16_t size)
{
	unsigned n = size < 4 ? 0 : (unsigned)(p[2] | p[3] << 8);

	if (n && n + 4u <= size && n < 256)
		put((p[1] & 0x30u) != 0x10u ? K_FIRST : K_MORE, p, p + 4, n);
	return true;
}
static bool evt(const uint8_t *p, uint16_t n)
{
	if (p[0] == 0x13) {                      /* packets that are gone */
		for (int i = 0; i < p[2] && 7 + 4 * i <= n; i++) {
			const uint8_t *e = p + 3 + 4 * i;
			if (s_up && s_handle == (e[0] | (e[1] & 15) << 8))
				s_gone = (uint8_t)(s_gone + e[2]);
		}
	} else if (p[0] == 0x05 && n >= 6)
		put(K_DOWN, p + 3, p + 5, 1);
	else if (p[0] == 0x3E && n >= 14 && p[2] == 1)
		put(K_UP, p + 4, p + 3, 1);          /* its status */
	else if (p[0] == 0x08 && n >= 6)
		put(K_ENC, p + 3, (const uint8_t[2]){ p[2], p[5] }, 2);
	else if (p[0] == 0x0E && n >= 12 && p[3] == 0x09 && p[4] == 0x10) {   /* our address (BT_HciSend 0x1009) */
		for (int i = 0; i < 6; i++)
			s_own[i] = p[6 + i];
		s_own_ok = true;
	} else
		return false;
	return true;
}

/* ------------------------------------------------------------------ to the node */
static uint8_t *frame(uint8_t cid, unsigned n)
{
	uint8_t *f;

	if (s_tx_at == s_tx_n)
		s_tx_at = s_tx_n = 0;
	if (s_tx_n + n + 4u > TXQ) {
		s_bad++;
		return 0;
	}
	f = W->txq + s_tx_n;
	f[0] = (uint8_t)n;
	f[1] = 0;
	f[2] = cid;
	f[3] = 0;
	s_tx_n = (uint16_t)(s_tx_n + n + 4u);
	return f + 4;
}
static void send(uint8_t cid, const uint8_t *p, unsigned n)
{
	uint8_t *f = frame(cid, n);

	if (f)
		memcpy(f, p, n);
}
static void pump(void)
{
	static uint8_t b[31];

	while (s_up && s_tx_at < s_tx_n) {
		const uint8_t *f = W->txq + s_tx_at;
		bool first = !s_tx_left;
		uint16_t left = first ? (uint16_t)(4 + f[0]) : s_tx_left, n = left > 27 ? 27 : left;
		if ((uint8_t)(s_sent - s_gone) >= 4) {
			if (gAppsUptimeMs - s_tx_ms > 1000u)
				s_sent--;                    /* its word never came: don't wait for ever */
			return;
		}
		b[0] = (uint8_t)s_handle;
		b[1] = (uint8_t)(s_handle >> 8 | (first ? 0 : 0x10));
		b[2] = (uint8_t)n;
		b[3] = 0;
		memcpy(b + 4, f, n);
		s_sent++;
		s_tx_ms = gAppsUptimeMs;
		le_hci_send_acl_packet(b, (uint16_t)(n + 4));
		s_tx_at = (uint16_t)(s_tx_at + n);
		s_tx_left = (uint16_t)(left - n);
	}
}

static void phase(uint8_t p)
{
	s_phase = p;
	s_dirty = true;
}
/* the link goes. note: why; stop: not again until a key says so */
static void drop(const char *note, bool stop)
{
	if (s_up)
		ll_hci_disconnect(s_handle, 0x13);
	if (s_phase >= P_FIND && s_phase <= P_READY) {
		s_ends[2] = s_ends[1];
		s_ends[1] = s_ends[0];
		s_ends[0] = s_reason;
		s_ends_at[2] = s_ends_at[1];
		s_ends_at[1] = s_ends_at[0];
		s_ends_at[0] = 0;
		s_ends_n = s_ends_n < 3 ? s_ends_n + 1u : 3;
	}
	if (s_phase == P_READY) {
		u32 ms = gAppsUptimeMs - s_ready_ms;
		s_out_ms = gAppsUptimeMs | 1u;
		s_linked += ms;
		s_longest = ms > s_longest ? ms : s_longest;
		s_drops++;
	}
	s_note = note;
	s_ask = A_NONE;                          /* a message half given waits on, with the same number: nobody shows it twice */
	s_retry = gAppsUptimeMs + (s_tries < 20u ? 1000u : 15000u);     /* long out of reach: less often */
	phase(stop ? P_STOP : P_WAIT);
}
static void ask(uint8_t what, const uint8_t *p, unsigned n)
{
	s_ask = what;
	s_ask_ms = gAppsUptimeMs;
	send(4, p, n);
}
static void ask_chars(uint16_t a)
{
	ask(A_CHARS, (const uint8_t[7]){ 0x08, (uint8_t)a, (uint8_t)(a >> 8), (uint8_t)s_last, (uint8_t)(s_last >> 8), 0x03, 0x28 }, 7);
}
static uint16_t s_cccd;
static void ask_cccd(uint16_t a)
{
	ask(A_CCCD, (const uint8_t[5]){ 0x04, (uint8_t)a, (uint8_t)(a >> 8), (uint8_t)s_last, (uint8_t)(s_last >> 8) }, 5);
}
static void ask_on(void)                 /* to be told by fromnum: the first thing that needs the pairing */
{
	s_ask = A_NONE;
	if (s_smp && !s_enc)                     /* pairing already: encrypted() goes on from here */
		return;
	ask(A_ON, (const uint8_t[5]){ 0x12, (uint8_t)s_cccd, (uint8_t)(s_cccd >> 8), 1, 0 }, 5);
}
static void ask_want(void)               /* ToRadio { want_config_id }: everything it knows, then a FromRadio with this number */
{
	uint8_t b[3 + 6] = { 0x12, (uint8_t)s_to, (uint8_t)(s_to >> 8), 0x18 };
	unsigned n = 4;
	u32 v;

	/* 69420 (PhoneAPI's SPECIAL_NONCE_ONLY_CONFIG): without the node list, which is here from not long ago */
	s_nonce = s_again || (s_read_ms && gAppsUptimeMs - s_read_ms < 1800000u) ? 69420u : 100000u + (u32)Random(900000);
	s_again = false;
	for (v = s_nonce; v > 127u; v >>= 7)
		b[n++] = (uint8_t)(v | 0x80u);
	b[n++] = (uint8_t)v;
	ask(A_WANT, b, n);
}
static uint8_t *put32(uint8_t *o, uint8_t tag, u32 v)
{
	*o++ = tag;
	for (int i = 0; i < 4; i++)
		*o++ = (uint8_t)(v >> 8 * i);
	return o;
}
/* a packet to the node itself: { to, decoded { TELEMETRY_APP, Telemetry { local_stats {} }, want_response }, id }. It answers with
 * its time in it; none of it goes on the air */
static void ask_time(void)
{
	uint8_t b[5 + 20] = { 0x12, (uint8_t)s_to, (uint8_t)(s_to >> 8), 0x0A, 20 };
	uint8_t *o = put32(b + 5, 0x15, s_me);

	memcpy(o, (const uint8_t[10]){ 0x22, 8, 0x08, 67, 0x12, 2, 0x32, 0, 0x18, 1 }, 10);
	s_time_id = ((u32)Random(65536) << 16 | (u32)Random(65536)) | 1u;
	put32(o + 10, 0x35, s_time_id);
	s_time_n++;
	s_time_ms = gAppsUptimeMs;
	ask(A_TIME, b, sizeof b);
}
/* another one, as a phone app does it: { to, decoded { ADMIN_APP, AdminMessage { set_favorite_node or remove_favorite_node } }, id } */
static void ask_fav(bool on)
{
	uint8_t b[5 + 23] = { 0x12, (uint8_t)s_to, (uint8_t)(s_to >> 8), 0x0A, 23 };
	uint8_t *o = put32(b + 5, 0x15, s_me);

	memcpy(o, (const uint8_t[8]){ 0x22, 11, 0x08, 6, 0x12, 7, on ? 0xB8 : 0xC0, 2 }, 8);
	o += 8;
	for (int i = 0; i < 5; i++)
		*o++ = (uint8_t)((s_fav >> 7 * i & 0x7Fu) | (i < 4 ? 0x80u : 0));
	put32(o, 0x35, ((u32)Random(65536) << 16 | (u32)Random(65536)) | 1u);
	ask(A_FAV, b, sizeof b);
}
static Node_t *node_of(u32 num);
static Msg_t *first_waiting(void);
static void became(u32 id, uint8_t st);
/* ToRadio { packet { to, channel, decoded { TEXT_MESSAGE_APP, text }, id, want_ack } }. The node adds the rest: itself as the sender, the
 * hops, and the key (a node's own for a message to one node, if it knows it). No channel is named for one to one node: it takes the one
 * it knows it from. */
/* RouteDiscovery, empty, for an answer. Its firmware takes one every 30 s, and gives it the hops of its settings as it wants an ack */
#define TRACE_EVERY 31000u
#define TRACE_LONG  60000u               /* then nobody will answer any more */
static void ask_trace(void)
{
	uint8_t b[5 + 20] = { 0x12, (uint8_t)s_to, (uint8_t)(s_to >> 8), 0x0A, 20 };
	uint8_t *o = put32(b + 5, 0x15, s_trace.to);

	memcpy(o, (const uint8_t[8]){ 0x22, 6, 0x08, 70, 0x12, 0, 0x18, 1 }, 8);
	o = put32(o + 8, 0x35, s_trace.id);
	*o++ = 0x50;
	*o++ = 1;
	s_trace.ms = gAppsUptimeMs;
	s_trace_ms = gAppsUptimeMs | 1u;
	s_trace.st = S_GIVEN;
	ask(A_TRACE, b, sizeof b);
}
static void ask_send(Msg_t *m)
{
	uint8_t b[3 + AROUND + TEXT], *o = b + 9;
	unsigned n = m->n;

	s_id = m->id;
	if (n + AROUND > s_mtu) {
		became(s_id, S_FAILED);
		return;
	}
	o = put32(o, 0x15, m->from);
	if (m->from == TO_ALL && m->ch) {
		*o++ = 0x18;
		*o++ = m->ch;
	}
	*o++ = 0x22;
	if (n + 4u + (n > 127u) > 127u)
		*o++ = (uint8_t)((n + 4u + (n > 127u)) | 0x80u), *o++ = (uint8_t)((n + 4u + (n > 127u)) >> 7);
	else
		*o++ = (uint8_t)(n + 4u);
	*o++ = 0x08;
	*o++ = 1;
	*o++ = 0x12;
	if (n > 127u)
		*o++ = (uint8_t)(n | 0x80u), *o++ = (uint8_t)(n >> 7);
	else
		*o++ = (uint8_t)n;
	memcpy(o, m->text, n);
	o = put32(o + n, 0x35, m->id);
	*o++ = 0x50;
	*o++ = 1;
	if (m->direct && s_keys && node_of(m->from) && node_of(m->from)->key) {      /* its key or not at all: never only the channel's instead */
		m->key = 1;
		*o++ = 0x88;
		*o++ = 1;
		*o++ = 1;
	} else
		m->key = 0;
	n = (unsigned)(o - (b + 9));             /* and what goes before it, now that its length is known */
	o = b + (n > 127u ? 3 : 4);
	o[0] = 0x12;
	o[1] = (uint8_t)s_to;
	o[2] = (uint8_t)(s_to >> 8);
	o[3] = 0x0A;
	o[4] = (uint8_t)(n > 127u ? n | 0x80u : n);
	if (n > 127u)
		o[5] = (uint8_t)(n >> 7);
	s_sent_ms = gAppsUptimeMs;
	ask(A_SEND, o, (unsigned)(b + 9 - o) + n);
}
/* what is to be written, if anything, now that no question is open */
static bool write_next(void)
{
	if (s_phase != P_READY || !s_up || !s_done)
		return false;
	if (s_again) {
		s_done = false;
		ask_want();
	} else if (s_me && s_waits && gAppsUptimeMs - s_sent_ms > 2300u && first_waiting())     /* it takes one text every 2 s */
		ask_send(first_waiting());
	else if (s_me && s_fav)
		ask_fav(node_of(s_fav) && node_of(s_fav)->fav);
	else if (s_me && s_trace.id && s_trace.st == S_WAIT)
		ask_trace();
	else if (s_me && s_time_n < 3u && (!s_time_n || !s_exact) && gAppsUptimeMs - s_time_ms > 11000u)      /* it answers one of these every 10 s */
		ask_time();
	return s_ask != A_NONE;
}
static void ask_read(void)
{
	s_val_n = 0;
	s_more = false;
	s_reads++;
	s_poll = gAppsUptimeMs + 10000u;
	ask(A_READ, (const uint8_t[3]){ 0x0A, (uint8_t)s_from, (uint8_t)(s_from >> 8) }, 3);
}

/* ------------------------------------------------------------------ pairing, the initiator's side */
static void pair(void)
{
	if (s_smp)
		return;
	if (!s_ks8) {
		drop("PIN REQUIRES KS8", true);
		return;
	}
	memset(s_tk, 0, 16);
	/* we have a keyboard only, want protection by passkey, keep no keys, give none: legacy pairing */
	memcpy(s_preq, (const uint8_t[7]){ 1, 2, 0, 0x04, 16, 0, 0 }, 7);
	send(6, s_preq, 7);
	s_smp = 1;
	s_since = gAppsUptimeMs;
	phase(P_PAIR);
}
static void smp_fail(uint8_t why, const char *note)
{
	s_smp_err = why;
	send(6, (const uint8_t[2]){ 5, why }, 2);
	pump();
	drop(note, true);
}
static void smp(const uint8_t *p, unsigned n)
{
	uint8_t o[17];

	if (p[0] == 0x0B) {                      /* it asks for it */
		pair();
	} else if (p[0] == 5) {
		if (!s_smp)
			return;
		s_smp_err = n > 1 ? p[1] : 8;
		drop(s_smp_err == 4 || s_smp_err == 1 ? "CHECK PIN (* TO EDIT)" : "PAIRING REJECTED", true);
	} else if (p[0] == 2 && s_smp == 1 && n == 7) {
		memcpy(s_pres, p, 7);
		if (p[4] != 16) {
			smp_fail(6, "KEY TOO SHORT");
			return;
		}
		if (p[1] == 3) {                     /* neither display nor keys: no PIN can be meant */
			smp_fail(3, "CHECK NODE PIN MODE");
			return;
		}
		s_tk[0] = (uint8_t)s_keep.pin;
		s_tk[1] = (uint8_t)(s_keep.pin >> 8);
		s_tk[2] = (uint8_t)(s_keep.pin >> 16);
		for (int i = 0; i < 16; i++)
			s_mrand[i] = (uint8_t)Random(256);
		o[0] = 3;
		c1(s_mrand, o + 1);
		send(6, o, 17);
		s_smp = 2;
	} else if (p[0] == 3 && s_smp == 2 && n == 17) {
		memcpy(s_sconf, p + 1, 16);
		o[0] = 4;
		memcpy(o + 1, s_mrand, 16);
		send(6, o, 17);
		s_smp = 3;
	} else if (p[0] == 4 && s_smp == 3 && n == 17) {
		uint8_t c[3 + 28] = { 0x19, 0x20, 28, (uint8_t)s_handle, (uint8_t)(s_handle >> 8) };
		c1(p + 1, o);
		if (!same(o, s_sconf, 16)) {
			smp_fail(4, "CHECK PIN (* TO EDIT)");
			return;
		}
		for (int i = 0; i < 8; i++) {        /* s1: its random number's low half above ours */
			o[i] = s_mrand[i];
			o[8 + i] = p[1 + i];
		}
		e_le(s_tk, o, c + 15);               /* Rand and EDIV stay 0: the short-term key */
		s_smp = 4;
		if (BT_HciSend(1, c, sizeof c) != 0)
			drop("PIN REQUIRES KS8", true);
	}
}
static void encrypted(uint8_t status, uint8_t on)
{
	if (s_smp != 4)
		return;
	if (status || !on) {
		s_smp_err = status;
		drop("ENCRYPTION FAILED", true);
		return;
	}
	s_enc = true;
	s_smp = 5;
	phase(P_FIND);
	if (s_ask != A_NONE)                     /* the questions about what it has are still going, and get there */
		return;
	if (s_cccd)
		ask_on();
	else
		ask(A_MTU, (const uint8_t[3]){ 2, MTU, 0 }, 3);
}

/* ------------------------------------------------------------------ protobuf, as far as it is used */
typedef struct { const uint8_t *p, *end; uint8_t field, wire; u32 v; const uint8_t *b; unsigned n; } Pb_t;

static bool varint(Pb_t *r, u32 *v)
{
	u32 x = 0;

	for (unsigned s = 0; r->p < r->end && s < 70; s += 7) {
		uint8_t c = *r->p++;
		if (s < 32)
			x |= (u32)(c & 0x7Fu) << s;
		if (!(c & 0x80u)) {
			*v = x;
			return true;
		}
	}
	return false;
}
static bool next(Pb_t *r)                /* the next field: v a number, b and n bytes */
{
	u32 t;

	r->v = 0;
	r->n = 0;
	if (r->p >= r->end || !varint(r, &t))
		return false;
	r->field = t >> 3 > 255u ? 255u : (uint8_t)(t >> 3);
	r->wire = t & 7u;
	if (r->wire == 0)
		return varint(r, &r->v);
	if (r->wire == 2) {
		if (!varint(r, &t) || t > (u32)(r->end - r->p))
			return false;
		r->b = r->p;
		r->n = t;
		r->p += t;
		return true;
	}
	if (r->wire == 5 && r->end - r->p >= 4) {
		r->v = (u32)r->p[0] | (u32)r->p[1] << 8 | (u32)r->p[2] << 16 | (u32)r->p[3] << 24;
		r->p += 4;
		return true;
	}
	if (r->wire == 1 && r->end - r->p >= 8) {
		r->p += 8;
		return true;
	}
	return false;
}
static Pb_t in(const uint8_t *p, unsigned n) { return (Pb_t){ .p = p, .end = p + n }; }
/* a text into max characters and a 0, not ending inside of a UTF-8 letter; line ends become spaces */
static void text_of(char *to, const uint8_t *p, unsigned n, unsigned max)
{
	unsigned k = n < max ? n : max;

	if (n > max)
		while (k && (p[k] & 0xC0u) == 0x80u)
			k--;
	for (unsigned i = 0; i < k; i++)
		to[i] = p[i] < 32 ? ' ' : (char)p[i];
	to[k] = 0;
}

static u32 utc_now(void) { return s_fix.utc + (s_fix.ms + (gAppsUptimeMs - s_fix_at)) / 1000u; }
static const FixFeature_t *fix_of(void)
{
	const FixFeature_t *f = (const FixFeature_t *)SYS_Feature(SYS_FEATURE_FIX, FIX_FEATURE_REV);
	return f && f->size >= sizeof *f ? f : 0;
}
static void tell(u32 what)               /* the system, for the other apps */
{
	const FixFeature_t *f = fix_of();
	Fix_t t = s_fix;

	s_fix.have |= what;
	s_dirty = true;
	t.have = what;
	if (f)
		f->set(&t);
}
/* A time the node named. exact: its answer to us, just now. Else when it heard something, which may have waited in it: now is not
 * before that, so the latest of them is taken, until there is an answer. */
static void time_is(u32 t, bool exact)
{
	if (t < 1735689600u || t > 4102444800u || (!exact && (s_exact || (s_fix.have & FIX_TIME && t <= utc_now()))))   /* 2025 to 2100 */
		return;
	s_exact = s_exact || exact;
	s_fix.utc = t;
	s_fix.ms = exact ? 500 : 0;              /* it names whole seconds: the middle of one is never far off */
	s_fix_at = gAppsUptimeMs;
	tell(FIX_TIME);
}
static void place_is(const uint8_t *p, unsigned n)   /* a Position of our node */
{
	Pb_t r = in(p, n);
	int32_t lat = 0, lon = 0, alt = 0;
	u32 when = 0, bits = 0;

	while (next(&r)) {
		if (r.field == 1)
			lat = (int32_t)r.v;
		else if (r.field == 2)
			lon = (int32_t)r.v;
		else if (r.field == 3)
			alt = (int32_t)r.v;
		else if (r.field == 4)
			when = r.v;
		else if (r.field == 23)
			bits = r.v;
	}
	time_is(when, false);
	bits = bits < 32u ? bits : 0;               /* rounded for a channel: not over a better one */
	if ((!lat && !lon) || lat > 900000000 || lat < -900000000 || lon > 1800000000 || lon < -1800000000 || (bits && s_fix.have & FIX_PLACE && !s_rough))
		return;
	s_rough = (uint8_t)bits;
	s_fix.lat = lat;
	s_fix.lon = lon;
	s_fix.alt = (int16_t)(alt > 32767 || alt < -32768 ? 0 : alt);
	s_fix.place_utc = when;
	tell(FIX_PLACE);
}
static void battery_is(const uint8_t *p, unsigned n)     /* DeviceMetrics: battery_level = 1, voltage = 2 */
{
	Pb_t r = in(p, n);

	while (next(&r))
		if (r.field == 1 && r.wire == 0)
			s_batt = r.v > 101u ? 101 : (uint8_t)r.v;
		else if (r.field == 2 && r.wire == 5) {
			union { u32 u; float f; } x = { r.v };
			s_volt = x.f > 0 && x.f < 100 ? (uint16_t)(x.f * 100 + 0.5f) : 0;
		}
	s_dirty = true;
}
/* "EST5EDT,M3.2.0,M11.1.0": hours behind UTC, then a name for the summer time, if there is one. Only the US rule is known here. */
static void zone_is(const uint8_t *p, unsigned n)
{
	unsigned i = 0;
	int h = 0, m = 0, sign = -1;
	bool dst;

	if (n && p[0] == '<') {
		while (i < n && p[i] != '>')
			i++;
		i++;
	} else
		while (i < n && p[i] >= 'A')
			i++;
	if (i < n && (p[i] == '-' || p[i] == '+'))
		sign = p[i++] == '-' ? 1 : -1;
	if (i >= n || p[i] < '0' || p[i] > '9')
		return;
	while (i < n && p[i] >= '0' && p[i] <= '9' && h < 24)
		h = h * 10 + p[i++] - '0';
	if (i < n && p[i] == ':')
		for (i++; i < n && p[i] >= '0' && p[i] <= '9' && m < 60; i++)
			m = m * 10 + p[i] - '0';
	dst = i < n && p[i] != ',';
	if (h > 14 || m > 59 || (dst && (sign > 0 || h < 4 || h > 9)))
		return;
	s_fix.zone = (int16_t)(sign * (h * 60 + m));
	s_fix.us_dst = dst;
	tell(FIX_ZONE);
}
/* ------------------------------------------------------------------ the store */
#define BYTES ((uint8_t *)W->store)
static unsigned node_len(const Node_t *e) { return UP4(NODE_HEAD + e->short_n + e->name_n); }
static unsigned msg_len(const Msg_t *m) { return MSG_SIZE(m->n); }
static Node_t *node_first(void) { return (Node_t *)(void *)BYTES; }
static Node_t *node_next(Node_t *e) { return (Node_t *)(void *)((uint8_t *)e + node_len(e)); }
static Msg_t *msg_first(void) { return (Msg_t *)(void *)(BYTES + s_high); }     /* the newest */
static Msg_t *msg_next(Msg_t *m) { return (Msg_t *)(void *)((uint8_t *)m + msg_len(m)); }
static Msg_t *msg_at(unsigned i)
{
	Msg_t *m = msg_first();

	while (i--)
		m = msg_next(m);
	return m;
}
static void store_clear(void)
{
	s_nodes = s_msgs = 0;
	s_low = 0;
	s_high = STORE;
}
static bool alike(const Msg_t *a, const Msg_t *b) { return a->direct ? b->direct && a->from == b->from : !b->direct && a->ch == b->ch; }
static bool waits(const Msg_t *m) { return m->mine && m->st == S_WAIT; }
static void msg_out(Msg_t *m)            /* the newer ones move up over it */
{
	unsigned n = msg_len(m);

	move(BYTES + s_high + n, BYTES + s_high, (unsigned)((uint8_t *)m - BYTES) - s_high);
	s_high = (uint16_t)(s_high + n);
	s_msgs--;
}
/* The oldest message of the longest conversation (a channel, or one node and us) goes first, so a busy channel doesn't push out the others */
static void make_room(unsigned n)
{
	while (s_msgs && (unsigned)(s_high - s_low) < n) {
		Msg_t *m = msg_first(), *out = m;
		unsigned most = 0;
		for (unsigned i = 0; i < s_msgs; i++, m = msg_next(m)) {
			unsigned k = 0;
			const Msg_t *o = msg_first();
			for (unsigned j = 0; j < s_msgs && !waits(m); j++, o = msg_next((Msg_t *)o))      /* one that waits: only if all do */
				k += alike(m, o) ? msg_len(o) : 0;
			if (k >= most) {
				most = k;
				out = m;
			}
		}
		msg_out(out);
	}
}
static Node_t *node_of(u32 num)
{
	Node_t *e = node_first();

	for (unsigned i = 0; i < s_nodes; i++, e = node_next(e))
		if (e->num == num)
			return e;
	return 0;
}
static void node_out(Node_t *e)
{
	unsigned n = node_len(e), at = (unsigned)((uint8_t *)e - BYTES);

	move(BYTES + at, BYTES + at + n, s_low - at - n);
	s_low = (uint16_t)(s_low - n);
	s_nodes--;
}
/* A User: who a node is. A node with new names goes out and in again at the end, with what is known of it. No Node_t pointer lives over this */
static void user(u32 num, u32 heard, bool fav, const uint8_t *p, unsigned n)
{
	Pb_t r = in(p, n);
	union { Node_t e; char room[UP4(NODE_HEAD + 4 + NAME)]; } t;
	Node_t *e = node_of(num);
	char a[5] = "", b[NAME + 1] = "";
	bool key = false, ham = false;

	if (!num)
		return;
	if (e) {
		memcpy(a, e->text, e->short_n);
		memcpy(b, e->text + e->short_n, e->name_n);
	}
	while (next(&r)) {
		if (r.field == 2 && r.wire == 2)
			text_of(b, r.b, r.n, NAME);
		else if (r.field == 3 && r.wire == 2)
			text_of(a, r.b, r.n, 4);
		else if (r.field == 6)
			ham = r.v != 0;
		else if (r.field == 8 && r.wire == 2)
			key = r.n == 32;
	}
	unsigned an = len_of(a), bn = len_of(b);
	if (num == s_me)
		s_keys = key && !ham;
	if (e) {
		e->key = key;
		if (an == e->short_n && bn == e->name_n) {       /* as long as before: in its place */
			memcpy(e->text, a, an);
			memcpy(e->text + an, b, bn);
			s_dirty = true;
			return;
		}
		memcpy(&t.e, e, NODE_HEAD);
		node_out(e);
	} else {
		if (s_nodes == NODES) {              /* full: over the one heard longest ago, but not us, nor a favorite */
			Node_t *out = 0;
			e = node_first();
			for (unsigned i = 0; i < s_nodes; i++, e = node_next(e))
				if (e->num != s_me && !e->fav && (!out || e->heard < out->heard))
					out = e;
			if (!out || (heard < out->heard && !fav))
				return;
			node_out(out);
		}
		memset(&t, 0, sizeof t);
		t.e.num = num;
		t.e.heard = heard;
		t.e.snr = -128;
		t.e.hops = t.e.batt = 255;
	}
	t.e.key = key;
	t.e.short_n = an & 15u;
	t.e.name_n = (uint8_t)bn;
	memcpy(t.room + NODE_HEAD, a, an);
	memcpy(t.room + NODE_HEAD + an, b, bn);
	n = node_len(&t.e);
	make_room(n);
	memcpy(BYTES + s_low, &t, n);
	s_low = (uint16_t)(s_low + n);
	s_nodes++;
	s_dirty = true;
}
static int8_t quarters(u32 v)            /* a float in dB. 0 is left out by the sender, as not known is */
{
	union { u32 u; float f; } x = { v };

	return !(x.f > -31.0f && x.f < 31.0f) || x.f == 0 ? -128 : (int8_t)(x.f * 4 + (x.f < 0 ? -0.5f : 0.5f));
}
static void its_place(Node_t *e, const uint8_t *p, unsigned n)      /* a Position of another node */
{
	Pb_t r = in(p, n);
	int32_t lat = 0, lon = 0;
	u32 at = 0, bits = 32;

	while (next(&r)) {
		if (r.field == 1)
			lat = (int32_t)r.v;
		else if (r.field == 2)
			lon = (int32_t)r.v;
		else if (r.field == 4)
			at = r.v;
		else if (r.field == 23 && r.v && r.v < 32u)
			bits = r.v;
	}
	if ((!lat && !lon) || lat > 900000000 || lat < -900000000 || lon > 1800000000 || lon < -1800000000)
		return;
	e->lat = lat;
	e->lon = lon;
	e->at = at;
	e->bits = bits;
	s_dirty = true;
}
static void its_battery(Node_t *e, const uint8_t *p, unsigned n)    /* DeviceMetrics of another node */
{
	Pb_t r = in(p, n);

	while (next(&r))
		if (r.field == 1 && r.wire == 0)
			e->batt = r.v > 101u ? 101 : (uint8_t)r.v;
	s_dirty = true;
}
static Msg_t *add(u32 from, uint8_t ch, u32 id, const char *t, unsigned n)
{
	Msg_t *m;

	if (s_msgs == MSGS)
		msg_out(msg_at(MSGS - 1u));
	make_room(MSG_SIZE(n));
	s_high = (uint16_t)(s_high - MSG_SIZE(n));
	m = msg_first();
	memset(m, 0, MSG_HEAD);
	m->from = from;
	m->ms = gAppsUptimeMs;
	m->id = id;
	m->ch = ch;
	m->n = (uint8_t)n;
	memcpy(m->text, t, n);
	m->text[n] = 0;
	s_msgs++;
	s_scroll = 0;
	s_dirty = true;
	return m;
}
/* a text of ours: 0, or its number. It goes when nothing else is asked of the node (write_next), or once there is a link */
static u32 say(u32 to, uint8_t ch, const char *t, unsigned n)
{
	u32 id = ((u32)Random(65536) << 16 | (u32)Random(65536)) | 1u;
	Msg_t *m;

	if (!n || n > TEXT || s_waits >= WAITING || !to || (to == TO_ALL && ch > 7u) || to == s_me)
		return 0;
	m = add(to, to == TO_ALL ? ch : 0, id, t, n);
	m->direct = to != TO_ALL;
	m->mine = m->seen = 1;
	s_waits++;
	return id;
}
static void became(u32 id, uint8_t st)   /* one of ours: only onwards, and what was delivered stays so */
{
	Msg_t *m = msg_first();

	for (unsigned i = 0; id && i < s_msgs; i++, m = msg_next(m))
		if (m->mine && m->id == id && (st >= S_FAILED ? m->st != S_THERE : st > m->st)) {
			m->st = st;
			s_dirty = true;
		}
	if (id == gMeshDoor.id && (st >= S_FAILED ? gMeshDoor.st != S_THERE : st > gMeshDoor.st))
		gMeshDoor.st = st;
}
static Msg_t *first_waiting(void)        /* the oldest */
{
	Msg_t *m = msg_first(), *w = 0;

	for (unsigned i = 0; i < s_msgs; i++, m = msg_next(m))
		w = waits(m) ? m : w;
	return w;
}
static void connect(bool seek);
static u32 wanted(const Ask_t *a)        /* by the app that is open beside this one: 1 done */
{
	Node_t *e = node_of(a->to);

	if (a->ch == OP_FAV || a->ch == OP_NO_FAV) {
		if (s_fav || !e || s_phase != P_READY)       /* not before the last one is told */
			return 0;
		s_fav = e->num;
		e->fav = a->ch == OP_FAV;
	} else if (a->ch == OP_AGAIN) {
		if (s_phase != P_READY)
			return 0;
		s_again = true;
	} else if (a->ch == OP_CLEAR) {
		Msg_t *m = msg_first();
		for (unsigned i = 0; i < s_msgs; ) {
			unsigned n = msg_len(m);
			if (!waits(m) && (a->n == 255u || (a->to == TO_ALL ? !m->direct && m->ch == a->n : m->direct && m->from == a->to))) {
				msg_out(m);          /* the newer ones move up: the next older one is where it was */
				m = (Msg_t *)((uint8_t *)m + n);
			} else {
				m = msg_next(m);
				i++;
			}
		}
		s_scroll = 0;
	} else if (a->ch == OP_TRACE) {
		if (!e || s_phase != P_READY || (s_trace_ms && gAppsUptimeMs - s_trace_ms < TRACE_EVERY))
			return 0;
		memset(&s_trace, 0, sizeof s_trace);
		s_trace.to = e->num;
		s_trace.id = ((u32)Random(65536) << 16 | (u32)Random(65536)) | 1u;
		s_trace.ms = gAppsUptimeMs;
	} else if (a->ch == OP_CALL) {
		if ((s_phase != P_STOP && s_phase != P_WAIT) || s_up || !s_bt)
			return 0;
		s_tries = 0;
		s_note = 0;
		connect(false);
	} else
		return 0;
	s_dirty = true;
	return 1;
}
static void share(void)
{
	Door_t *d = &gMeshDoor;

	if (s_behind && s_dirty) {
		s_dirty = false;
		d->change++;
	}
	d->most = !s_up || s_mtu > TEXT + AROUND ? TEXT : s_mtu > AROUND ? (uint8_t)(s_mtu - AROUND) : 0;
	d->store = BYTES;
	d->chan = (const char (*)[12])W->chan;
	d->fix = &s_fix;
	d->name = s_keep.name;
	d->note = s_note;
	d->fix_at = s_fix_at;
	d->me = s_me;
	d->air = s_air;
	d->ready_ms = s_ready_ms;
	d->low = s_low;
	d->high = s_high;
	d->volt = s_volt;
	d->nodes = s_nodes;
	d->msgs = s_msgs;
	d->chans = s_chans;
	d->phase = s_phase;
	d->batt = s_batt;
	d->gps = s_gps;
	d->rough = s_rough;
	d->tries = s_tries;
	d->exact = s_exact;
	d->fixed = s_fixed;
	d->asking = s_again || (s_phase == P_READY && !s_done);
	d->waits = s_waits;
	d->keys = s_keys;
	d->trace = &s_trace;
}
static void post(void)                   /* every tick, open or not: what another app asks, and what waited too long */
{
	Ask_t *a = gMeshDoor.ask;
	Msg_t *m;

	if (s_ticked && gAppsUptimeMs - s_ticked > s_slow)
		s_slow = gAppsUptimeMs - s_ticked;
	s_ticked = gAppsUptimeMs;
	gMeshDoor.alive = gAppsUptimeMs;
	gMeshDoor.linked = s_phase == P_READY;
	if (a) {
		gMeshDoor.ask = 0;
		gMeshDoor.st = S_WAIT;
		gMeshDoor.id = a->check == (DOOR ^ a->to ^ a->n) ? say(a->to, a->ch, a->text, a->n) : a->check == (DOOR ^ OP ^ a->to ^ a->n) ? wanted(a) : 0;
	}
	if (s_trace.id && s_trace.st < S_THERE && gAppsUptimeMs - s_trace.ms > TRACE_LONG) {
		s_trace.st = S_ALONE;
		s_dirty = true;
	}
	if (!s_waits)
		return;
	m = first_waiting();
	if (m && gAppsUptimeMs - m->ms > LATE)
		became(m->id, S_FAILED);
	m = msg_first();
	s_waits = 0;
	for (unsigned i = 0; i < s_msgs; i++, m = msg_next(m))
		s_waits += waits(m);
}
/* the display's light is on: else nothing needs to move */
#ifndef SCREEN_LIT
#define SCREEN_LIT() lit()
static bool lit(void)
{
	const GPIO_Port_t *p = GPIO_PIN_TO_PORT(PIN_LCD_BACKLIGHT);
	u32 b = GPIO_PIN_TO_BIT(PIN_LCD_BACKLIGHT);

	return (p->OUT & b) || ((p->PU & b) && (p->PD & b));
}
#endif
/* app/news.h of KS11: the envelope off again. 0 on older systems */
typedef struct { uint16_t size, rev; void (*read)(void); } News_t;
static const News_t *news(void) { return (const News_t *)SYS_Feature(54552u, 1); }
static bool     s_told;                  /* the envelope is up */
static void read_all(void)               /* every tick in the background: all of them were seen in MINI MESH */
{
	const Msg_t *m = msg_first();

	for (unsigned i = 0; i < s_msgs; i++, m = msg_next((Msg_t *)m))
		if (!m->seen)
			return;
	s_told = false;
	if (news())
		news()->read();
}
static void message(u32 from, u32 to, uint8_t ch, u32 id, const uint8_t *p, unsigned n, bool emoji, bool key)
{
	char t[TEXT + 1];
	Msg_t *m = msg_first();
	bool direct = to == s_me && to;

	for (unsigned i = 0; id && i < s_msgs; i++, m = msg_next(m))
		if (m->id == id && m->from == from && !m->mine)   /* handed out again after a lost link */
			return;
	text_of(t, p, n, TEXT);
	m = add(from, ch, id, t, len_of(t));
	m->kind = emoji ? 2 : direct;
	m->direct = direct;
	m->key = direct && key;
	s_texts++;
	if (!s_keep.quiet)
		RADIO_Beep(direct ? 1500 : 1100, 90);
	s_told = news() != 0;
	if (s_told || !gMeshDoor.reader || gAppsUptimeMs - gMeshDoor.reader > 1000u || !SCREEN_LIT())
		APP_Notify();                        /* not while it is being read on a system without news(): the envelope would stay till this app is opened */
}
static void way_is(const uint8_t *p, unsigned n)     /* RouteDiscovery: route = 1, snr_towards = 2, route_back = 3, snr_back = 4 */
{
	Pb_t r = in(p, n);
	unsigned k[5] = { 0 };
	bool told = false;

	while (next(&r)) {
		unsigned f = r.field, w = f > 2u;
		if (f < 1u || f > 4u)
			continue;
		told = told || w;
		if (f & 1u) {
			for (unsigned i = 0; r.wire == 2 ? i + 4u <= r.n : r.wire == 5 && !i; i += 4u)
				if (k[f] < HOPS)
					s_trace.way[w][k[f]++] = r.wire == 5 ? r.v : (u32)r.b[i] | (u32)r.b[i + 1] << 8 | (u32)r.b[i + 2] << 16 | (u32)r.b[i + 3] << 24;
		} else if (r.wire == 2) {
			for (unsigned i = 0; i < r.n; i++) {     /* varints: one below 0 has ten bytes, the first two say enough */
				unsigned v = r.b[i] & 127u;
				if (r.b[i] & 128u && i + 1u < r.n)
					v |= (r.b[i + 1] & 127u) << 7;
				while (i < r.n && r.b[i] & 128u)
					i++;
				if (k[f] <= HOPS)
					s_trace.snr[w][k[f]++] = (int8_t)(uint8_t)v;
			}
		} else if (r.wire == 0 && k[f] <= HOPS)
			s_trace.snr[w][k[f]++] = (int8_t)(uint8_t)r.v;
	}
	for (unsigned w = 0; w < 2; w++)
		while (k[2 + 2 * w] <= k[1 + 2 * w])
			s_trace.snr[w][k[2 + 2 * w]++] = -128;
	s_trace.there = (uint8_t)k[1];
	s_trace.back = (uint8_t)k[3];
	s_trace.back_told = told;
	s_trace.st = S_THERE;
	s_trace.ms = gAppsUptimeMs;
	s_dirty = true;
}
static void packet(const uint8_t *p, unsigned n)     /* a MeshPacket */
{
	Pb_t r = in(p, n), d = in(p, 0);
	u32 from = 0, to = 0, port = 0, emoji = 0, about = 0, heard_at = 0, snr = 0, rssi = 0, id = 0, left = 0, start = 0;
	bool net = false, bitfield = false, key = false;
	uint8_t ch = 0;
	const uint8_t *body = p;
	unsigned body_n = 0;

	s_packets++;
	while (next(&r)) {
		if (r.field == 1)
			from = r.v;
		else if (r.field == 2)
			to = r.v;
		else if (r.field == 3)
			ch = (uint8_t)r.v;
		else if (r.field == 6)
			id = r.v;
		else if (r.field == 7)
			heard_at = r.v;
		else if (r.field == 8 && r.wire == 5)
			snr = r.v;
		else if (r.field == 9)
			left = r.v;
		else if (r.field == 12)
			rssi = r.v;
		else if (r.field == 14)
			net = r.v != 0;
		else if (r.field == 15)
			start = r.v;
		else if (r.field == 17)
			key = r.v != 0;
		else if (r.field == 4 && r.wire == 2)
			d = in(r.b, r.n);
	}
	while (next(&d)) {                       /* Data */
		if (d.field == 1)
			port = d.v;
		else if (d.field == 2 && d.wire == 2) {
			body = d.b;
			body_n = d.n;
		} else if (d.field == 6)
			about = d.v;
		else if (d.field == 8)
			emoji = d.v;
		else if (d.field == 9)
			bitfield = true;
	}
	time_is(heard_at, false);
	s_air += rssi && from != s_me;
	if (port == 4)                           /* NODEINFO_APP: who it is */
		user(from, heard_at ? heard_at : utc_now(), false, body, body_n);
	Node_t *e = from == s_me ? 0 : node_of(from);
	if (e) {
		if (heard_at > e->heard)
			e->heard = heard_at;
		/* after the node list come the places and batteries it has kept, as packets that look new. Only one really heard has an rssi */
		if (rssi) {
			e->snr = quarters(snr);
			if (start >= left && (start || bitfield))
				e->hops = (uint8_t)(start - left);
		}
		if (rssi || net)
			e->net = net;
		if (port == 3)
			its_place(e, body, body_n);
		s_dirty = true;
	}
	if (port == 3 && from == s_me)           /* POSITION_APP: our node's own */
		place_is(body, body_n);
	if (port == 67 && (from == s_me || e)) { /* TELEMETRY_APP: time = 1 */
		d = in(body, body_n);
		while (next(&d))
			if (d.field == 1 && d.wire == 5 && !e)
				time_is(d.v, about && about == s_time_id);
			else if (d.field == 2 && d.wire == 2 && e)
				its_battery(e, d.b, d.n);
			else if (d.field == 2 && d.wire == 2)        /* it tells its client every minute */
				battery_is(d.b, d.n);
	}
	if (port == 1 || port == 11)             /* TEXT_MESSAGE_APP, ALERT_APP */
		message(from, to, ch, id, body, body_n, emoji != 0, key);
	else if (port == 70 && about && about == s_trace.id && from == s_trace.to)
		way_is(body, body_n);
	else if (port == 5 && about) {           /* ROUTING_APP: what became of one of ours. error_reason = 3 */
		u32 why = 0;
		Msg_t *m = msg_first();
		d = in(body, body_n);
		while (next(&d))
			if (d.field == 3 && d.wire == 0)
				why = d.v;
		if (about == s_trace.id && why && s_trace.st != S_THERE) {
			s_trace.st = why == 5 || why == 8 ? S_ALONE : S_FAILED;
			s_dirty = true;
		}
		/* from the one it is to: it has it. From our own node: it heard another one pass it on */
		for (unsigned i = 0; i < s_msgs; i++, m = msg_next(m))
			if (m->mine && m->id == about) {
				became(about, why == 5 ? S_ALONE : why == 34 || why == 35 || why == 39 ? S_NOKEY : why ? S_FAILED : from == m->from ? S_THERE : S_HEARD);
				break;
			}
	}
}
static void from_radio(const uint8_t *p, unsigned n)
{
	Pb_t r = in(p, n), q;

	while (next(&r)) {
		q = in(r.b, r.n);
		if (r.field == 2 && r.wire == 2)
			packet(r.b, r.n);
		else if (r.field == 3 && r.wire == 2) {      /* MyNodeInfo */
			while (next(&q))
				if (q.field == 1)
					s_me = q.v;
		} else if (r.field == 4 && r.wire == 2) {    /* NodeInfo */
			u32 num = 0, heard = 0, snr = 0, hops = 255;
			bool net = false, fav = false;
			const uint8_t *u = 0, *at = 0, *dm = 0;
			unsigned un = 0, at_n = 0, dm_n = 0;
			while (next(&q))
				if (q.field == 1)
					num = q.v;
				else if (q.field == 2 && q.wire == 2) {
					u = q.b;
					un = q.n;
				} else if (q.field == 3 && q.wire == 2) {
					at = q.b;
					at_n = q.n;
				} else if (q.field == 6 && q.wire == 2) {
					dm = q.b;
					dm_n = q.n;
				} else if (q.field == 4 && q.wire == 5)
					snr = q.v;
				else if (q.field == 5 && q.wire == 5)
					heard = q.v;
				else if (q.field == 8)
					net = q.v != 0;
				else if (q.field == 10)
					fav = q.v != 0;
				else if (q.field == 9)
					hops = q.v < 255u ? q.v : 255u;
			if (u)
				user(num, heard, fav, u, un);
			Node_t *e = num == s_me ? 0 : node_of(num);
			if (e) {
				if (heard > e->heard)
					e->heard = heard;
				e->snr = quarters(snr);
				e->hops = (uint8_t)hops;
				e->net = net;
				if (num != s_fav)
					e->fav = fav;
				if (at)                      /* before 2.8 with it, since then as packets after the list */
					its_place(e, at, at_n);
				if (dm)
					its_battery(e, dm, dm_n);
			}
			if (at && num == s_me)
				place_is(at, at_n);
			if (dm && num == s_me)
				battery_is(dm, dm_n);
		} else if (r.field == 5 && r.wire == 2) {    /* Config { device = 1 { tzdef = 11 }, position = 2 { fixed_position = 3, gps_mode = 13 } } */
			while (next(&q))
				if (q.field == 1 && q.wire == 2) {
					Pb_t d = in(q.b, q.n);
					while (next(&d))
						if (d.field == 11 && d.wire == 2)
							zone_is(d.b, d.n);
				} else if (q.field == 2 && q.wire == 2) {
					Pb_t d = in(q.b, q.n);
					s_gps = 1;               /* one that is 0 is left out */
					s_fixed = false;
					while (next(&d))
						if (d.field == 13)
							s_gps = d.v < 3u ? (uint8_t)(d.v + 1u) : 0;
						else if (d.field == 3)
							s_fixed = d.v != 0;
				}
		} else if (r.field == 10 && r.wire == 2) {   /* Channel: index, settings { name = 3 } */
			u32 i = 0, role = 0;
			const uint8_t *u = 0;
			unsigned un = 0;
			while (next(&q))
				if (q.field == 1)
					i = q.v;
				else if (q.field == 3)
					role = q.v;
				else if (q.field == 2 && q.wire == 2) {
					u = q.b;
					un = q.n;
				}
			q = in(u, un);
			if (i < 8 && role)
				s_chans |= (uint8_t)(1u << i);
			while (i < 8 && next(&q))
				if (q.field == 3 && q.wire == 2)
					text_of(W->chan[i], q.b, q.n, sizeof W->chan[i] - 1u);
		} else if (r.field == 11 && r.wire == 2) {   /* QueueStatus: res = 1, mesh_packet_id = 4 */
			u32 res = 0, id = 0;
			while (next(&q))
				if (q.field == 1)
					res = q.v;
				else if (q.field == 4)
					id = q.v;
			became(id, res ? S_FAILED : S_SENT);
		} else if (r.field == 7 && r.wire == 0 && r.v == s_nonce) {
			s_done = s_had = true;
			if (s_nonce != 69420u)
				s_read_ms = gAppsUptimeMs | 1u;
			if (s_out_ms && gAppsUptimeMs - s_out_ms > s_longest_out)
				s_longest_out = gAppsUptimeMs - s_out_ms;
			s_out_ms = 0;
			s_time_n = 0;                    /* now what time it has */
			s_time_ms = gAppsUptimeMs - 11500u;
			s_ready_ms = gAppsUptimeMs;
			if (!s_keep.on)
				s_keep.on = s_unsaved = true;    /* it works: from now on by itself. saved when open */
			phase(P_READY);
		} else if (r.field == 8 && r.wire == 0 && r.v)   /* it has restarted: all of it again */
			s_done = false;
	}
}

/* ------------------------------------------------------------------ its server's answers, and its own questions */
static void next_step(void)              /* after a read or a write */
{
	if (s_more || !s_done)
		ask_read();
	else {
		s_ask = A_NONE;
		(void)write_next();
	}
}
static void answer(const uint8_t *p, unsigned n)
{
	uint8_t was = s_ask;
	uint16_t a = n >= 3 ? (uint16_t)(p[1] | p[2] << 8) : 0;

	if (p[0] == 1) {                         /* an error: to which question, where, why */
		uint8_t why = n >= 5 ? p[4] : 0;
		if (n < 5 || !was)
			return;
		if (was == A_MTU) {                  /* it keeps to 23 */
			p = 0;
		} else if ((why == 0x05 || why == 0x08 || why == 0x0F) && !s_enc) {
			s_ask = A_NONE;
			pair();
			return;
		} else if (was == A_TIME || was == A_SEND || was == A_FAV || was == A_TRACE) {         /* it doesn't want this one: no reason to end */
			if (was == A_SEND)
				became(s_id, S_FAILED);
			s_fav = was == A_FAV ? 0 : s_fav;
			if (was == A_TRACE)
				s_trace.st = S_FAILED;
			next_step();
			return;
		} else {
			s_att_err = why;
			drop(was == A_SERVICE || was == A_CHARS || was == A_CCCD ? "UNEXPECTED RESPONSE" : "REJECTED BY NODE", true);
			return;
		}
	}
	if (was == A_MTU && (!p || p[0] == 3)) {
		uint8_t q[7 + 16] = { 0x06, 1, 0, 0xFF, 0xFF, 0x00, 0x28 };
		s_mtu = !p || a < 23 ? 23 : a > MTU ? MTU : a;
		memcpy(q + 7, SERVICE, 16);
		ask(A_SERVICE, q, sizeof q);
	} else if (was == A_SERVICE && p[0] == 7 && n >= 5) {
		s_last = (uint16_t)(p[3] | p[4] << 8);
		ask_chars(a);
	} else if (was == A_CHARS && p[0] == 9 && n >= 9 && p[1] >= 7) {
		uint16_t h = 0;
		for (unsigned i = 2; i + p[1] <= n; i += p[1]) {
			h = (uint16_t)(p[i] | p[i + 1] << 8);
			uint16_t v = (uint16_t)(p[i + 3] | p[i + 4] << 8);
			if (p[1] != 21)
				continue;
			if (same(p + i + 5, U_FROM, 16))
				s_from = v;
			else if (same(p + i + 5, U_TO, 16))
				s_to = v;
			else if (same(p + i + 5, U_NUM, 16))
				s_num = v;
		}
		if (s_from && s_to && s_num)
			ask_cccd((uint16_t)(s_num + 1u));
		else if (h && h < s_last)
			ask_chars((uint16_t)(h + 1u));
		else
			drop("UNEXPECTED RESPONSE", true);
	} else if (was == A_CCCD && p[0] == 5 && n >= 6) {
		uint16_t h = 0;
		unsigned w = p[1] == 1 ? 4 : 18;
		for (unsigned i = 2; i + w <= n; i += w) {
			h = (uint16_t)(p[i] | p[i + 1] << 8);
			if (w == 4 && p[i + 2] == 0x02 && p[i + 3] == 0x29) {
				s_cccd = h;
				ask_on();
				return;
			}
		}
		if (h && h < s_last)
			ask_cccd((uint16_t)(h + 1u));
		else
			drop("UNEXPECTED RESPONSE", true);
	} else if (was == A_ON && p[0] == 0x13) {
		s_sub = true;
		phase(P_SYNC);
		ask_want();
	} else if ((was == A_WANT || was == A_TIME || was == A_SEND || was == A_FAV || was == A_TRACE) && p[0] == 0x13) {
		if (was == A_SEND)
			became(s_id, S_GIVEN);
		else if (was == A_FAV)
			s_fav = 0;
		ask_read();                          /* what it says about it */
	} else if ((was == A_READ && p[0] == 0x0B) || (was == A_MORE && p[0] == 0x0D)) {
		unsigned k = n - 1u;
		bool full = k + 1u == s_mtu;         /* as much as fits: there may be more of it */
		if (k + s_val_n > VALUE)
			k = VALUE - (unsigned)s_val_n;
		memcpy(W->val + s_val_n, p + 1, k);
		s_val_n = (uint16_t)(s_val_n + k);
		if (full && s_val_n < 512) {
			ask(A_MORE, (const uint8_t[5]){ 0x0C, (uint8_t)s_from, (uint8_t)(s_from >> 8), (uint8_t)s_val_n, (uint8_t)(s_val_n >> 8) }, 5);
			return;
		}
		if (s_val_n) {
			from_radio(W->val, s_val_n);
			if (s_phase == P_SYNC || s_phase == P_READY)
				ask_read();                  /* until an empty one */
		} else
			next_step();
	}
}
static void att(const uint8_t *p, unsigned n)
{
	uint8_t op = p[0];

	if (op == 0x1B || op == 0x1D) {          /* told: there is something to read */
		if (op == 0x1D)
			send(4, (const uint8_t[1]){ 0x1E }, 1);
		if (n >= 3 && (p[1] | p[2] << 8) == s_num) {
			s_more = true;
			if (s_ask == A_NONE && s_done)
				ask_read();
		}
	} else if (op == 0x02) {                 /* the node is a client too: it asks for our name, and waits for the answer */
		send(4, (const uint8_t[3]){ 3, MTU, 0 }, 3);
	} else if (op == 0x08 && n == 7 && p[5] == 0x00 && p[6] == 0x2A && (p[1] | p[2] << 8) <= 3) {
		uint8_t o[4 + 16] = { 9, 0, 3, 0 };
		unsigned k = len_of(gRadioName);
		if (k > 16)
			k = 16;
		o[1] = (uint8_t)(2 + k);
		memcpy(o + 4, gRadioName, k);
		send(4, o, 4 + k);
	} else if (op & 1)
		answer(p, n);
	else if (!(op & 0x40) && op != 0x1E)     /* anything else: we have nothing */
		send(4, (const uint8_t[5]){ 1, op, n >= 3 ? p[1] : 0, n >= 3 ? p[2] : 0, op == 0x04 || op == 0x06 || op == 0x08 || op == 0x10 ? 0x0A : 0x06 }, 5);
}
static void l2cap(const uint8_t *p, unsigned n)
{
	uint16_t cid = (uint16_t)(p[2] | p[3] << 8);

	p += 4;
	if (!n)
		return;
	if (cid == 4)
		att(p, n);
	else if (cid == 6)
		smp(p, n);
	else if (cid == 5 && n >= 4 && p[0] == 0x12)     /* another connection interval: no, ours stays */
		send(5, (const uint8_t[6]){ 0x13, p[1], 2, 0, 1, 0 }, 6);
	else if (cid == 5 && n >= 4 && !(p[0] & 1) && p[0] != 0x0A)
		send(5, (const uint8_t[6]){ 1, p[1], 2, 0, 0, 0 }, 6);
}

/* ------------------------------------------------------------------ the link */
static void arrived(uint16_t handle, uint8_t status)
{
	if (status && s_call)
		return;                              /* that one was called off by us, see SLICE */
	s_trying = s_heard = s_call = false;
	if (status || s_phase != P_CONNECT) {
		if (!status)
			ll_hci_disconnect(handle, 0x13);
		else if (s_phase == P_CONNECT) {
			s_reason = status;
			drop("NO RESPONSE, RETRYING", false);
		}
		return;
	}
	s_handle = handle;
	s_mtu = 23;
	s_l2_n = s_tx_n = s_tx_at = s_tx_left = 0;
	s_gone = s_sent = 0;
	s_from = s_to = s_num = s_cccd = 0;
	s_smp = s_smp_err = s_att_err = s_reason = 0;
	s_enc = s_sub = s_more = s_done = false;
	/* the nodes and messages stay: what comes now is put over them */
	s_me = 0;
	memset(W->chan, 0, sizeof W->chan);
	s_chans = 0;
	s_exact = s_fixed = s_again = s_keys = false;
	s_batt = 255;
	s_gps = 0;
	s_volt = 0;
	s_time_n = 0;
	s_up = true;
	s_note = 0;
	s_since = gAppsUptimeMs;
	phase(P_FIND);
	ask(A_MTU, (const uint8_t[3]){ 2, MTU, 0 }, 3);
}
static void receive(void)
{
	while (W->ring_r != W->ring_w) {
		uint16_t r = W->ring_r;
		unsigned n = W->ring[r & (RING - 1u)], kind = W->ring[(r + 1u) & (RING - 1u)];
		unsigned h = W->ring[(r + 2u) & (RING - 1u)] | (unsigned)W->ring[(r + 3u) & (RING - 1u)] << 8;
		uint8_t d[2] = { 0, 0 };
		bool ours = s_up && h == s_handle;

		r = (uint16_t)(r + 4u);
		if (kind > K_FIRST) {
			for (unsigned i = 0; i < n && i < 2; i++)
				d[i] = W->ring[(r + i) & (RING - 1u)];
		} else if (ours) {
			s_heard = true;
			if (kind == K_FIRST)
				s_l2_n = 0;
			if ((kind != K_FIRST && !s_l2_n) || s_l2_n + n > L2MAX)
				s_l2_n = 0;
			else
				for (unsigned i = 0; i < n; i++)
					W->l2[s_l2_n++] = W->ring[(r + i) & (RING - 1u)];
		}
		W->ring_r = (uint16_t)(r + n);
		if (kind == K_UP)
			arrived((uint16_t)h, d[0]);
		else if (kind == K_DOWN && ours) {
			s_up = false;
			s_reason = d[0];
			s_ask = A_NONE;
			if (s_phase == P_FIND && d[0] == 0x3E && !s_heard) {
				s_missed++;
				if (++s_again_n <= AGAIN) {
					s_phase = P_CONNECT;
					s_call = true;
					s_call_at = gAppsUptimeMs + 100u;
					continue;
				}
			}
			if (s_phase == P_PAIR)
				drop("LOST DURING PAIRING", true);
			else if (s_phase >= P_FIND && s_phase <= P_READY)      /* in P_CONNECT it is the end of the one before */
				drop("LINK LOST, RETRYING", false);
			s_dirty = true;
		} else if (kind == K_ENC && ours)
			encrypted(d[0], d[1]);
		else if (kind <= K_FIRST && ours && s_l2_n >= 4) {
			unsigned want = 4u + (unsigned)(W->l2[0] | W->l2[1] << 8);
			if (s_l2_n >= want) {
				s_l2_n = 0;
				l2cap(W->l2, want - 4u);
				pump();
			}
		}
	}
	if (W->lost) {
		W->lost = false;
		s_l2_n = 0;
		s_bad++;
	}
}
static void look(bool on)
{
	if (on == s_scan)
		return;
	if (on)
		on = BT_LeScanStart(true);           /* the name is in the answer to a question */
	else
		BT_LeScanStop();
	s_scan = on;
}
static void call(void)
{
	static const uint8_t HOW[6] = { 36, 0, 0, 0, 0x58, 2 };   /* 45 ms; given up after 6 s without a word */
	uint8_t a[7];

	a[0] = s_keep.type;
	memcpy(a + 1, s_keep.addr, 6);
	s_call = false;
	s_calls += !s_slice;
	s_trying = true;
	s_trying_ms = gAppsUptimeMs;
	(void)ll_hci_create_conn(HOW, a);
}
/* The controller calls the node with one single packet and takes the link as made; if the node misses that packet nothing comes back and
 * after 6 intervals (270 ms) the link ends with 0x3E, 62. Common on a busy 2.4 GHz band or far away, and no reason to wait: the node still
 * announces itself. So it is called again at once, up to AGAIN times, before it counts as a try. Nothing is drawn from the call to the
 * node's first packet: the controller's own work is done in the same loop as the drawing. */
static void found_it(void)
{
	look(false);
	s_seek = false;
	s_slice = 0;
	s_call = true;
	s_call_at = gAppsUptimeMs + 60u;         /* after the drawing, and the end of the looking */
}
/* seek: it was linked before and may be out of reach: called as soon as it is heard, and after 8 s in any case */
static void connect(bool seek)
{
	s_reason = 0;
	s_again_n = 0;
	s_call = false;
	if (seek) {
		look(true);
		s_seek = true;
		s_since = s_look_ms = gAppsUptimeMs;
		s_looks++;
	} else
		found_it();
	if (s_view == V_LIST)                    /* a try again leaves what is on the screen */
		s_view = V_MAIN;
	phase(P_CONNECT);
}
static void sought(const BT_LeReport_t *r)
{
	for (int i = 0; i < 6; i++)
		if (r->addr[5 - i] != s_keep.addr[i])
			return;
	s_seen_n++;
	s_rssi = r->rssi;
	if (s_ends_n && !s_ends_at[0])
		s_ends_at[0] = s_rssi;
	found_it();
}
static void heard(const BT_LeReport_t *r)
{
	uint8_t a[6];
	bool mesh = false;
	Found_t *f = 0;
	char name[20] = "";

	for (int i = 0; i < 6; i++)
		a[i] = r->addr[5 - i];
	for (unsigned i = 0; i + 1u < r->len && r->data[i] && i + r->data[i] < r->len; i += 1u + r->data[i]) {
		const uint8_t *e = r->data + i;
		if (e[0] >= 17 && (e[1] == 6 || e[1] == 7))
			mesh = mesh || same(e + 2, SERVICE, 16);
		if (e[1] == 8 || e[1] == 9)
			text_of(name, e + 2, e[0] - 1u, sizeof name - 1u);
	}
	for (int i = 0; i < s_nfound; i++)
		if (same(W->found[i].addr, a, 6))
			f = &W->found[i];
	if (!f) {
		if (!mesh || s_nfound == FOUND)
			return;
		f = &W->found[s_nfound++];
		memset(f, 0, sizeof *f);
		memcpy(f->addr, a, 6);
		f->type = r->addr_type;
	}
	if (name[0])
		memcpy(f->name, name, sizeof name);
	f->rssi = r->rssi;
	f->ms = gAppsUptimeMs;
	s_dirty = true;
}
/* one that never got to the end gets a few tries; one that did may only be out of reach for a while: always again */
static bool enough(void) { return !s_had && s_tries >= 4u; }
static void work(void)
{
	BT_LeReport_t r;

	if (gBtRaw.acl != acl) {                 /* another app took it without a word: bt_again() */
		s_bt = s_up = s_scan = s_trying = false;
		return;
	}
	receive();
	if (s_phase == P_LOOK) {
		look(true);
		while (s_scan && s_phase == P_LOOK && BT_LePoll(&r)) {
			heard(&r);
		}
	} else if (s_phase == P_CONNECT && s_seek) {
		while (s_seek && BT_LePoll(&r))
			sought(&r);
		if (s_seek && gAppsUptimeMs - s_look_ms > SLICE) {
			look(false);
			look(true);
			s_look_ms = gAppsUptimeMs;
		}
		if (s_seek && gAppsUptimeMs - s_since > 8000u)
			found_it();
	} else if (s_phase == P_CONNECT && s_call) {
		if ((int32_t)(gAppsUptimeMs - s_call_at) >= 0 && (s_behind || (!s_dirty && !s_full)))
			call();
	} else if (s_phase == P_CONNECT && s_trying && s_slice < SLICES && gAppsUptimeMs - s_trying_ms > SLICE) {
		ll_hci_create_conn_cancel();
		s_trying = false;
		s_slice++;
		s_call = true;
		s_call_at = gAppsUptimeMs + 200u;
	} else if (s_phase == P_CONNECT && s_trying && gAppsUptimeMs - s_trying_ms > SLICE) {
		ll_hci_create_conn_cancel();
		s_trying = false;
		drop("NO RESPONSE, RETRYING", false);
	} else if (s_phase == P_PAIR && gAppsUptimeMs - s_since > 30000u) {
		drop("PAIRING TIMED OUT", true);
	} else if (s_phase == P_WAIT && !s_up && (int32_t)(gAppsUptimeMs - s_retry) >= 0) {
		s_tries += s_tries < 255u;
		if (enough())
			drop("STOPPED. MENU: RETRY", true);
		else
			connect(s_had);
	} else if (s_up && s_ask != A_NONE && gAppsUptimeMs - s_ask_ms > 25000u) {
		drop("NO REPLY, RETRYING", false);
	} else if (s_ask == A_NONE && write_next()) {
	} else if (s_phase == P_READY && s_up && s_ask == A_NONE && (int32_t)(gAppsUptimeMs - s_poll) >= 0) {
		ask_read();                          /* in case it told us and we didn't hear */
	}
	if (s_phase == P_READY && s_tries && gAppsUptimeMs - s_ready_ms > 30000u)
		s_tries = 0;                         /* only a link that lasts counts as one: else it could go round for ever */
	if ((s_phase == P_STOP || s_phase == P_WAIT) && s_up && gAppsUptimeMs - s_retry < 0x80000000u && gAppsUptimeMs - s_retry > 5000u)
		s_up = false;                        /* its end was never told */
	gBtRaw.links = s_up;
	pump();
}

static bool bt_on(void)
{
	uint8_t c[9] = { 0x05, 0x20, 6 };

	gBtRaw.adv = 0;                          /* not to be found */
	gBtRaw.ver = 1;
	gBtRaw.own = W;
	W->ring_r = W->ring_w = 0;
	W->lost = false;
	gBtRaw.evt = evt;
	gBtRaw.acl = acl;
	if (!BT_Raw(true))
		return false;
	/* the same address each time: else the node would keep one more record of us at every pairing */
	s_ks8 = false;
	s_own_ok = false;
	if (BT_GetAddress(c + 3)) {
		for (int i = 0; i < 3; i++) {
			uint8_t t = c[3 + i];
			c[3 + i] = c[8 - i];
			c[8 - i] = t;
		}
		c[3] ^= 0x4Du;                       /* not the serial link's own */
		if (BT_HciSend(1, c, sizeof c) == 0 && BT_HciSend(1, (const uint8_t[3]){ 0x09, 0x10, 0 }, 3) == 0 && s_own_ok)
			s_ks8 = true;
	}
	return s_bt = true;
}
static void bt_off(void)
{
	s_bt = false;
	if (gBtRaw.acl != acl)
		return;
	look(false);
	if (s_trying)
		ll_hci_create_conn_cancel();
	if (s_up)
		ll_hci_disconnect(s_handle, 0x13);
	for (int i = 0; i < 25; i++) {           /* it gets to say so */
		BT_LeReport_t none;
		SYSTEM_WatchdogClear();
		SYSTEM_DelayMs(10);
		(void)BT_LePoll(&none);
	}
	gBtRaw.acl = 0;
	gBtRaw.evt = 0;
	BT_Raw(false);
	gBtRaw.ver = 0;
	gBtRaw.links = 0;
	gBtRaw.own = 0;
	s_up = s_trying = s_call = s_seek = false;
}

/* Bluetooth for us, again: to the node that was chosen, or looking for one */
static void bt_again(void)
{
	s_bt_ms = gAppsUptimeMs;
	if (gBtRaw.acl || !(BT_Caps() & BT_CAP_LE_DATA) || !bt_on())
		return;
	s_nfound = s_sel = 0;
	if (s_phase == P_STOP)
		return;
	if (s_had) {
		s_view = s_view == V_LIST ? V_MAIN : s_view;
		connect(false);
	} else {
		s_view = s_view == V_MAIN ? V_LIST : s_view;
		phase(P_LOOK);
	}
}
static void bt_give(void)                /* others need it: not a lost link, for the counts */
{
	if (!s_bt)
		return;
	if (s_phase == P_READY)
		s_linked += gAppsUptimeMs - s_ready_ms;
	bt_off();
	s_ask = A_NONE;
	s_note = 0;
	if (s_phase != P_STOP)
		phase(P_OFF);
}

/* ------------------------------------------------------------------ kept: the node and its PIN */
#define KEEP_KEY 0x4D4C4B31u             /* "MLK1" */
static void load(void)
{
	const StorageFeature_t *st = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1);

	if (!st || st->load(KEEP_KEY, &s_keep, sizeof s_keep) != sizeof s_keep || s_keep.pin > 999999u) {
		memset(&s_keep, 0, sizeof s_keep);
		s_keep.pin = 123456;                 /* Meshtastic's for a node without a screen */
	}
}
static void save(void)                   /* at most every 5 s, and only while open: tried again from tick */
{
	const StorageFeature_t *st = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1);

	s_unsaved = st && st->save(KEEP_KEY, &s_keep, sizeof s_keep) != sizeof s_keep;
}

/* ------------------------------------------------------------------ the app */
static void behind(bool run)             /* in the background: every tick; false: others need Bluetooth, or it ends */
{
	post();
	if (!run)
		bt_give();
	else if (s_bt)
		work();
	else if (gAppsUptimeMs - s_bt_ms > 3000u)
		bt_again();
	if (s_told)
		read_all();
	share();                                 /* the last thing: what it points to stays as it is until the next tick */
}
static void enter(void)
{
	s_behind = s_told = false;                /* the system takes the envelope off itself */
	s_full = s_dirty = true;
	if (!s_alive) {                          /* the RAM is new (all 0) */
		s_alive = true;
		load();
		store_clear();
		s_had = s_keep.on;                   /* it worked before: straight to it */
		s_batt = 255;
		s_t0 = gAppsUptimeMs;
	}
	if (!s_bt)
		bt_again();
}
static void leave(void)
{
	if (s_unsaved)
		save();
	if (s_view == V_WRITE || s_view == V_TO) {
		TEXT_End();
		s_view = V_MAIN;
	}
	/* with no node chosen, or one that doesn't let us in, there is nothing to go on with */
	if (s_bt && s_phase != P_LOOK && s_phase != P_STOP && APP_Background(behind)) {
		s_behind = true;
		share();
		return;
	}
	bt_off();
	s_alive = false;
	gMeshDoor.alive = 0;
	gMeshDoor.ask = 0;
	memset(&s_keep, 0, sizeof s_keep);       /* its PIN */
}
static void clear_counts(void)
{
	s_t0 = gAppsUptimeMs;
	s_ready_ms = s_phase == P_READY ? s_t0 : s_ready_ms;
	s_linked = s_longest = s_packets = s_reads = 0;
	s_drops = s_calls = s_missed = s_texts = s_bad = 0;
	s_ends_n = 0;
	s_looks = s_seen_n = 0;
	s_slow = s_longest_out = 0;
	s_out_ms = s_out_ms ? s_t0 | 1u : 0;
}
/* the largest piece malloc still gives from the Bluetooth heap (it is below 0x10000; the other heap is far above) */
static u32 heap_free(void)
{
	u32 lo = 0, hi = 0x8000u;

	while (hi - lo > 64u) {
		u32 mid = (lo + hi) / 2u;
		void *p = malloc(mid);
		if (p && (uintptr_t)p < 0x10000u)
			lo = mid;
		else
			hi = mid;
		free(p);
	}
	return lo;
}
/* ------------------------------------------------------------------ to whom: the channels, then the nodes, favorites and those heard last first */
static bool before(const Node_t *a, const Node_t *b)
{
	return a->fav != b->fav ? a->fav : a->heard != b->heard ? a->heard > b->heard : a->num < b->num;
}
/* the one after (or before) a target in that order; false: there is none */
static bool step(u32 *num, uint8_t *ch, bool down)
{
	const Node_t *me = *num == TO_ALL ? 0 : node_of(*num), *best = 0, *e = node_first();

	if (*num == TO_ALL) {
		for (int i = *ch + (down ? 1 : -1); i >= 0 && i < 8; i += down ? 1 : -1)
			if (s_chans >> i & 1u) {
				*ch = (uint8_t)i;
				return true;
			}
		if (!down)
			return false;
	} else if (!me) {                        /* gone meanwhile */
		*num = TO_ALL;
		*ch = 0;
		return true;
	}
	for (unsigned i = 0; i < s_nodes; i++, e = node_next((Node_t *)e))
		if (e->num != s_me && e != me && (!me || before(me, e) == down) && (!best || before(e, best) == down))
			best = e;
	if (best) {
		*num = best->num;
		return true;
	}
	if (down)
		return false;
	for (int i = 7; i >= 0; i--)             /* up from the first node: the last channel */
		if (s_chans >> i & 1u || !i) {
			*num = TO_ALL;
			*ch = (uint8_t)i;
			return true;
		}
	return false;
}
static void jump(int d)                  /* to the next node whose name starts with a letter of this key */
{
	static const char AT[] = "ADGJMPTW[";
	u32 num = s_to_num;
	uint8_t ch = s_to_ch;

	for (unsigned i = 0; d >= 2 && i < s_nodes + 9u; i++) {
		if (!step(&num, &ch, true)) {
			num = TO_ALL;
			ch = 0;
		}
		const Node_t *e = num == TO_ALL ? 0 : node_of(num);
		char c = e && e->short_n + e->name_n ? e->text[0] : 0;
		c = c >= 'a' && c <= 'z' ? (char)(c - 32) : c;
		if (c && ((c >= AT[d - 2] && c < AT[d - 1]) || c == '0' + d)) {
			s_to_num = num;
			return;
		}
	}
}
/* ---- typing. The system's own entry has capitals only: the letter it has just put, or changed, is made small where it should be */
enum { C_FIRST, C_SMALL, C_CAPS, C_DIGITS };
static uint8_t  s_case;                  /* # goes round: a capital at the start of a sentence, none, all, digits */
static const char *const CASE[] = { "Abc", "abc", "ABC", "123" };
static void type_start(char *buf, unsigned max)
{
	s_case = C_FIRST;
	TEXT_Start(&s_te, buf, (uint8_t)max, TEXT_FREE);
}
static TextResult_t type(KEY_Code_t k)
{
	char *b = s_te.buf;
	TextResult_t t;

	if (k == KEY_HASH) {
		s_case = (s_case + 1u) % 4u;
		s_te.numbers = s_case == C_DIGITS;
		s_te.tap_key = -1;
		return TEXT_EDITING;
	}
	if ((k == KEY_ACT_UP || k == KEY_ACT_DOWN) && s_te.len && b[s_te.len - 1] >= 'a' && b[s_te.len - 1] <= 'z')
		b[s_te.len - 1] = (char)(b[s_te.len - 1] - 32);   /* it goes on from the capital, the only one it knows */
	t = TEXT_Key(&s_te, k, gAppsUptimeMs);
	if (t != TEXT_EDITING || k == KEY_STAR || !s_te.len || b[s_te.len - 1] < 'A' || b[s_te.len - 1] > 'Z' || s_case == C_CAPS)
		return t;
	if (s_case != C_SMALL) {
		unsigned i = s_te.len - 1u;
		while (i && b[i - 1] == ' ')
			i--;
		if (!i || (i < s_te.len - 1u && (b[i - 1] == '.' || b[i - 1] == '!' || b[i - 1] == '?')))
			return t;
	}
	b[s_te.len - 1] = (char)(b[s_te.len - 1] + 32);
	return t;
}
static void write_page_on(void)
{
	s_view = V_WRITE;
	type_start(W->edit, TEXT);
}
static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	s_dirty = true;
	if (s_view == V_WRITE) {
		TextResult_t t = type(k);
		if (t == TEXT_EDITING)
			return APPS_STAY;
		s_view = V_MAIN;                     /* EXIT: the text stays for the next time */
		if (t == TEXT_DONE && W->edit[0]) {
			if (say(s_to_num, s_to_ch, W->edit, len_of(W->edit)))
				W->edit[0] = 0;
			else
				s_note_ms = (gAppsUptimeMs - 1u) | 1u;
		}
		return APPS_STAY;
	}
	if (s_view == V_TO) {
		if (k == KEY_ACT_EXIT)
			s_view = V_MAIN;
		else if (k == KEY_ACT_MENU)
			write_page_on();
		else if (k == KEY_ACT_UP || k == KEY_ACT_DOWN)
			(void)step(&s_to_num, &s_to_ch, k == KEY_ACT_DOWN);
		else
			jump(d);
		return APPS_STAY;
	}
	if (s_view == V_PIN) {
		if (d >= 0 && s_pin_n < 6) {
			s_pin[s_pin_n++] = (char)('0' + d);
			s_pin[s_pin_n] = 0;
		} else if (k == KEY_STAR && s_pin_n)
			s_pin[--s_pin_n] = 0;
		else if (k == KEY_ACT_MENU && s_pin_n == 6) {
			s_keep.pin = 0;
			for (int i = 0; i < 6; i++)
				s_keep.pin = s_keep.pin * 10u + (u32)(s_pin[i] - '0');
			save();
			s_note = 0;
			s_view = s_back;
		} else if (k == KEY_ACT_EXIT)
			s_view = s_back;
		return APPS_STAY;
	}
	if ((s_view == V_TEST && (k == KEY_ACT_EXIT || k == KEY_5)) || s_view == V_ABOUT || s_view == V_HELP) {
		s_view = s_back;
		return APPS_STAY;
	}
	if (k == KEY_ACT_EXIT)
		return APPS_EXIT;
	if (s_view == V_TEST) {
		if (k == KEY_0)
			clear_counts();
		return APPS_STAY;
	}
	if (k == KEY_EQUALS) {
		s_back = s_view;
		s_view = V_HELP;
	} else if (k == KEY_STAR) {
		s_back = s_view;
		s_view = V_PIN;
		s_pin_n = 0;
		s_pin[0] = 0;
	} else if (k == KEY_5) {
		s_back = s_view;
		s_view = V_TEST;
		s_heap = s_bt ? heap_free() : 0;
	} else if (k == KEY_6) {
		s_back = s_view;
		s_view = V_ABOUT;
	} else if (k == KEY_1) {
		s_keep.quiet = !s_keep.quiet;
		save();
	} else if (k == KEY_2 && s_view == V_MAIN) {
		(void)APP_AtBoot(!(APP_AtBoot(-1) & 1));
		s_boot_ms = (gAppsUptimeMs - 1u) | 1u;  /* never 0, never ahead */
	} else if (s_view == V_LIST) {
		if (k == KEY_ACT_UP && s_sel)
			s_sel--;
		else if (k == KEY_ACT_DOWN && s_sel + 1 < s_nfound)
			s_sel++;
		else if (k == KEY_ACT_MENU && s_phase == P_LOOK && s_sel < s_nfound) {
			const Found_t *f = &W->found[s_sel];
			if (!same(s_keep.addr, f->addr, 6)) {
				store_clear();               /* another node: another mesh, maybe */
				s_waits = 0;
				s_read_ms = 0;
			}
			memcpy(s_keep.addr, f->addr, 6);
			memcpy(s_keep.name, f->name, sizeof s_keep.name);
			s_keep.type = f->type;
			s_keep.on = 0;                   /* the next opening goes to it by itself only once it has worked */
			s_had = false;
			save();
			s_tries = 0;
			s_note = 0;
			connect(false);
		}
	} else if (k == KEY_ACT_UP && s_scroll + 1 < s_msgs)
		s_scroll++;
	else if (k == KEY_ACT_DOWN && s_scroll)
		s_scroll--;
	else if (k == KEY_ACT_MENU && (s_phase == P_STOP || s_phase == P_WAIT) && !s_up && s_bt) {
		s_tries = 0;
		s_note = 0;
		connect(false);
	} else if (k == KEY_ACT_MENU && s_had) { /* to the one of the message shown; one of ours that didn't go: again */
		const Msg_t *m = s_msgs ? msg_at(s_scroll) : 0;
		s_to_num = m && m->direct ? m->from : TO_ALL;
		s_to_ch = m && !m->direct && m->ch < 8u ? m->ch : 0;
		s_view = V_TO;
		if (m && m->mine && m->st >= S_FAILED && !W->edit[0]) {
			memcpy(W->edit, m->text, m->n);
			W->edit[m->n] = 0;
			write_page_on();
		}
	} else if (k == KEY_9) {                 /* let go: not by itself at the next opening either */
		if (s_trying)
			ll_hci_create_conn_cancel();
		s_trying = s_call = s_seek = false;
		look(false);
		if (s_phase == P_READY)
			s_linked += gAppsUptimeMs - s_ready_ms;
		if (s_up)
			ll_hci_disconnect(s_handle, 0x13);
		s_ask = A_NONE;
		s_note = 0;
		s_had = false;
		s_keep.on = 0;
		save();
		s_nfound = s_sel = 0;
		s_view = V_LIST;
		phase(s_bt ? P_LOOK : P_OFF);
	}
	return APPS_STAY;
}

/* ------------------------------------------------------------------ the screen: rows of 21 letters, sent only when they changed */
#define ROWS 11
static u32 s_there[ROWS];
/* the system draws small letters as capitals: ours, a byte a column, bit 0 on top */
static const uint8_t SMALL[130] = {
	32, 84, 84, 84, 120, 127, 40, 68, 68, 56, 56, 68, 68, 68, 40, 56, 68, 68, 40, 127, 56, 84, 84, 84, 24,
	0, 8, 126, 9, 2, 24, 164, 164, 156, 120, 127, 8, 4, 4, 120, 0, 68, 125, 64, 0, 64, 128, 132, 125, 0,
	127, 16, 40, 68, 0, 0, 65, 127, 64, 0, 124, 4, 120, 4, 120, 124, 8, 4, 4, 120, 56, 68, 68, 68, 56,
	252, 24, 36, 36, 24, 24, 36, 36, 24, 252, 124, 8, 4, 4, 8, 72, 84, 84, 84, 36, 4, 4, 63, 68, 36,
	60, 64, 64, 32, 124, 28, 32, 64, 32, 28, 60, 64, 48, 64, 60, 68, 40, 16, 40, 68, 76, 144, 144, 144, 124,
	68, 100, 84, 76, 68
};
static void print(int x, int y, const char *t, uint16_t c)     /* a row, to its end: the system's letters, and the small ones in between */
{
	char b[4 * COLS + 1];

	for (int n = 0; n < COLS; ) {
		if (*t >= 'a' && *t <= 'z') {
			const uint8_t *g = SMALL + 5 * (*t++ - 'a');
			ST7735S_SetWindow((uint8_t)(x + 6 * n++), (uint8_t)y, 6, 8);
			for (int j = 0; j < 8; j++)
				for (int i = 0; i < 6; i++)
					ST7735S_PushPixel(i < 5 && g[i] >> j & 1 ? c : COLOR_BG);
			ST7735S_End();
			continue;
		}
		char *o = b;
		int k = 0;
		while (*t && !(*t >= 'a' && *t <= 'z') && n + k < COLS) {
			do
				*o++ = *t++;
			while (((uint8_t)*t & 0xC0u) == 0x80u && o < b + sizeof b - 1);
			k++;
		}
		*o = 0;
		if (!*t)
			k = COLS - n;                    /* and nothing after it */
		UI_PrintPadded(b, (uint8_t)(x + 6 * n), (uint8_t)y, c, COLOR_BG, (uint8_t)k);
		n += k;
	}
}
static void row(int i, const char *t, uint16_t c)
{
	u32 h = 2166136261u ^ c;

	for (const char *p = t; *p; p++)
		h = (h ^ (uint8_t)*p) * 16777619u;
	h |= 1u;
	if (s_there[i] == h)
		return;
	s_there[i] = h;
	print(1, 15 + 10 * i, t, c);
}
static char *span(char *o, u32 ms)       /* 1H 12M, 12M 5S */
{
	u32 s = ms / 1000u;

	if (s >= 3600u)
		return Put(PutInt(Put(PutInt(o, (int)(s / 3600u)), "H "), (int)(s / 60u % 60u)), "M");
	return Put(PutInt(Put(PutInt(o, (int)(s / 60u)), "M "), (int)(s % 60u)), "S");
}
static char *kilo(char *o, u32 n)        /* 7.1K */
{
	return Put(PutInt(Put(PutInt(o, (int)(n / 1024u)), "."), (int)(n % 1024u * 10u / 1024u)), "K");
}
static char *put_n(char *o, const char *t, unsigned max)     /* up to max columns: letters, not bytes */
{
	while (*t) {
		if (((uint8_t)*t & 0xC0u) != 0x80u && !max--)
			break;
		*o++ = *t++;
	}
	*o = 0;
	return o;
}
static const char *wrap(const char *t, char *out, unsigned cols)
{
	const char *p = t, *end = 0;
	unsigned n = 0;

	for (; *p; p++) {
		if (((uint8_t)*p & 0xC0u) == 0x80u)
			continue;
		if (*p == ' ')
			end = p;
		if (n == cols)
			break;
		n++;
	}
	if (!*p || !end || end == t)
		end = p;
	for (; t < end; t++)
		*out++ = *t;
	*out = 0;
	return *end == ' ' ? end + 1 : end;
}
static char *who(char *o, u32 num)       /* its short name, or as the phone app has it: the last four of its number */
{
	const Node_t *e = node_of(num);

	if (!e || !e->short_n || (uint8_t)e->text[0] >= 0xE0u) {     /* an emoji: the font has none */
		UI_FormatHex(o, num & 0xFFFFu, 4);
		return o + 4;
	}
	memcpy(o, e->text, e->short_n);
	o[e->short_n] = 0;
	return o + e->short_n;
}
static char *channel(char *o, uint8_t ch) { return ch < 8 && W->chan[ch][0] ? put_n(o, W->chan[ch], 11) : PutInt(Put(o, "CH"), ch); }
static void to_page(void)
{
	char b[4 * COLS + 1], *o;
	u32 num = s_to_num;
	uint8_t ch = s_to_ch;
	unsigned at = 0;

	row(0, "SELECT RECIPIENT", COLOR_TEXT);
	while (at < 4 && step(&num, &ch, false))
		at++;
	for (unsigned i = 0; i < 9; i++) {
		bool on = i == at;
		b[0] = 0;
		if (i <= at || step(&num, &ch, true)) {
			if (i && i <= at)
				(void)step(&num, &ch, true);
			o = Put(b, on ? ">" : " ");
			if (num == TO_ALL)
				Put(channel(o, ch), " CHANNEL");
			else {
				const Node_t *e = node_of(num);
				char t[NAME + 1];
				o = Put(who(o, num), " ");
				memcpy(t, e->text + e->short_n, e->name_n);
				t[e->name_n] = 0;
				put_n(o, t, 15);
			}
		} else
			for (; i < 9; i++)
				row(1 + (int)i, "", COLOR_DIM);
		if (i < 9)
			row(1 + (int)i, b, on ? C_GRN : num == TO_ALL ? COLOR_INFO : COLOR_DIM);
	}
	row(10, "MENU WRITE  2-9 FIND", COLOR_DIM);
}
static void write_page(void)
{
	char b[4 * COLS + 1], *o = Put(b, "TO ");
	unsigned n = len_of(W->edit), from;

	if (s_to_num == TO_ALL)
		channel(o, s_to_ch);
	else
		who(o, s_to_num);
	row(0, b, C_GRN);
	Put(PutInt(Put(PutInt(b, (int)n), " OF 200  "), 200 - (int)n), " LEFT");
	row(1, b, COLOR_DIM);
	from = n / COLS;                         /* the line with the cursor, and up to six before it: 21 letters each */
	from = from > 6 ? from - 6 : 0;
	for (unsigned i = 0; i < 7; i++) {
		unsigned k = 0, a = (from + i) * COLS;
		while (k < COLS && a + k < n) {
			b[k] = W->edit[a + k];
			k++;
		}
		if (a + k == n && k < COLS && a <= n)
			b[k++] = '_';
		b[k] = 0;
		row(2 + (int)i, b, COLOR_TEXT);
	}
	Put(Put(b, CASE[s_case]), "  F MODE  * DELETE");
	b[COLS] = 0;
	row(9, b, COLOR_DIM);
	row(10, "MENU SEND  EXIT SAVE", COLOR_DIM);
}
static void list_page(void)
{
	char b[4 * COLS + 1];

	row(0, s_phase == P_OFF ? "BLUETOOTH UNAVAILABLE" : s_nfound ? "SELECT NODE" : "SEARCHING FOR NODES", COLOR_TEXT);
	for (int i = 0; i < FOUND; i++) {
		const Found_t *f = &W->found[i];
		b[0] = 0;
		if (i < s_nfound) {
			char *o = Put(b, i == s_sel ? ">" : " ");
			if (f->name[0])
				put_n(o, f->name, 14);
			else
				UI_FormatHex(o, (u32)f->addr[3] << 24 | (u32)f->addr[2] << 16 | (u32)f->addr[1] << 8 | f->addr[0], 8);
			PutInt(Put(b + len_of(b), " "), f->rssi);
		}
		row(1 + i, b, i == s_sel ? C_GRN : COLOR_DIM);
	}
	row(9, "= KEY HELP", COLOR_DIM);
	row(10, "MENU CONNECT  * PIN", COLOR_DIM);
}
static void main_page(void)
{
	static const char *const HOW[] = { "BLUETOOTH UNAVAILABLE", "SEARCHING", "CONNECTING", "NODE FOUND", "PAIRING", "LOADING NODE DATA", "", "LINK LOST, RETRYING", "STOPPED" };
	char b[4 * COLS + 1], *o;

	if (s_phase == P_READY)
		span(Put(b, "CONNECTED "), gAppsUptimeMs - s_ready_ms);
	else
		Put(b, s_note ? s_note : HOW[s_phase]);
	row(0, b, s_phase == P_READY ? C_GRN : s_phase >= P_WAIT ? COLOR_WARN : COLOR_INFO);
	o = put_n(b, s_keep.name[0] ? s_keep.name : "NODE", 15);
	if (s_batt <= 100)
		Put(PutInt(Put(o, " "), s_batt), "%");
	row(1, b, COLOR_TEXT);
	if (s_scroll >= s_msgs)
		s_scroll = s_msgs ? (uint8_t)(s_msgs - 1u) : 0;
	o = Put(PutInt(Put(b, "NODES "), s_nodes), "  MSG ");
	if (s_msgs)
		o = Put(PutInt(o, s_scroll + 1), "/");
	PutInt(o, s_msgs);
	row(2, b, COLOR_DIM);
	b[0] = 0;
	if (s_note_ms && gAppsUptimeMs - s_note_ms < 5000u)
		Put(b, "4 QUEUED, DRAFT SAVED");
	else if (s_boot_ms && gAppsUptimeMs - s_boot_ms < 5000u)
		Put(b, APP_AtBoot(-1) & 1 ? "AUTO START ON" : "AUTO START OFF");
	else if (s_waits && s_phase != P_READY)
		Put(PutInt(b, s_waits), s_waits > 1 ? " MESSAGES QUEUED" : " MESSAGE QUEUED");
	row(3, b, COLOR_WARN);
	if (!s_msgs) {
		row(4, "NO MESSAGES", COLOR_DIM);
		for (int i = 5; i < 10; i++)
			row(i, i == 6 ? "= KEY HELP" : "", COLOR_DIM);
	} else {
		Msg_t *m = msg_at(s_scroll);
		char text[TEXT + 1];
		const char *t = text;
		if (m->mine) {
			static const char *const BECAME[] = { " QUEUED", " SENDING", " SENT", " RELAYED", " DELIVERED", " FAILED", "", " NO KEY" };
			o = Put(b, "TO ");
			if (m->from == TO_ALL)
				o = m->ch < 8 && W->chan[m->ch][0] ? put_n(o, W->chan[m->ch], 7) : PutInt(Put(o, "CH"), m->ch);
			else
				o = who(o, m->from);
			Put(o, m->st == S_ALONE ? m->direct ? " NO ACK" : " NO RELAY" : BECAME[m->st]);
			row(4, b, m->st >= S_FAILED ? COLOR_WARN : m->st >= S_HEARD ? C_GRN : COLOR_INFO);
		} else {
			o = who(b, m->from);
			if (m->direct)
				o = Put(o, " TO YOU");
			else {
				o = Put(o, " ");
				o = m->ch < 8 && W->chan[m->ch][0] ? put_n(o, W->chan[m->ch], 8) : PutInt(Put(o, "CH"), m->ch);
			}
			Put(PutInt(Put(o, " "), (int)((gAppsUptimeMs - m->ms) / 60000u)), "M");
			row(4, b, m->direct ? C_GRN : COLOR_INFO);
		}
		m->seen = 1;
		memcpy(text, m->text, m->n);
		text[m->n] = 0;
		for (int i = 5; i < 10; i++) {
			t = wrap(t, b, COLS);
			row(i, b, COLOR_TEXT);
		}
	}
	row(10, s_phase == P_STOP ? "MENU RETRY  * PIN" : !s_had ? "RUNS IN BACKGROUND" : s_keep.quiet ? "MENU WRITE  BEEP OFF" : "MENU WRITE  2 AUTO", COLOR_DIM);
}
static void pin_page(void)
{
	char b[COLS + 1];

	for (int i = 0; i < ROWS; i++)
		if (i != 0 && i != 2 && i < 10)
			row(i, "", COLOR_DIM);
	row(0, "NODE PIN", COLOR_TEXT);
	Put(Put(b, s_pin), s_pin_n < 6 ? "_" : "");
	row(2, b, C_GRN);
	row(10, "MENU SAVE  * DELETE", COLOR_DIM);
}
static void test_page(void)
{
	char b[2 * COLS + 1], *o;
	u32 all = gAppsUptimeMs - s_t0, now = s_phase == P_READY ? gAppsUptimeMs - s_ready_ms : 0, up = s_linked + now;

	o = Put(PutInt(Put(b, "LINK "), all / 100u ? (int)(up / (all / 100u)) : 0), "% OF ");
	span(o, all);
	row(0, b, C_GRN);
	span(Put(PutInt(Put(b, "LOST "), s_drops), " BEST "), now > s_longest ? now : s_longest);
	row(1, b, s_drops ? COLOR_WARN : COLOR_TEXT);
	o = Put(b, "END ");
	for (unsigned i = 0; i < s_ends_n; i++) {
		o = PutInt(o, s_ends[i]);
		if (s_ends_at[i])
			o = PutInt(o, s_ends_at[i]);     /* 8-91: 8, and found again at -91 dBm */
		o = Put(o, " ");
	}
	Put(o, s_ends_n ? "" : "-");
	row(2, b, COLOR_TEXT);
	u32 out = s_out_ms && gAppsUptimeMs - s_out_ms > s_longest_out ? gAppsUptimeMs - s_out_ms : s_longest_out;
	span(Put(b, "MAX OUTAGE "), out);
	row(3, b, COLOR_TEXT);
	o = Put(PutInt(Put(PutInt(Put(b, "SEEN "), s_seen_n), " OF "), s_looks), " ");
	if (s_rssi)
		PutInt(o, s_rssi);
	row(4, b, COLOR_TEXT);
	PutInt(Put(PutInt(Put(b, "CALLS "), s_calls), " MISSED "), s_missed);
	row(5, b, COLOR_TEXT);
	PutInt(Put(PutInt(Put(b, "PACKETS "), (int)s_packets), " TEXTS "), s_texts);
	row(6, b, COLOR_TEXT);
	Put(PutInt(Put(PutInt(Put(b, "OVERRUN "), s_bad), " SLOW "), (int)s_slow), "MS");
	row(7, b, s_bad ? COLOR_WARN : COLOR_TEXT);
	kilo(Put(PutInt(Put(b, "NODES "), s_nodes), " IN "), s_low);
	row(8, b, COLOR_TEXT);
	kilo(Put(kilo(Put(b, "ROOM "), (u32)(s_high - s_low)), " BT "), s_heap);
	row(9, b, s_heap && s_heap < 1024u ? COLOR_WARN : COLOR_TEXT);
	row(10, "0 RESET  5 BACK", COLOR_DIM);
}
static void about_page(void)
{
	static const char *const T[] = { "A LINK TO NODES THAT", "RUN MESHTASTIC", "FIRMWARE.", "", "MESHTASTIC(R) IS A", "REGISTERED TRADEMARK", "OF MESHTASTIC LLC.", "NOT AFFILIATED WITH", "OR ENDORSED BY THEM.", "" };

	for (int i = 0; i < 10; i++)
		row(i, T[i], i < 3 ? COLOR_TEXT : COLOR_INFO);
	row(10, "ANY KEY: BACK", COLOR_DIM);
}
static void help_page(void)
{
	static const char *const T[] = { "MENU  CONNECT, WRITE", "UP/DN MESSAGES, NODES", "1     BEEP ON/OFF", "2     AUTO START", "5     LINK DETAILS", "6     ABOUT", "9     DISCONNECT", "*     NODE PIN", "=     KEY HELP", "EXIT  RUN IN BACKGRND" };

	for (int i = 0; i < 10; i++)
		row(i, T[i], COLOR_TEXT);
	row(10, "ANY KEY: BACK", COLOR_DIM);
}
static AppsResult_t tick(bool full)
{
	s_full = s_full || full;
	post();
	bool now = s_view == V_WRITE && s_te.tap_key >= 0 && gAppsUptimeMs - s_te.tap_ms < TEXT_TAP_MS;
	s_dirty = s_dirty || now != s_tapping;
	s_tapping = now;
	if (s_bt)
		work();
	else if (gAppsUptimeMs - s_bt_ms > 3000u)
		bt_again();
	share();
	if (s_unsaved && gAppsUptimeMs - s_draw_ms > 1000u)
		save();
	if (s_phase == P_FIND && !s_heard && gAppsUptimeMs - s_since < 400u && !s_full)
		return APPS_STAY;                    /* see connect() */
	u32 wait = s_phase == P_SYNC ? 400u : s_dirty ? 50u : 1000u;
	if (s_full || gAppsUptimeMs - s_draw_ms >= wait) {
		if (s_full) {
			UI_TitleBar("MESH LINK", APP_VERSION);
			ST7735S_FillRect(0, 11, 128, 117, COLOR_BG);
			memset(s_there, 0, sizeof s_there);
		}
		s_dirty = s_full = false;
		s_draw_ms = gAppsUptimeMs;
		if (s_view == V_LIST)
			list_page();
		else if (s_view == V_PIN)
			pin_page();
		else if (s_view == V_TEST)
			test_page();
		else if (s_view == V_HELP)
			help_page();
		else if (s_view == V_ABOUT)
			about_page();
		else if (s_view == V_TO)
			to_page();
		else if (s_view == V_WRITE)
			write_page();
		else
			main_page();
	}
	return APPS_STAY;
}

USER_APP("MESH LINK", enter, key, tick, leave,
         "STAYS CONNECTED TO A\n"
         "MESHTASTIC NODE WHILE\n"
         "OTHER APPS ARE OPEN\n"
         "MENU  CONNECT, WRITE\n"
         "UP/DN SELECT, SCROLL\n"
         "EXIT  RUN IN BACKGRND\n"
         "9     DISCONNECT,\n"
         "      THEN EXIT: STOP\n"
         "1     BEEP ON/OFF\n"
         "2     AUTO START\n"
         "*  PIN  =  KEY HELP");
