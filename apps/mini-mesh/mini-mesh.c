/* MINI MESH 1.3: the screens for a Meshtastic node: messages, conversations, all nodes it knows, a compass to each, writing. The link to
 * the node is MESH LINK's (from 0.4 on), an app that stays running in the background: it is chosen and paired with there. This one has no
 * Bluetooth of its own. It reads the nodes and the messages where MESH LINK keeps them (Door_t), and asks it to send. So what came while
 * other apps were open is here at once, and leaving this app ends nothing.
 *
 * Meshtastic(R) is a registered trademark of Meshtastic LLC. This is not affiliated with or endorsed by the Meshtastic project. */
#include "app/userapp.h"
#include "board.h"
#include "driver/gpio.h"
#include "ui/font.h"
#include "ui/textentry.h"

#define APP_VERSION "1.3"
#define APP_NEEDS "APP_AtBoot"           /* a system that has apps that stay running */

void *malloc(size_t n);
void free(void *p);
typedef uint32_t u32;

/* ------------------------------------------------------------------ MESH LINK's side, as mesh-link.c has it */
#define NODES   146
#define TEXT    200                      /* of a message */
#define NAME_N  18                       /* of a node's name */
#define TO_ALL  0xFFFFFFFFu
#define COLS    21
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

/*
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
#define STORE_END 8960u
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
/* From rev 3 an Ask_t whose check has OP in it too is not a text: ch says what. id is then 1: done, 0: not */
#define OP 0x00504F00u
enum { OP_FAV = 1, OP_NO_FAV, OP_AGAIN, OP_CLEAR, OP_CALL, OP_TRACE };    /* to: the node; read its settings again; to, n: a conversation's messages, n 255 all; try the link again */

enum { P_OFF, P_LOOK, P_CONNECT, P_FIND, P_PAIR, P_SYNC, P_READY, P_WAIT, P_STOP };   /* how far */
#ifndef MESH_DOOR
#define MESH_DOOR ((const volatile Door_t *)0x9000u)     /* map.h MAP_RES_RAM */
#endif
#define D ((Door_t *)MESH_DOOR)

/* ------------------------------------------------------------------ state */
#define LATELY 16
#define QUICK  8
typedef struct {
	uint16_t strip[128 * 8];                 /* the part of the picture that is being made */
	Ask_t    ask;                            /* its text goes on in room */
	char     room[TEXT];
	char     edit[TEXT + 1];                 /* being typed; kept when left with EXIT */
	char     quick[QUICK][32], one[32];      /* the quick replies; the one that is being changed */
	u32      order[NODES];                   /* the list of all nodes, as sorted() last put it: their numbers */
	int8_t   dot[NODES][2];                  /* where each node is from ours, 42 the scope's edge; 127 no place */
	uint8_t  air[74];                        /* packets heard over the air, in steps of 10 s, newest last */
	u32      wrote[LATELY], direct[LATELY];  /* who wrote lately, newest first; with whom there are direct messages */
} Work_t;
enum { V_MAIN, V_TO, V_WRITE, V_FIX, V_NODES, V_NODE, V_LOOK, V_ABOUT, V_CHATS, V_QUICK, V_TRACE, V_HELP };

static Work_t *W;
static struct { uint8_t look, order; } s_keep;
enum { BY_HEARD, BY_NAME, BY_MILES, BY_HOPS, BY_SIGNAL, ORDERS };     /* order: the list of all nodes, key 0 there */
static uint8_t s_view, s_back, s_nodes, s_msgs, s_phase = P_OFF;
static uint8_t s_unsaved;                /* 1 the look, 2 the quick replies */
static bool    s_dirty, s_full, s_link;       /* s_link: MESH LINK is running */
static uint16_t s_scroll;
static u32     s_draw_ms, s_change, s_me;
static uint8_t s_slot, s_editing;        /* the quick reply picked; 1 to QUICK: it is being changed */
static uint8_t s_from;                   /* the page to go back to from them */
static u32     s_want, s_want_ms;        /* the way to this node is still to be asked for; when it was last tried */
static uint8_t s_line;                   /* the way's first line shown */
static uint8_t s_asked;                  /* 1: a text typed is at the door, 2: something else, 3: a quick reply */
static const char *s_note;
static u32     s_note_ms;
static u32     s_zero_ms;                /* when 0 was pressed once, else 0 */
static uint8_t s_zero_n, s_help, s_help_from;    /* the messages there were then; the page of keys, the view it was asked in */
static TextEntry_t s_te;
static uint8_t  s_chans;                 /* the channels in use, a bit each */
static uint16_t s_pick;                  /* in the list of whom to write to */
static u32      s_to_num;
static uint8_t  s_to_ch, s_wrote_n, s_direct_n;
static Fix_t    s_fix;                   /* the node's; s_fix.utc was right at s_fix_at */
static u32      s_fix_at;
static uint8_t  s_batt, s_gps;           /* percent, over 100 on outside power, 255 not known; 1 off, 2 on, 3 none in it, 0 not known */
static uint16_t s_volt;                  /* 1/100 V, 0 not known */
static bool     s_fixed, s_exact;        /* its place is one set by hand; the time is its own answer */
static uint8_t  s_rough;                 /* its place is a rounded one: to this many bits */
static u32      s_look;                  /* the node picked in the list of all */
static u32      s_read_ms;               /* when its settings were last read */
static u32      s_new_id, s_new_ms;      /* the newest message */
static u32      s_air_n;

/* ------------------------------------------------------------------ letters and pictures (made by gen.py) */
/* the system's 5 x 7 letters: a byte a column, bit 0 on top; the second table in the order of FONT_Index */
static const uint8_t F5[320] = {
	0, 0, 0, 0, 0, 0, 0, 95, 0, 0, 0, 7, 0, 7, 0, 20, 127, 20, 127, 20,
	36, 42, 127, 42, 18, 35, 19, 8, 100, 98, 54, 73, 85, 34, 80, 0, 5, 3, 0, 0,
	0, 28, 34, 65, 0, 0, 65, 34, 28, 0, 20, 8, 62, 8, 20, 8, 8, 62, 8, 8,
	0, 80, 48, 0, 0, 8, 8, 8, 8, 8, 0, 96, 96, 0, 0, 32, 16, 8, 4, 2,
	62, 81, 73, 69, 62, 0, 66, 127, 64, 0, 66, 97, 81, 73, 70, 33, 65, 69, 75, 49,
	24, 20, 18, 127, 16, 39, 69, 69, 69, 57, 60, 74, 73, 73, 48, 1, 113, 9, 5, 3,
	54, 73, 73, 73, 54, 6, 73, 73, 41, 30, 0, 54, 54, 0, 0, 0, 86, 54, 0, 0,
	8, 20, 34, 65, 0, 20, 20, 20, 20, 20, 0, 65, 34, 20, 8, 2, 1, 81, 9, 6,
	50, 73, 121, 65, 62, 126, 17, 17, 17, 126, 127, 73, 73, 73, 54, 62, 65, 65, 65, 34,
	127, 65, 65, 34, 28, 127, 73, 73, 73, 65, 127, 9, 9, 9, 1, 62, 65, 73, 73, 122,
	127, 8, 8, 8, 127, 0, 65, 127, 65, 0, 32, 64, 65, 63, 1, 127, 8, 20, 34, 65,
	127, 64, 64, 64, 64, 127, 2, 12, 2, 127, 127, 4, 8, 16, 127, 62, 65, 65, 65, 62,
	127, 9, 9, 9, 6, 62, 65, 81, 33, 94, 127, 9, 25, 41, 70, 70, 73, 73, 73, 49,
	1, 1, 127, 1, 1, 63, 64, 64, 64, 63, 31, 32, 64, 32, 31, 63, 64, 56, 64, 63,
	99, 20, 8, 20, 99, 7, 8, 112, 8, 7, 97, 81, 73, 69, 67, 0, 127, 65, 65, 0,
	2, 4, 8, 16, 32, 0, 65, 65, 127, 0, 4, 2, 1, 2, 4, 64, 64, 64, 64, 64
};
static const uint8_t F5L[420] = {
	120, 21, 22, 20, 120, 120, 20, 22, 21, 120, 120, 22, 21, 22, 120, 122, 21, 21, 22, 121,
	120, 21, 20, 21, 120, 112, 42, 37, 42, 112, 126, 9, 127, 73, 73, 14, 81, 49, 17, 10,
	124, 85, 86, 84, 68, 124, 84, 86, 85, 68, 124, 86, 85, 86, 68, 124, 85, 84, 85, 68,
	0, 69, 126, 68, 0, 0, 72, 122, 73, 0, 0, 70, 125, 70, 0, 0, 69, 124, 69, 0,
	127, 73, 73, 34, 28, 126, 9, 17, 34, 125, 56, 69, 70, 68, 56, 56, 68, 70, 69, 56,
	56, 70, 69, 70, 56, 58, 69, 69, 70, 57, 56, 69, 68, 69, 56, 34, 20, 8, 20, 34,
	62, 97, 93, 67, 62, 60, 65, 66, 64, 60, 60, 64, 66, 65, 60, 60, 66, 65, 66, 60,
	60, 65, 64, 65, 60, 12, 16, 98, 17, 12, 127, 18, 18, 18, 12, 126, 1, 73, 86, 32,
	62, 9, 9, 73, 126, 56, 68, 70, 69, 68, 56, 69, 70, 69, 68, 124, 69, 70, 69, 56,
	63, 37, 37, 101, 97, 124, 85, 86, 85, 68, 127, 68, 66, 64, 64, 124, 8, 18, 33, 124,
	124, 9, 18, 33, 124, 124, 21, 22, 53, 72, 72, 84, 86, 85, 36, 72, 85, 86, 85, 36,
	4, 5, 126, 5, 4, 56, 66, 69, 66, 56, 68, 100, 86, 77, 68, 68, 100, 85, 76, 68,
	68, 101, 86, 77, 68, 126, 17, 17, 17, 126, 127, 73, 73, 73, 49, 127, 73, 73, 73, 54,
	127, 1, 1, 1, 1, 96, 62, 33, 63, 96, 127, 73, 73, 73, 65, 99, 20, 127, 20, 99,
	34, 65, 73, 73, 54, 127, 16, 8, 4, 127, 126, 17, 9, 5, 126, 127, 8, 20, 34, 65,
	64, 62, 1, 1, 127, 127, 2, 12, 2, 127, 127, 8, 8, 8, 127, 62, 65, 65, 65, 62,
	127, 1, 1, 1, 127, 127, 9, 9, 9, 6, 62, 65, 65, 65, 34, 1, 1, 127, 1, 1,
	39, 72, 72, 72, 63, 28, 34, 127, 34, 28, 99, 20, 8, 20, 99, 63, 32, 32, 63, 96,
	7, 8, 8, 8, 127, 127, 64, 127, 64, 127, 63, 32, 63, 32, 96, 1, 127, 72, 72, 48,
	127, 72, 48, 0, 127, 127, 72, 72, 72, 48, 34, 73, 73, 73, 62, 127, 8, 62, 65, 62,
	70, 41, 25, 9, 127, 56, 69, 86, 85, 48, 0, 68, 125, 68, 0, 18, 85, 53, 21, 9
};
/* and the small ones (made by small.py): a to z, then as the second table; the last row is below the line */
static const uint8_t SMALL[550] = {
	32, 84, 84, 84, 120, 127, 40, 68, 68, 56, 56, 68, 68, 68, 40, 56, 68, 68, 40, 127, 56, 84, 84, 84, 24,
	0, 8, 126, 9, 2, 24, 164, 164, 156, 120, 127, 8, 4, 4, 120, 0, 68, 125, 64, 0, 64, 128, 132, 125, 0,
	127, 16, 40, 68, 0, 0, 65, 127, 64, 0, 124, 4, 120, 4, 120, 124, 8, 4, 4, 120, 56, 68, 68, 68, 56,
	252, 24, 36, 36, 24, 24, 36, 36, 24, 252, 124, 8, 4, 4, 8, 72, 84, 84, 84, 36, 4, 4, 63, 68, 36,
	60, 64, 64, 32, 124, 28, 32, 64, 32, 28, 60, 64, 48, 64, 60, 68, 40, 16, 40, 68, 76, 144, 144, 144, 124,
	68, 100, 84, 76, 68, 32, 85, 86, 84, 120, 32, 84, 86, 85, 120, 32, 86, 85, 86, 120, 34, 85, 86, 85, 120,
	32, 85, 84, 85, 120, 32, 85, 86, 85, 120, 52, 84, 124, 84, 88, 56, 68, 196, 68, 40, 56, 85, 86, 84, 24,
	56, 84, 86, 85, 24, 56, 86, 85, 86, 24, 56, 85, 84, 85, 24, 0, 69, 126, 64, 0, 0, 68, 126, 65, 0,
	0, 70, 125, 66, 0, 0, 69, 124, 65, 0, 48, 74, 76, 78, 60, 126, 9, 6, 5, 120, 56, 69, 70, 68, 56,
	56, 68, 70, 69, 56, 56, 70, 69, 70, 56, 58, 69, 70, 69, 56, 56, 69, 68, 69, 56, 8, 8, 42, 8, 8,
	120, 100, 84, 76, 60, 60, 65, 66, 32, 124, 60, 64, 66, 33, 124, 60, 66, 65, 34, 124, 60, 65, 64, 33, 124,
	76, 144, 146, 145, 124, 127, 36, 36, 36, 24, 76, 145, 144, 145, 124, 32, 84, 84, 212, 248, 56, 68, 70, 69, 40,
	56, 69, 70, 69, 40, 48, 72, 72, 127, 3, 56, 84, 212, 212, 24, 56, 85, 86, 85, 24, 0, 81, 127, 68, 0,
	124, 8, 6, 5, 120, 124, 9, 6, 5, 120, 124, 9, 6, 5, 8, 72, 84, 86, 85, 36, 72, 85, 86, 85, 36,
	4, 63, 68, 64, 3, 60, 65, 66, 33, 124, 68, 100, 86, 77, 68, 68, 100, 85, 76, 68, 68, 101, 86, 77, 68,
	32, 84, 84, 84, 120, 60, 74, 74, 74, 49, 124, 84, 84, 84, 40, 124, 4, 4, 4, 4, 192, 120, 68, 124, 192,
	56, 84, 84, 84, 24, 108, 16, 124, 16, 108, 68, 84, 84, 84, 40, 124, 32, 16, 8, 124, 124, 33, 18, 9, 124,
	124, 16, 16, 40, 68, 64, 56, 4, 4, 124, 124, 8, 16, 8, 124, 124, 16, 16, 16, 124, 56, 68, 68, 68, 56,
	124, 4, 4, 4, 124, 252, 24, 36, 36, 24, 56, 68, 68, 68, 68, 4, 4, 124, 4, 4, 76, 144, 144, 144, 124,
	24, 36, 252, 36, 24, 68, 40, 16, 40, 68, 124, 64, 64, 124, 192, 12, 16, 16, 16, 124, 124, 64, 124, 64, 124,
	124, 64, 124, 64, 252, 4, 124, 80, 80, 32, 124, 80, 32, 0, 124, 124, 80, 80, 80, 32, 68, 84, 84, 84, 56,
	124, 16, 56, 68, 56, 72, 52, 20, 20, 124, 24, 165, 166, 157, 120, 0, 68, 124, 64, 0, 72, 84, 212, 84, 36
};
/* a to z large: 13 rows, the last two below the line */
static const uint8_t LITTLE[338] = {
	0, 0, 0, 60, 102, 3, 63, 99, 195, 199, 115, 0, 0, 192, 192, 192, 220, 230, 195, 195, 195, 195, 230, 220, 0, 0,
	0, 0, 0, 60, 102, 195, 192, 192, 195, 102, 60, 0, 0, 3, 3, 3, 59, 103, 195, 195, 195, 195, 103, 59, 0, 0,
	0, 0, 0, 60, 102, 195, 255, 192, 192, 99, 62, 0, 0, 30, 51, 48, 252, 48, 48, 48, 48, 48, 48, 48, 0, 0,
	0, 0, 0, 59, 103, 195, 195, 195, 103, 59, 3, 102, 60, 192, 192, 192, 220, 230, 195, 195, 195, 195, 195, 195, 0, 0,
	24, 24, 0, 56, 24, 24, 24, 24, 24, 24, 126, 0, 0, 6, 6, 0, 14, 6, 6, 6, 6, 6, 6, 6, 102, 60,
	192, 192, 192, 198, 204, 216, 240, 216, 204, 198, 195, 0, 0, 56, 24, 24, 24, 24, 24, 24, 24, 24, 24, 126, 0, 0,
	0, 0, 0, 218, 255, 219, 219, 219, 219, 219, 219, 0, 0, 0, 0, 0, 220, 230, 195, 195, 195, 195, 195, 195, 0, 0,
	0, 0, 0, 60, 102, 195, 195, 195, 195, 102, 60, 0, 0, 0, 0, 0, 220, 230, 195, 195, 195, 230, 220, 192, 192, 192,
	0, 0, 0, 59, 103, 195, 195, 195, 103, 59, 3, 3, 3, 0, 0, 0, 222, 243, 224, 192, 192, 192, 192, 192, 0, 0,
	0, 0, 0, 126, 195, 192, 124, 30, 3, 195, 126, 0, 0, 48, 48, 48, 252, 48, 48, 48, 48, 48, 51, 30, 0, 0,
	0, 0, 0, 195, 195, 195, 195, 195, 195, 103, 59, 0, 0, 0, 0, 0, 195, 195, 195, 102, 102, 60, 60, 24, 0, 0,
	0, 0, 0, 195, 195, 219, 219, 219, 255, 126, 102, 0, 0, 0, 0, 0, 195, 102, 60, 24, 24, 60, 102, 195, 0, 0,
	0, 0, 0, 195, 195, 195, 195, 103, 59, 3, 3, 102, 60, 0, 0, 0, 255, 6, 12, 24, 48, 96, 192, 255, 0, 0
};
/* the 9 x 12 letters, and the smooth digits as runs: 4 bits of cover, 4 of length - 1 */
static const uint8_t LET[704] = {
	0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 24, 24, 24, 24, 24, 24, 24, 0, 0, 24, 24,
	102, 102, 102, 36, 0, 0, 0, 0, 0, 0, 0, 36, 36, 126, 36, 36, 36, 126, 36, 36, 0, 0,
	16, 60, 82, 80, 48, 28, 18, 18, 82, 60, 16, 98, 148, 148, 104, 8, 16, 32, 44, 82, 82, 140,
	56, 108, 108, 56, 48, 90, 206, 204, 204, 118, 0, 24, 24, 24, 16, 0, 0, 0, 0, 0, 0, 0,
	12, 24, 48, 48, 48, 48, 48, 48, 48, 24, 12, 96, 48, 24, 24, 24, 24, 24, 24, 24, 48, 96,
	0, 0, 16, 84, 56, 124, 56, 84, 16, 0, 0, 0, 0, 24, 24, 24, 126, 24, 24, 24, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 24, 24, 16, 32, 0, 0, 0, 0, 0, 126, 0, 0, 0, 0, 0,
	0, 0, 0, 0, 0, 0, 0, 0, 0, 24, 24, 2, 6, 4, 12, 8, 24, 16, 48, 32, 96, 64,
	60, 102, 195, 199, 203, 211, 227, 195, 195, 102, 60, 24, 56, 88, 24, 24, 24, 24, 24, 24, 24, 126,
	60, 102, 195, 3, 6, 12, 24, 48, 96, 192, 255, 60, 102, 195, 3, 6, 28, 6, 3, 195, 102, 60,
	6, 14, 30, 54, 102, 198, 198, 255, 6, 6, 6, 255, 192, 192, 192, 252, 198, 3, 3, 195, 102, 60,
	28, 48, 96, 192, 252, 198, 195, 195, 195, 102, 60, 255, 3, 6, 12, 12, 24, 24, 48, 48, 96, 96,
	60, 102, 195, 195, 102, 60, 102, 195, 195, 102, 60, 60, 102, 195, 195, 195, 99, 63, 3, 6, 12, 56,
	0, 0, 24, 24, 0, 0, 0, 24, 24, 0, 0, 0, 0, 24, 24, 0, 0, 0, 24, 24, 16, 32,
	0, 2, 6, 12, 24, 48, 24, 12, 6, 2, 0, 0, 0, 0, 126, 0, 0, 0, 126, 0, 0, 0,
	0, 64, 96, 48, 24, 12, 24, 48, 96, 64, 0, 60, 102, 195, 3, 6, 12, 24, 24, 0, 24, 24,
	60, 102, 195, 195, 219, 219, 219, 222, 192, 102, 60, 24, 60, 102, 195, 195, 195, 255, 195, 195, 195, 195,
	252, 198, 195, 195, 198, 252, 198, 195, 195, 198, 252, 60, 102, 195, 192, 192, 192, 192, 192, 195, 102, 60,
	248, 204, 198, 195, 195, 195, 195, 195, 198, 204, 248, 255, 192, 192, 192, 192, 252, 192, 192, 192, 192, 255,
	255, 192, 192, 192, 192, 252, 192, 192, 192, 192, 192, 60, 102, 195, 192, 192, 207, 195, 195, 195, 103, 59,
	195, 195, 195, 195, 195, 255, 195, 195, 195, 195, 195, 126, 24, 24, 24, 24, 24, 24, 24, 24, 24, 126,
	31, 6, 6, 6, 6, 6, 6, 6, 198, 108, 56, 195, 198, 204, 216, 240, 224, 240, 216, 204, 198, 195,
	192, 192, 192, 192, 192, 192, 192, 192, 192, 192, 255, 195, 231, 255, 219, 219, 195, 195, 195, 195, 195, 195,
	195, 227, 227, 211, 211, 203, 203, 199, 199, 195, 195, 60, 102, 195, 195, 195, 195, 195, 195, 195, 102, 60,
	252, 198, 195, 195, 195, 198, 252, 192, 192, 192, 192, 60, 102, 195, 195, 195, 195, 195, 203, 207, 102, 59,
	252, 198, 195, 195, 198, 252, 216, 204, 198, 195, 195, 60, 102, 195, 192, 96, 60, 6, 3, 195, 102, 60,
	255, 24, 24, 24, 24, 24, 24, 24, 24, 24, 24, 195, 195, 195, 195, 195, 195, 195, 195, 195, 102, 60,
	195, 195, 195, 195, 195, 195, 195, 102, 102, 60, 24, 195, 195, 195, 195, 195, 219, 219, 219, 255, 231, 195,
	195, 195, 102, 102, 60, 24, 60, 102, 102, 195, 195, 195, 195, 102, 102, 60, 24, 24, 24, 24, 24, 24,
	255, 3, 6, 12, 24, 24, 48, 96, 192, 192, 255, 60, 48, 48, 48, 48, 48, 48, 48, 48, 48, 60,
	64, 96, 32, 48, 16, 24, 8, 12, 4, 6, 2, 60, 12, 12, 12, 12, 12, 12, 12, 12, 12, 60,
	24, 60, 102, 195, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 255
};
static const uint16_t DIG_AT[13] = {
	0, 139, 227, 330, 450, 561, 671, 821, 896, 1043, 1182, 1206, 1232
};
static const uint8_t DIG[1291] = {
	15, 0, 16, 128, 192, 225, 192, 112, 16, 4, 64, 224, 245, 208, 32, 2, 32, 224, 242, 176, 192, 242, 208, 16,
	1, 160, 241, 208, 32, 1, 48, 224, 241, 112, 0, 16, 242, 64, 3, 96, 241, 208, 0, 96, 241, 208, 4, 16,
	242, 48, 112, 241, 144, 5, 176, 241, 80, 144, 241, 112, 5, 160, 241, 112, 176, 241, 96, 5, 144, 241, 128, 176,
	241, 96, 5, 144, 241, 145, 241, 112, 5, 160, 241, 112, 128, 241, 144, 5, 176, 241, 80, 96, 241, 208, 4, 16,
	242, 48, 32, 242, 48, 3, 96, 241, 224, 1, 160, 241, 208, 32, 1, 48, 224, 241, 128, 1, 32, 224, 242, 176,
	192, 242, 208, 16, 2, 64, 224, 245, 208, 32, 4, 16, 128, 208, 225, 192, 112, 16, 2, 15, 2, 16, 160, 242,
	96, 6, 64, 224, 243, 96, 5, 128, 242, 224, 241, 96, 5, 224, 240, 224, 80, 176, 241, 96, 5, 224, 192, 32,
	0, 176, 241, 96, 5, 112, 2, 176, 241, 96, 9, 176, 241, 96, 9, 176, 241, 96, 9, 176, 241, 96, 9, 176,
	241, 96, 9, 176, 241, 96, 9, 176, 241, 96, 9, 176, 241, 96, 9, 176, 241, 96, 9, 176, 241, 96, 9, 176,
	241, 96, 9, 176, 241, 96, 9, 176, 241, 96, 2, 15, 1, 80, 160, 208, 224, 192, 160, 48, 4, 16, 176, 246,
	128, 3, 144, 242, 176, 144, 192, 242, 96, 1, 32, 242, 48, 2, 112, 241, 224, 1, 80, 241, 160, 4, 224, 241,
	32, 0, 64, 129, 64, 4, 192, 241, 48, 8, 16, 224, 241, 16, 8, 128, 241, 160, 8, 80, 241, 224, 32, 7,
	64, 242, 80, 7, 64, 224, 241, 112, 7, 64, 224, 241, 112, 7, 64, 224, 241, 128, 7, 64, 224, 241, 144, 7,
	64, 224, 241, 144, 7, 48, 224, 242, 150, 80, 0, 112, 250, 112, 0, 112, 250, 112, 15, 0, 48, 160, 192, 224,
	208, 160, 80, 5, 144, 246, 192, 16, 2, 128, 242, 192, 144, 176, 242, 160, 1, 16, 242, 80, 2, 64, 242, 32,
	0, 64, 225, 176, 4, 176, 241, 80, 9, 176, 241, 80, 8, 48, 241, 224, 16, 4, 16, 96, 112, 144, 242, 80,
	5, 48, 243, 176, 32, 6, 48, 244, 208, 64, 8, 48, 144, 242, 64, 9, 128, 241, 192, 9, 64, 242, 0, 144,
	241, 128, 4, 80, 241, 224, 0, 96, 241, 224, 64, 2, 32, 208, 241, 160, 0, 16, 192, 242, 192, 160, 176, 242,
	224, 48, 1, 32, 192, 246, 224, 64, 4, 80, 160, 208, 224, 208, 176, 112, 16, 2, 15, 4, 160, 242, 128, 7,
	64, 243, 128, 7, 208, 243, 128, 6, 112, 241, 208, 241, 128, 5, 32, 224, 240, 208, 96, 241, 128, 5, 176, 241,
	64, 96, 241, 128, 4, 80, 241, 160, 0, 96, 241, 128, 3, 16, 208, 240, 224, 32, 0, 96, 241, 128, 3, 128,
	241, 112, 1, 96, 241, 128, 2, 48, 241, 208, 2, 96, 241, 128, 2, 192, 241, 64, 2, 96, 241, 128, 1, 96,
	241, 160, 3, 96, 241, 128, 1, 176, 251, 192, 176, 251, 192, 96, 150, 176, 241, 192, 144, 112, 7, 112, 241, 128,
	9, 112, 241, 128, 9, 112, 241, 128, 1, 14, 48, 249, 2, 64, 249, 2, 96, 241, 192, 150, 2, 112, 241, 80,
	9, 144, 241, 64, 9, 160, 241, 32, 9, 192, 241, 32, 144, 192, 224, 192, 128, 16, 3, 208, 241, 224, 244, 208,
	48, 2, 242, 224, 160, 112, 160, 242, 192, 2, 48, 80, 112, 32, 2, 48, 224, 241, 96, 9, 112, 241, 144, 9,
	64, 241, 192, 1, 17, 5, 64, 241, 176, 0, 64, 241, 192, 4, 128, 241, 144, 1, 242, 96, 2, 48, 224, 241,
	64, 1, 112, 242, 192, 144, 176, 242, 160, 3, 144, 246, 160, 16, 4, 48, 160, 192, 224, 208, 160, 80, 3, 15,
	0, 16, 112, 192, 225, 176, 112, 16, 4, 32, 208, 245, 208, 48, 2, 16, 208, 242, 208, 192, 242, 208, 16, 1,
	128, 241, 208, 32, 1, 32, 208, 241, 128, 0, 16, 224, 241, 32, 3, 64, 193, 160, 0, 80, 241, 176, 9, 112,
	241, 112, 16, 112, 192, 224, 208, 160, 32, 2, 144, 241, 96, 192, 244, 224, 96, 1, 176, 241, 208, 240, 192, 112,
	128, 208, 242, 32, 0, 192, 242, 144, 2, 16, 192, 241, 160, 0, 176, 241, 208, 4, 48, 241, 224, 0, 160, 241,
	160, 5, 224, 241, 16, 112, 241, 160, 5, 242, 0, 48, 241, 224, 16, 3, 64, 241, 208, 1, 192, 241, 160, 2,
	32, 208, 241, 128, 1, 48, 242, 208, 144, 160, 224, 241, 208, 16, 2, 80, 224, 245, 192, 48, 4, 32, 128, 176,
	224, 208, 176, 112, 3, 14, 250, 208, 1, 250, 208, 1, 151, 192, 241, 192, 9, 192, 241, 112, 8, 64, 241, 224,
	16, 8, 176, 241, 112, 8, 64, 241, 224, 16, 8, 176, 241, 128, 8, 48, 241, 224, 16, 8, 176, 241, 128, 8,
	48, 242, 16, 8, 160, 241, 144, 8, 48, 242, 32, 8, 160, 241, 144, 8, 32, 242, 32, 8, 144, 241, 144, 8,
	32, 242, 32, 8, 144, 241, 160, 7, 15, 0, 48, 160, 192, 224, 208, 176, 96, 5, 144, 246, 192, 16, 2, 112,
	242, 176, 128, 144, 224, 241, 176, 2, 208, 241, 112, 2, 32, 224, 241, 48, 0, 32, 242, 4, 160, 241, 96, 0,
	16, 242, 4, 160, 241, 96, 1, 176, 241, 96, 2, 32, 224, 240, 224, 16, 1, 32, 208, 241, 144, 96, 128, 224,
	241, 96, 3, 16, 160, 244, 208, 48, 3, 16, 176, 246, 208, 64, 1, 16, 208, 241, 176, 48, 16, 32, 128, 242,
	64, 0, 112, 241, 192, 4, 128, 241, 192, 0, 160, 241, 112, 4, 32, 242, 16, 160, 241, 128, 4, 48, 242, 16,
	112, 241, 224, 32, 3, 176, 241, 192, 0, 16, 208, 241, 224, 144, 112, 128, 208, 242, 80, 1, 32, 208, 246, 224,
	96, 4, 80, 160, 208, 224, 208, 176, 128, 16, 2, 15, 0, 64, 160, 192, 224, 192, 160, 64, 4, 16, 160, 246,
	144, 3, 144, 242, 192, 144, 192, 242, 128, 1, 48, 242, 96, 2, 96, 242, 32, 0, 112, 241, 160, 4, 160, 241,
	128, 0, 160, 241, 80, 4, 80, 241, 192, 0, 176, 241, 80, 4, 80, 242, 0, 128, 241, 128, 4, 144, 242, 16,
	80, 242, 48, 2, 64, 243, 32, 0, 192, 242, 144, 112, 144, 240, 225, 241, 16, 0, 32, 208, 244, 224, 64, 241,
	224, 2, 16, 128, 192, 224, 208, 144, 32, 16, 241, 192, 9, 80, 241, 160, 0, 96, 193, 112, 4, 176, 241, 80,
	0, 48, 242, 64, 2, 144, 241, 208, 2, 160, 242, 192, 176, 224, 242, 64, 2, 16, 176, 246, 96, 5, 80, 176,
	208, 240, 208, 144, 32, 3, 15, 15, 15, 15, 15, 15, 10, 48, 160, 128, 16, 2, 208, 241, 128, 2, 242, 144,
	2, 96, 224, 192, 32, 0, 15, 15, 15, 15, 15, 15, 15, 15, 13, 48, 134, 64, 4, 80, 246, 112, 4, 80,
	246, 112, 15, 15, 15, 15, 15, 6, 15, 15, 15, 15, 15, 8, 32, 161, 64, 9, 64, 241, 96, 9, 64, 241,
	96, 9, 64, 241, 96, 9, 64, 241, 96, 5, 192, 250, 1, 192, 250, 1, 96, 114, 144, 241, 160, 115, 5, 64,
	241, 96, 9, 64, 241, 96, 9, 64, 241, 96, 9, 64, 241, 96, 9, 16, 33, 16, 4
};
/* 4 x 7 ones for the circles, four bits a row */
static const uint8_t N4[144] = {
	105, 155, 217, 96, 38, 34, 34, 112, 105, 18, 72, 240, 225, 22, 17, 224, 153, 241, 17, 16,
	248, 142, 17, 224, 104, 142, 153, 96, 241, 18, 36, 64, 105, 150, 153, 96, 105, 151, 17, 96,
	105, 159, 153, 144, 233, 158, 153, 224, 105, 136, 137, 96, 233, 153, 153, 224, 248, 142, 136, 240,
	248, 142, 136, 128, 120, 139, 153, 96, 153, 159, 153, 144, 114, 34, 34, 112, 17, 17, 153, 96,
	154, 204, 169, 144, 136, 136, 136, 240, 159, 249, 153, 144, 157, 219, 185, 144, 105, 153, 153, 96,
	233, 158, 136, 128, 105, 153, 155, 112, 233, 158, 169, 144, 120, 134, 17, 224, 114, 34, 34, 32,
	153, 153, 153, 96, 153, 153, 150, 96, 153, 153, 255, 144, 153, 150, 153, 144, 153, 151, 17, 96,
	241, 36, 72, 240
};

static bool    s_only;                   /* one conversation is shown: that of s_only_num, or of the channel if that is TO_ALL */
static u32     s_only_num, s_at_num;
static uint8_t s_only_ch, s_at_ch, s_chat;        /* s_chat: which one is picked in the list of them */
static bool    s_quick;                  /* a key was pressed: its picture doesn't wait */
static uint8_t s_strip = 15;             /* of the picture: the next strip to be made; 15: none */
static u32     s_open_ms;                /* when the newest message came, or was looked for */
static uint16_t s_most;                  /* how far the messages scroll */
#define PI 3.14159265f

static unsigned len_of(const char *s) { unsigned n = 0; while (s[n]) n++; return n; }
static u32 utc_now(void) { return s_fix.utc + (s_fix.ms + (gAppsUptimeMs - s_fix_at)) / 1000u; }
static void date_of(u32 days, int *y, int *m, int *d)
{
	u32 z = days + 719468u, era = z / 146097u, doe = z % 146097u;
	u32 yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u, doy = doe - (365u * yoe + yoe / 4u - yoe / 100u), mp = (5u * doy + 2u) / 153u;

	*d = (int)(doy - (153u * mp + 2u) / 5u + 1u);
	*m = (int)(mp < 10u ? mp + 3u : mp - 9u);
	*y = (int)(yoe + era * 400u) + (*m <= 2);
}
static u32 local_of(u32 t, bool *summer) /* the US rule: the second Sunday of March, 2:00, to the first of November, 2:00 summer time */
{
	int y, m, d;
	u32 l = t + (u32)((int32_t)s_fix.zone * 60), day = l / 86400u, sunday;

	*summer = false;
	if (!s_fix.us_dst)
		return l;
	date_of(day, &y, &m, &d);
	sunday = (u32)d + 6u - (day + 4u) % 7u;  /* 1970-01-01 was a Thursday. The date of this week's Saturday; its Sunday is 6 before */
	int sun = (int)sunday - 6;               /* the last Sunday, today too */
	if (m > 3 && m < 11)
		*summer = true;
	else if (m == 3)
		*summer = sun >= 8 && (sun > 14 || d > sun || l % 86400u >= 7200u);
	else if (m == 11)
		*summer = sun < 1 || (sun <= 7 && d == sun && l % 86400u < 3600u);
	return l + (*summer ? 3600u : 0u);
}

/* ------------------------------------------------------------------ what MESH LINK has. A pointer into it is good until this app returns */
static const Node_t *node_first(void) { return s_nodes ? (const Node_t *)(const void *)D->store : 0; }
static const Node_t *node_next(const Node_t *e)
{
	e = (const Node_t *)(const void *)((const uint8_t *)e + UP4(NODE_HEAD + (unsigned)e->short_n + e->name_n));
	return (const uint8_t *)e < D->store + D->low ? e : 0;
}
static const Node_t *node_of(u32 num)
{
	for (const Node_t *e = node_first(); e; e = node_next(e))
		if (e->num == num)
			return e;
	return 0;
}
static char *name_of_node(char *o, const Node_t *e)      /* up to NAME bytes and a 0 */
{
	memcpy(o, e->text + e->short_n, e->name_n);
	o[e->name_n] = 0;
	return o;
}
static Msg_t *msg_first(void) { return s_msgs ? (Msg_t *)(uintptr_t)(D->store + D->high) : 0; }     /* the newest */
static Msg_t *msg_next(const Msg_t *m)
{
	m = (const Msg_t *)(const void *)((const uint8_t *)m + MSG_SIZE(m->n));
	return (const uint8_t *)m < D->store + STORE_END ? (Msg_t *)(uintptr_t)m : 0;
}
static bool door(uint8_t what, u32 to, uint8_t n)        /* asks for something; false: something else is still at the door */
{
	if (!s_link || D->ask)
		return false;
	W->ask.to = to;
	W->ask.n = n;
	W->ask.ch = what;
	W->ask.check = DOOR ^ OP ^ to ^ n;
	s_asked = 2;
	D->ask = &W->ask;
	return true;
}
static void say(const char *t)          /* to s_to_num */
{
	unsigned n = len_of(t);

	if (!s_link || D->ask) {
		s_note = "TRY AGAIN";
		s_note_ms = gAppsUptimeMs;
		return;
	}
	if (s_only) {                            /* what was just said is to be seen */
		s_only_num = s_to_num;
		s_only_ch = s_to_ch;
	}
	W->ask.to = s_to_num;
	W->ask.ch = s_to_ch;
	W->ask.n = (uint8_t)n;
	memcpy((char *)&W->ask + __builtin_offsetof(Ask_t, text), t, n);
	W->ask.check = DOOR ^ s_to_num ^ n;
	s_asked = t == W->edit ? 1 : 3;
	D->ask = &W->ask;
}
/* ---- conversations: a channel, or one node and us */
static bool of(const Msg_t *m, u32 num, uint8_t ch) { return num == TO_ALL ? !m->direct && m->ch == ch : m->direct && m->from == num; }
static bool in_view(const Msg_t *m) { return !s_only || of(m, s_only_num, s_only_ch); }
static Msg_t *shown(int n)               /* the messages in view, 0 the newest */
{
	for (Msg_t *m = msg_first(); m; m = msg_next(m))
		if (in_view(m) && !n--)
			return m;
	return 0;
}
static int shown_n(void)
{
	int n = 0;

	for (const Msg_t *m = msg_first(); m; m = msg_next(m))
		n += in_view(m);
	return n;
}
static int unseen(void)
{
	int n = 0;

	for (const Msg_t *m = msg_first(); m; m = msg_next(m))
		n += !m->seen;
	return n;
}
static bool has(const u32 *list, unsigned n, u32 num)
{
	while (n--)
		if (*list++ == num)
			return true;
	return false;
}
static bool copy(void)                   /* every tick, before anything is looked at. false: MESH LINK isn't running */
{
	const Msg_t *m;
	uint8_t was = s_phase;

	s_link = D->magic == DOOR && D->rev >= 4 && gAppsUptimeMs - D->alive < 3000u && D->store && D->fix && D->chan;
	if (!s_link) {
		s_dirty = s_dirty || s_phase != P_OFF;
		s_phase = P_OFF;
		s_nodes = s_msgs = s_asked = 0;
		return false;
	}
	s_phase = D->phase;
	s_nodes = D->nodes;
	s_msgs = D->msgs;
	s_me = D->me;
	s_chans = D->chans;
	s_batt = D->batt;
	s_gps = D->gps;
	s_volt = D->volt;
	s_rough = D->rough;
	s_fixed = D->fixed;
	s_exact = D->exact;
	s_fix = *(const Fix_t *)D->fix;
	s_fix_at = D->fix_at;
	if (s_phase != was || s_change != D->change)
		s_dirty = true;
	s_change = D->change;
	if (s_asked && !D->ask) {                /* it was taken */
		if (s_asked == 1 && D->id)
			W->edit[0] = 0;
		else if (s_asked != 2 && !D->id) {
			s_note = s_asked == 1 ? "4 QUEUED, DRAFT SAVED" : "QUEUE FULL (4)";
			s_note_ms = gAppsUptimeMs;
		}
		else if (W->ask.ch == OP_TRACE && s_asked == 2 && D->id)
			s_want = 0;
		s_asked = 0;
		s_dirty = true;
	}
	m = msg_first();
	if (m && (m->id != s_new_id || m->ms != s_new_ms)) {
		s_new_id = m->id;
		s_new_ms = m->ms;
		s_dirty = true;
		if (in_view(m)) {
			s_scroll = 0;
			s_open_ms = gAppsUptimeMs;
		}
	}
	s_wrote_n = s_direct_n = 0;
	for (; m; m = msg_next(m)) {
		if (m->from == TO_ALL || m->from == s_me)
			continue;
		if (s_wrote_n < LATELY && !has(W->wrote, s_wrote_n, m->from))
			W->wrote[s_wrote_n++] = m->from;
		if (m->direct && s_direct_n < LATELY && !has(W->direct, s_direct_n, m->from))
			W->direct[s_direct_n++] = m->from;
	}
	return true;
}

/* ------------------------------------------------------------------ kept: how it looks */
#define KEEP_KEY 0x4D4D5331u             /* "MMS1" */
#define QUICK_KEY 0x4D4D5131u            /* "MMQ1": all of them, 256 bytes */
static void load(void)
{
	static const char *const FIRST[QUICK] = { "OK", "Yes", "No", "On my way", "Running late", "Got it, thanks", "Loud and clear", "Call me on the radio" };
	const StorageFeature_t *st = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1);
	struct { uint8_t addr[6], type, on : 1, look : 2; u32 pin; char name[20]; } old;     /* 0.9's: the look chosen there, once */

	if (W && (!st || st->load(QUICK_KEY, W->quick, sizeof W->quick) != sizeof W->quick))
		for (int i = 0; i < QUICK; i++) {
			memset(W->quick[i], 0, sizeof W->quick[i]);
			Put(W->quick[i], FIRST[i]);
		}
	for (int i = 0; W && i < QUICK; i++)
		W->quick[i][sizeof W->quick[i] - 1] = 0;
	if (!st)
		return;
	s_keep.order = 0;                        /* 1.1 and before kept only the look, one byte */
	if (!st->load(KEEP_KEY, &s_keep, sizeof s_keep))
		s_keep.look = st->load(0x4D534831u, &old, sizeof old) == sizeof old ? old.look : 0;
	if (s_keep.look > 2u)
		s_keep.look = 0;
	if (s_keep.order >= ORDERS)
		s_keep.order = 0;
}
static void save(void)                   /* one at most every 5 s: tried again from tick */
{
	const StorageFeature_t *st = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1);

	if (!st)
		s_unsaved = 0;
	else if (s_unsaved & 2u) {
		if (W && st->save(QUICK_KEY, W->quick, sizeof W->quick) == sizeof W->quick)
			s_unsaved &= (uint8_t)~2u;
	} else if (s_unsaved && st->save(KEEP_KEY, &s_keep, sizeof s_keep) == sizeof s_keep)
		s_unsaved = 0;
}

/* ------------------------------------------------------------------ the app */
static void enter(void)
{
	void *held[8];
	unsigned n = 0;

	/* the first memory malloc gives is the Bluetooth heap's, which has little to spare beside MESH LINK (it is below 0x10000): that is
	 * held until malloc goes on to the other heap, then given back */
	while (n < 8u && (W = (Work_t *)malloc(sizeof *W)) != 0 && (uintptr_t)W < 0x10000u)
		held[n++] = W;
	if ((!W || n == 8u) && n)
		W = (Work_t *)held[--n];
	while (n)
		free(held[--n]);
	if (W)
		memset(W, 0, sizeof *W);
	load();
	s_full = s_dirty = true;
	s_view = V_MAIN;
	s_strip = 15;
	s_phase = P_OFF;
	s_only = false;
	s_look = s_scroll = 0;
	s_asked = s_editing = 0;
	s_want = 0;
	s_note = 0;
	s_air_n = D->air;
	s_new_id = s_new_ms = 0;
	if (W && copy())
		s_read_ms = D->ready_ms;
}
static void leave(void)
{
	TEXT_End();
	if (s_link)
		D->reader = 0;
	if (W && s_link && D->ask == &W->ask)    /* not taken yet: it is about to be gone */
		D->ask = 0;
	if (s_unsaved)
		save();
	free(W);
	W = 0;
}

/* Whom to write to: the channels in use, then the nodes, those heard from lately first. n: which; false: no such one */
static bool target(unsigned n, u32 *num, uint8_t *ch)
{
	*num = TO_ALL;
	*ch = 0;
	for (uint8_t i = 0; i < 8; i++)
		if (s_chans >> i & 1 && !n--) {
			*ch = i;
			return true;
		}
	if (n < s_wrote_n) {
		*num = W->wrote[n];
		return true;
	}
	n -= s_wrote_n;
	for (int fav = 1; fav >= 0; fav--)       /* the favorites first */
		for (const Node_t *e = node_first(); e; e = node_next(e))
			if (e->num != s_me && e->fav == fav && !has(W->wrote, s_wrote_n, e->num) && !n--) {
				*num = e->num;
				return true;
			}
	return false;
}
static char *put_n(char *o, const char *t, unsigned max);
static void target_name(char *o, u32 num, uint8_t ch, unsigned max)
{
	char name[NAME_N + 1];
	const Node_t *e = node_of(num);

	if (num == TO_ALL) {
		o = Put(PutInt(Put(o, "#"), ch), " ");
		put_n(o, D->chan[ch][0] ? D->chan[ch] : ch ? "NO NAME" : "PRIMARY", max - 3);
	} else if (e && e->name_n)
		put_n(o, name_of_node(name, e), max);
	else
		UI_FormatHex(o, num, 8);
}
static void choose(void)                 /* the list, at the one the newest message is from, or went to */
{
	const Msg_t *m = msg_first();
	u32 num;
	uint8_t ch;

	s_view = V_TO;
	s_dirty = true;
	s_pick = 0;
	for (unsigned i = 0; m && target(i, &num, &ch); i++)
		if (m->direct ? num == m->from : num == TO_ALL && ch == m->ch) {
			s_pick = (uint16_t)i;
			break;
		}
}
static unsigned s_order_n;
static bool way_to(const Node_t *e, float *m, int *deg, float *off);
static u32 rank(const Node_t *e)         /* small ones first; what isn't known goes last */
{
	float m, off;
	int deg;

	switch (s_keep.order) {
	case BY_MILES:
		return way_to(e, &m, &deg, &off) ? (u32)m : 0xFFFFFFFFu;
	case BY_HOPS:
		return e->hops != 255 ? e->hops : e->net ? 300u : 301u;
	case BY_SIGNAL:                      /* of a relayed one it is the last hop's, not its own: those come after, by hops */
		return e->hops == 0 && e->snr != -128 ? (u32)(128 - e->snr) : e->hops != 255 ? 1000u + e->hops : 2000u;
	}
	return 0;
}
static int by_name(const Node_t *a, const Node_t *b)     /* < 0: a first. Small and capital letters the same; none: last */
{
	char s[NAME_N + 1], t[NAME_N + 1];
	const char *p = name_of_node(s, a), *q = name_of_node(t, b);

	if (!*p || !*q)
		return !*p - !*q;
	while (*p && *q) {
		int d = (int)FONT_Index(FONT_Next(&p)) - (int)FONT_Index(FONT_Next(&q));
		if (d)
			return d;
	}
	return !!*p - !!*q;
}
static const Node_t *node_at(u32 o) { return (const Node_t *)(uintptr_t)((uintptr_t)D + o); }
static void sorted(void)                 /* the favorites first, then as s_keep.order says, then who was heard last */
{
	unsigned n = 0;

	for (const Node_t *c = node_first(); c && n < NODES; c = node_next(c)) {
		u32 r = rank(c);
		unsigned lo = 0, hi = n;
		if (c->num == s_me)
			continue;
		while (lo < hi) {
			unsigned mid = (lo + hi) / 2u;
			const Node_t *o = node_at(W->order[mid]);
			u32 q = rank(o);
			int d = s_keep.order == BY_NAME ? by_name(c, o) : 0;
			bool first = c->fav != o->fav ? c->fav : r != q ? r < q : d ? d < 0 : c->heard != o->heard ? c->heard > o->heard : c->num > o->num;
			if (first)
				hi = mid;
			else
				lo = mid + 1u;
		}
		for (unsigned i = n++; i > lo; i--)
			W->order[i] = W->order[i - 1];
		W->order[lo] = (u32)((uintptr_t)c - (uintptr_t)D);
	}
	for (unsigned i = 0; i < n; i++)         /* by number: MESH LINK moves them between two ticks */
		W->order[i] = node_at(W->order[i])->num;
	s_order_n = n;
}
static unsigned place_of(u32 num)
{
	unsigned i = 0;

	while (i < s_order_n && W->order[i] != num)
		i++;
	return i;
}
static const Node_t *beside(const Node_t *e, bool down)  /* the next in the list of all; the first one after none */
{
	unsigned i = e ? place_of(e->num) : 0;
	const Node_t *o = 0;

	if (!e)
		o = s_order_n ? node_of(W->order[0]) : 0;
	else if (i < s_order_n)
		while (!o && (down ? ++i < s_order_n : i-- > 0))
			o = node_of(W->order[i]);
	return o;
}
static bool starts(const char *t, int d)                 /* with a letter of this key */
{
	static const char AT[] = "ADGJMPTW[";
	char c = t[0] >= 'a' && t[0] <= 'z' ? (char)(t[0] - 32) : t[0];

	return d >= 2 && ((c >= AT[d - 2] && c < AT[d - 1]) || c == '0' + d);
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
static void write_to(u32 num, uint8_t ch)
{
	unsigned most = D->most ? D->most : TEXT;

	s_to_num = num;
	s_to_ch = ch;
	s_view = V_WRITE;
	s_dirty = true;
	type_start(W->edit, most < TEXT ? most : TEXT);
}
static bool jump(int d)                  /* to the next node with a name that starts with a letter of this key */
{
	char b[4 * COLS + 1];
	u32 num;
	uint8_t ch;
	unsigned total = 0;

	while (target(total, &num, &ch))
		total++;
	for (unsigned i = 1; d >= 2 && i <= total; i++) {
		unsigned at = (s_pick + i) % total;
		(void)target(at, &num, &ch);
		if (num == TO_ALL)
			continue;
		target_name(b, num, ch, COLS);
		if (starts(b, d)) {
			s_pick = (uint16_t)at;
			return true;
		}
	}
	return false;
}
static void own_page(void)
{
	s_view = V_FIX;
	if (s_phase == P_READY && !D->asking && gAppsUptimeMs - s_read_ms > 15000u && door(OP_AGAIN, 0, 0))
		s_read_ms = gAppsUptimeMs;           /* its GPS may have been switched on or off: it doesn't tell by itself */
}
static bool talk(unsigned n, u32 *num, uint8_t *ch)      /* the list: channels, then those with direct messages, newest first */
{
	*num = TO_ALL;
	*ch = 0;
	for (uint8_t i = 0; i < 8; i++)
		if (s_chans >> i & 1 && !n--) {
			*ch = i;
			return true;
		}
	if (n >= s_direct_n)
		return false;
	*num = W->direct[n];
	return true;
}
static void chat_now(void)               /* the picked one stays picked, wherever new messages move it in the list */
{
	u32 num;
	uint8_t ch;

	for (unsigned i = 0; s_chat && talk(i, &num, &ch); i++)
		if (num == s_at_num && (num != TO_ALL || ch == s_at_ch)) {
			s_chat = (uint8_t)(i + 1u);
			return;
		}
	s_chat = 0;
}
static bool writes(void) { return s_chans && s_phase != P_STOP; }       /* a text can wait for the link */
static bool splash(void);
static void quick(u32 num, uint8_t ch)   /* the quick replies, to this one */
{
	s_to_num = num;
	s_to_ch = ch;
	s_from = s_view;
	s_slot = 0;
	s_view = V_QUICK;
}
static void quick_here(void)             /* to the conversation shown; of all: the newest message's */
{
	const Msg_t *m = msg_first();
	u32 num = TO_ALL;
	uint8_t ch = 0;

	if (s_only)
		quick(s_only_num, s_only_ch);
	else if (m)
		quick(m->direct ? m->from : TO_ALL, m->direct ? 0 : m->ch);
	else if (target(0, &num, &ch))
		quick(num, ch);
}
static const Trace_t *way_to_it(void)    /* the way to the node on the page, if that was the last one asked for */
{
	const Trace_t *t = (const Trace_t *)D->trace;
	return t && t->id && t->to == s_look && !s_want ? t : 0;
}
static int way_lines(void)
{
	const Trace_t *t = way_to_it();
	return t && t->st == S_THERE ? 3 + t->there + (t->back_told ? 1 + t->back : 0) : 0;
}
static void trace(u32 num)
{
	const Trace_t *t = way_to_it();

	s_view = V_TRACE;
	s_line = 0;
	if (t && t->st < S_THERE)                /* on its way */
		return;
	s_want = num;
	s_want_ms = gAppsUptimeMs - 1000u;
}
/* the keys, a page for each screen: 5 columns of key, a space, up to 15 of what it does */
#define PAGES 9
static const char *const HELP[PAGES][11] = {
	{ "CHAT", "UP/DNSCROLL", "MENU WRITE", "1    LOCAL NODE", "2    CONVERSATIONS", "3    ALL NODES", "4    DISPLAY STYLE", "6    ABOUT", "7    QUICK REPLIES", "0    CLEAR (TWICE)", "EXIT CLOSE APP" },
	{ "CONVERSATIONS", "UP/DNSELECT", "MENU OPEN", "7    QUICK REPLIES", "1    LOCAL NODE", "2    CHAT", "3    ALL NODES", "5 =  KEY HELP", "EXIT CHAT" },
	{ "ALL NODES", "UP/DNSELECT", "MENU NODE DETAILS", "*    FAVORITE", "0    SORT ORDER", "4-9  FIND BY NAME", "1    LOCAL NODE", "2 3  CHAT", "=    KEY HELP", "EXIT CHAT" },
	{ "NODE DETAILS", "UP/DNSELECT NODE", "MENU WRITE", "7    QUICK REPLIES", "8    TRACEROUTE", "*    FAVORITE", "5 =  KEY HELP", "EXIT ALL NODES" },
	{ "TRACEROUTE", "UP/DNSCROLL", "MENU REPEAT", "5 =  KEY HELP", "EXIT NODE DETAILS", "", "     LIMIT: 1 REPLY", "     EVERY 30 S" },
	{ "LOCAL NODE", "MENU REFRESH", "1 2  CHAT", "3    ALL NODES", "5 =  KEY HELP", "EXIT CHAT" },
	{ "SELECT RECIPIENT", "UP/DNSELECT", "2-9  FIND BY NAME", "MENU WRITE", "=    KEY HELP", "EXIT CHAT" },
	{ "WRITING", "2-9  LETTERS", "1    PUNCTUATION", "0    SPACE", "UP/DNCHANGE LETTER", "#    Abc abc ABC 123", "*    DELETE", "MENU SEND", "EXIT SAVE DRAFT", "=    KEY HELP" },
	{ "QUICK REPLIES", "1-8  SEND REPLY", "UP/DNSELECT", "MENU SEND", "*    EDIT", "=    KEY HELP", "EXIT BACK" },
};
static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);

	if (!W)
		return k == KEY_ACT_EXIT ? APPS_EXIT : APPS_STAY;
	(void)copy();                            /* MESH LINK may have moved things since */
	s_dirty = s_quick = true;
	if (s_zero_ms && k != KEY_0) {           /* any other key: not then */
		s_zero_ms = 0;
		s_note = 0;
	}
	if (s_view == V_HELP) {
		if (k == KEY_ACT_UP || k == KEY_ACT_DOWN)
			s_help = (uint8_t)((s_help + (k == KEY_ACT_UP ? PAGES - 1u : 1u)) % PAGES);
		else if (k == KEY_ACT_EXIT || k == KEY_ACT_MENU || k == KEY_5 || k == KEY_EQUALS)
			s_view = s_help_from;
		return APPS_STAY;
	}
	if (s_phase != P_OFF && (k == KEY_EQUALS || (k == KEY_5 && (s_view == V_MAIN || s_view == V_CHATS || s_view == V_FIX || s_view == V_NODE || s_view == V_TRACE)))) {
		static const uint8_t OF[V_HELP] = { [V_TO] = 6, [V_WRITE] = 7, [V_FIX] = 5, [V_NODES] = 2, [V_NODE] = 3, [V_CHATS] = 1, [V_QUICK] = 8, [V_TRACE] = 4 };
		s_help = OF[s_view];             /* 5 where it has nothing else to do, = everywhere */
		s_help_from = s_view;
		s_view = V_HELP;
		return APPS_STAY;
	}
	if (s_view == V_WRITE) {
		TextResult_t t = type(k);
		if (t == TEXT_EDITING)
			return APPS_STAY;
		if (s_editing) {
			if (t == TEXT_DONE) {
				memcpy(W->quick[s_editing - 1], W->one, sizeof W->one);
				s_unsaved |= 2u;
				save();
			}
			s_editing = 0;
			s_view = V_QUICK;
			return APPS_STAY;
		}
		s_view = V_MAIN;                     /* EXIT: the text stays for the next time */
		s_note = 0;
		if (t == TEXT_DONE && W->edit[0]) {
			say(W->edit);
		}
		return APPS_STAY;
	}
	if (s_view == V_QUICK) {
		const char *t;
		if (k == KEY_ACT_EXIT) {
			s_view = s_from;
			return APPS_STAY;
		}
		if (k == KEY_ACT_UP || k == KEY_ACT_DOWN) {
			s_slot = (uint8_t)((s_slot + (k == KEY_ACT_UP ? QUICK - 1u : 1u)) % QUICK);
			return APPS_STAY;
		}
		if (d >= 1 && d <= QUICK)
			s_slot = (uint8_t)(d - 1);
		else if (k != KEY_ACT_MENU && k != KEY_STAR)
			return APPS_STAY;
		t = W->quick[s_slot];
		if (k == KEY_STAR || !*t) {          /* an empty one has to be written first */
			s_editing = (uint8_t)(s_slot + 1u);
			memcpy(W->one, t, sizeof W->one);
			s_view = V_WRITE;
			type_start(W->one, sizeof W->one - 1u);
		} else {
			say(t);
			s_view = V_MAIN;
		}
		return APPS_STAY;
	}
	if (s_view == V_TRACE) {
		if (k == KEY_ACT_EXIT) {
			s_want = 0;
			s_view = V_NODE;
		} else if (k == KEY_ACT_UP && s_line)
			s_line--;
		else if (k == KEY_ACT_DOWN && s_line + 9 < way_lines())
			s_line++;
		else if (k == KEY_ACT_MENU || k == KEY_8)
			trace(s_look);
		return APPS_STAY;
	}
	if (k == KEY_ACT_EXIT) {
		if (s_view == V_CHATS || s_view == V_TO || s_view == V_FIX || s_view == V_NODES || s_view == V_NODE) {
			s_view = s_view == V_NODE ? V_NODES : V_MAIN;
			return APPS_STAY;
		}
		if (s_view != V_LOOK && s_view != V_ABOUT)
			return APPS_EXIT;
		s_view = s_back;
		return APPS_STAY;
	}
	if (s_phase == P_OFF)
		return APPS_STAY;
	if (s_view == V_CHATS) {
		u32 num;
		uint8_t ch;
		chat_now();
		if (k == KEY_ACT_UP && s_chat) {
			if (--s_chat)
				talk(s_chat - 1u, &s_at_num, &s_at_ch);
		} else if (k == KEY_ACT_DOWN && talk(s_chat, &num, &ch)) {
			s_chat++;
			s_at_num = num;
			s_at_ch = ch;
		} else if (k == KEY_ACT_MENU) {
			s_only = s_chat != 0;
			s_only_num = s_at_num;
			s_only_ch = s_at_ch;
			s_scroll = 0;
			s_open_ms = gAppsUptimeMs;
			s_view = V_MAIN;
		} else if (k == KEY_7 && writes()) {
			if (s_chat)
				quick(s_at_num, s_at_ch);
			else
				quick_here();
		} else if (k == KEY_1)
			own_page();
		else if (k == KEY_2)
			s_view = V_MAIN;
		else if (k == KEY_3) {
			s_view = V_NODES;
			s_look = 0;
		}
		return APPS_STAY;
	}
	if (s_view == V_LOOK || s_view == V_ABOUT) {
		if (s_view == V_LOOK && (k == KEY_ACT_UP || k == KEY_ACT_DOWN)) {
			s_keep.look = (s_keep.look + (k == KEY_ACT_UP ? 2u : 1u)) % 3u;
			s_unsaved |= 1u;                /* tick saves it */
			s_scroll = 0;
		} else if (d >= 0 || k == KEY_ACT_MENU)
			s_view = s_back;
		return APPS_STAY;
	}
	if (s_view == V_FIX) {
		if (k == KEY_1 || k == KEY_2) {
			s_view = V_MAIN;
		} else if (k == KEY_3) {
			s_view = V_NODES;
			s_look = 0;
		} else if (k == KEY_ACT_MENU && s_phase == P_READY && !D->asking && door(OP_AGAIN, 0, 0))
			s_read_ms = gAppsUptimeMs;
		return APPS_STAY;
	}
	if (s_view == V_NODES || s_view == V_NODE) {
		const Node_t *e = node_of(s_look), *o = 0;
		char name[NAME_N + 1];
		const Trace_t *t;
		sorted();
		if (k == KEY_0 && s_view == V_NODES) {
			s_keep.order = (uint8_t)((s_keep.order + 1u) % ORDERS);
			s_unsaved |= 1u;
			s_look = 0;                      /* to the first one */
			sorted();
			return APPS_STAY;
		}
		if (!e || e->num == s_me)
			e = beside(0, true);
		if (e && (k == KEY_ACT_UP || k == KEY_ACT_DOWN))
			o = beside(e, k == KEY_ACT_DOWN);
		else if (e && k == KEY_ACT_MENU && s_view == V_NODES) {
			s_view = V_NODE;
		} else if (e && k == KEY_ACT_MENU)
			write_to(e->num, 0);
		else if (e && k == KEY_7 && s_view == V_NODE)
			quick(e->num, 0);
		else if (e && k == KEY_8 && s_view == V_NODE) {
			s_look = e->num;
			t = way_to_it();
			if (t && t->st <= S_THERE) {         /* asked for before: that is shown */
				s_view = V_TRACE;
				s_line = 0;
			} else
				trace(e->num);
		} else if (e && k == KEY_STAR && s_phase == P_READY)
			(void)door(e->fav ? OP_NO_FAV : OP_FAV, e->num, 0);
		else if ((k == KEY_3 || k == KEY_2) && s_view == V_NODES)
			s_view = V_MAIN;
		else if (k == KEY_1 && s_view == V_NODES)
			own_page();
		else if (e && d >= 4 && s_view == V_NODES)
			for (int i = 0; i < s_nodes; i++) {      /* once around */
				o = beside(o ? o : e, true);
				if (!o)
					o = beside(0, true);
				if (o == e || starts(name_of_node(name, o), d))
					break;
			}
		if (e)
			s_look = o ? o->num : e->num;
		return APPS_STAY;
	}
	if (s_view == V_TO) {
		u32 num;
		uint8_t ch;
		if (k == KEY_ACT_UP && s_pick)
			s_pick--;
		else if (k == KEY_ACT_DOWN && target(s_pick + 1u, &num, &ch))
			s_pick++;
		else if (k == KEY_ACT_MENU && target(s_pick, &s_to_num, &s_to_ch)) {
			write_to(s_to_num, s_to_ch);
		} else if (d >= 0)
			(void)jump(d);
		return APPS_STAY;
	}
	if (k == KEY_4 || k == KEY_6) {
		s_back = s_view;
		s_view = k == KEY_4 ? V_LOOK : V_ABOUT;
	} else if (k == KEY_7) {
		if (writes() && !splash())
			quick_here();
	} else {
		if (k == KEY_ACT_UP || k == KEY_ACT_DOWN) {
			bool closed = s_keep.look == 2 && gAppsUptimeMs - s_open_ms >= 15000u;
			s_open_ms = gAppsUptimeMs;       /* SCOPE: the first press only shows all of it */
			if (closed)
				;
			else if (k == KEY_ACT_UP && s_scroll < s_most && s_scroll < 255)
				s_scroll++;
			else if (k == KEY_ACT_DOWN && s_scroll)
				s_scroll--;
		}
		else if (k == KEY_0 && !splash()) {
			if (!shown_n())
				return APPS_STAY;
			if (!s_zero_ms || gAppsUptimeMs - s_zero_ms > 4000u || s_zero_n != s_msgs) {     /* one that came since is not cleared unread */
				s_zero_ms = s_note_ms = (gAppsUptimeMs - 1u) | 1u;
				s_zero_n = s_msgs;
				s_note = s_only ? "0 AGAIN: CLEAR THESE" : "0 AGAIN: CLEAR ALL";
				return APPS_STAY;
			}
			s_zero_ms = 0;
			s_note = 0;
			(void)door(OP_CLEAR, s_only ? s_only_num : 0, !s_only ? 255 : s_only_num == TO_ALL ? s_only_ch : 0);
			s_scroll = 0;
		} else if (k == KEY_ACT_MENU && writes() && s_only)
			write_to(s_only_num, s_only_ch);
		else if (k == KEY_ACT_MENU && writes())
			choose();
		else if (k == KEY_2 && !splash()) {
			s_chat = s_only;                 /* at the one that is shown */
			s_at_num = s_only_num;
			s_at_ch = s_only_ch;
			chat_now();
			s_view = V_CHATS;
		}
		else if (k == KEY_3) {
			s_view = V_NODES;
			s_look = 0;
		} else if (k == KEY_1)
			own_page();
		else if (k == KEY_ACT_MENU && s_phase == P_STOP)
			(void)door(OP_CALL, 0, 0);
	}
	return APPS_STAY;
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
static void who(char *o, u32 num)        /* its short name, or as the phone app has it: the last four of its number */
{
	const Node_t *e = node_of(num);

	if (e && e->short_n && (uint8_t)e->text[0] < 0xE0u) {    /* an emoji: the font has none */
		memcpy(o, e->text, e->short_n);
		o[e->short_n] = 0;
	}
	else
		UI_FormatHex(o, num & 0xFFFFu, 4);
}
static unsigned cols_of(const char *t)
{
	unsigned n = 0;

	for (; *t; t++)
		n += ((uint8_t)*t & 0xC0u) != 0x80u;
	return n;
}
static void ours(char *b, const Msg_t *m);
static void ours(char *b, const Msg_t *m)            /* TO whom, and what became of it */
{
	static const char *const BECAME[] = { "QUEUED", "SENDING", "SENT", "RELAYED", "DELIVERED", "FAILED", "", "NO KEY" };
	char *o = Put(b, "TO ");

	if (m->from == TO_ALL)
		o = m->ch || D->chan[0][0] ? D->chan[m->ch][0] ? put_n(o, D->chan[m->ch], 7) : PutInt(Put(o, "CH"), m->ch) : Put(o, "ALL");
	else {
		who(o, m->from);
		o += len_of(o);
	}
	o = Put(o, " ");
	Put(o, m->st == S_ALONE ? m->direct ? "NO ACK" : "NO RELAY" : BECAME[m->st]);
}
static char *two(char *o, int v)
{
	*o++ = (char)('0' + v / 10 % 10);
	*o++ = (char)('0' + v % 10);
	*o = 0;
	return o;
}
static char *degrees(char *o, int32_t v, const char *side)   /* 12.3456 N */
{
	u32 a = ((v < 0 ? 0u - (u32)v : (u32)v) + 500u) / 1000u;

	o = Put(PutInt(o, (int)(a / 10000u)), ".");
	o = two(two(o, (int)(a / 100u % 100u)), (int)(a % 100u));
	*o++ = ' ';
	*o++ = side[v < 0];
	*o = 0;
	return o;
}
static const char *const GPS[] = { "", "GPS OFF", "GPS ON", "NO GPS" };
static char *put_batt(char *o)
{
	return s_batt > 100 ? Put(o, "USB") : Put(PutInt(o, s_batt), "%");
}
/* no libm in an app. Good to about 1 part in 100,000 */
static float sine(float x)               /* -pi to pi */
{
	if (x > PI / 2)
		x = PI - x;
	else if (x < -PI / 2)
		x = -PI - x;
	float q = x * x;
	return x * (1 - q / 6 * (1 - q / 20 * (1 - q / 42 * (1 - q / 72))));
}
static float root(float v)
{
	union { float f; u32 u; } x = { v };

	if (!(v > 1e-30f))
		return 0;
	x.u = (x.u >> 1) + 0x1FC00000u;
	for (int i = 0; i < 4; i++)
		x.f = (x.f + v / x.f) / 2;
	return x.f;
}
static float angle(float y, float x)     /* atan2 */
{
	float ax = x < 0 ? -x : x, ay = y < 0 ? -y : y, t = ax > ay ? ay / ax : ay > 0 ? ax / ay : 0, q = t * t;

	t *= 1 + q * (-0.3333314528f + q * (0.1999355085f + q * (-0.1420889944f + q * (0.1065626393f + q * (-0.0752896400f + q * (0.0429096138f + q * (-0.0161657367f + q * 0.0028662257f)))))));
	if (ay >= ax)
		t = PI / 2 - t;
	if (x < 0)
		t = PI - t;
	return y < 0 ? -t : t;
}
/* the shortest way from here to there: metres, and degrees from north */
static float way(int32_t lat1, int32_t lon1, int32_t lat2, int32_t lon2, int *deg)
{
	const float R = PI / 180 / 1e7f;
	float f = (float)lon2 - (float)lon1;     /* only to see if it goes over the date line */
	u32 d = (u32)lon2 - (u32)lon1 + (f > 1.8e9f ? 0u - 3600000000u : f < -1.8e9f ? 3600000000u : 0u);
	float dlon = (float)(int32_t)d * R, dlat = (float)(lat2 - lat1) * R;
	float s1 = sine((float)lat1 * R), c1 = sine(PI / 2 - (lat1 < 0 ? -(float)lat1 : (float)lat1) * R);
	float c2 = sine(PI / 2 - (lat2 < 0 ? -(float)lat2 : (float)lat2) * R);
	float a = sine(dlat / 2), b = sine(dlon / 2), h = a * a + c1 * c2 * b * b;

	*deg = (int)(angle(sine(dlon) * c2, sine(dlat) + 2 * s1 * c2 * b * b) * (180 / PI) + 360.5f) % 360;
	return 2 * 6371009.0f * angle(root(h), root(h < 1 ? 1 - h : 0));
}
static char *tenths(char *o, float v, const char *unit)  /* 3.4 MI, 214 MI */
{
	int t = (int)(v * 10 + 0.5f);

	if (t < 100)
		return Put(PutInt(Put(PutInt(o, t / 10), "."), t % 10), unit);
	return Put(PutInt(o, (int)(v + 0.5f)), unit);
}
static char *miles(char *o, float m)
{
	return m < 160 ? Put(PutInt(o, (int)(m * 3.28084f + 0.5f)), " FT") : tenths(o, m / 1609.344f, " MI");
}
static char *since(char *o, u32 utc, bool words)         /* 12M, 12 MIN AGO */
{
	u32 now = utc_now(), min = now > utc ? (now - utc) / 60u : 0;

	if (!(s_fix.have & FIX_TIME) || utc < 1577836800u)       /* before 2020: a node that had no time */
		return Put(o, words ? "UNKNOWN" : "");
	if (!min)
		return Put(o, "NOW");
	if (min < 100u)
		return Put(PutInt(o, (int)min), words ? " MIN AGO" : "M");
	if (min < 6000u)
		return Put(PutInt(o, (int)(min / 60u)), words ? " H AGO" : "H");
	return Put(PutInt(o, (int)(min / 1440u)), words ? " DAYS AGO" : "D");
}
static float blur(uint8_t bits)          /* how far off a place told with so many bits can be, m */
{
	return bits && bits < 32u ? (float)(1u << (31u - bits)) * 0.0111195f : 0;
}
/* ------------------------------------------------------------------ the screen
 * Everything below the system's bar is made in memory, 8 rows at a time, and a strip goes to the display only when it is not what is there
 * already. So nothing blinks, and what doesn't change costs no time on the wire. A few strips a tick: the radio's Bluetooth works in between.
 *
 * Colors: Meshtastic's dark scheme (github.com/meshtastic/design, standards 1.6). A node is a circle in the color its number gives, as in
 * the phone apps. */
#define TOP     11
#define STRIP   8
#define STRIPS  15                       /* rows 11 to 127, the last one of 5 */
enum { C_BG = RGB565(15, 16, 23), C_LOW = RGB565(26, 27, 38), C_CARD = RGB565(36, 37, 51), C_CHAR = RGB565(44, 45, 60), C_HIGH = RGB565(61, 62, 80),
       C_LINE = RGB565(68, 70, 96), C_TEXT = RGB565(236, 237, 243), C_DIM = RGB565(189, 191, 207), C_MUTE = RGB565(150, 152, 176),
       C_GRN = RGB565(103, 234, 148), C_DEEP = RGB565(0, 92, 46), C_INK = RGB565(15, 16, 23), C_BLUE = RGB565(176, 191, 240), C_WARN = RGB565(232, 163, 62),
       C_ERR = RGB565(224, 82, 82) };
enum { CHAT, WHEEL, SCOPE };             /* s_keep.look */

_Static_assert(STRIPS == 15, "s_strip");
static u32     s_there[STRIPS];          /* what is on the display, 0 not known */
static int     Y0, Y1;                   /* the rows being made: Y0 to Y1 - 1 */
static uint16_t s_reach;                 /* the scope's edge, miles */
static uint8_t s_sweep;                  /* the scope's beam, in 10 degrees */
static int8_t  s_beam[6][2];
static u32     s_air_ms, s_sweep_ms;
static u32     s_bar;                    /* what the bar says */

static bool rows(int y, int h) { return y < Y1 && y + h > Y0; }  /* any of them being made */
static void px(int x, int y, uint16_t c)
{
	if (y >= Y0 && y < Y1 && x >= 0 && x < 128)
		W->strip[(y - Y0) * 128 + x] = c;
}
static uint16_t at(int x, int y) { return y >= Y0 && y < Y1 && x >= 0 && x < 128 ? W->strip[(y - Y0) * 128 + x] : 0; }
static uint16_t mix(uint16_t a, uint16_t b, int k)       /* k 16ths of a, the rest b */
{
	int r = ((a >> 11) * k + (b >> 11) * (16 - k) + 8) >> 4, g = ((a >> 5 & 63) * k + (b >> 5 & 63) * (16 - k) + 8) >> 4;

	return (uint16_t)(r << 11 | g << 5 | ((a & 31) * k + (b & 31) * (16 - k) + 8) >> 4);
}
static void over(int x, int y, uint16_t c, int k)
{
	if (k > 0)
		px(x, y, k >= 16 ? c : mix(c, at(x, y), k));
}
static void box(int x, int y, int w, int h, uint16_t c)
{
	int a = y > Y0 ? y : Y0, b = y + h < Y1 ? y + h : Y1;

	for (; a < b; a++)
		for (int i = x < 0 ? 0 : x; i < x + w && i < 128; i++)
			W->strip[(a - Y0) * 128 + i] = c;
}
static void card(int x, int y, int w, int h, uint16_t c)
{
	box(x, y, w, h, c);
	px(x, y, C_BG);
	px(x + w - 1, y, C_BG);
	px(x, y + h - 1, C_BG);
	px(x + w - 1, y + h - 1, C_BG);
}
/* the letter at t is a small one: its place in SMALL, else -1. g: its FONT_Index, which is the capital's */
static int little(const char *t, unsigned g)
{
	uint8_t c = (uint8_t)t[0], d = (uint8_t)t[1], low = (uint8_t)((c & 1u) << 6 | (d & 63u));

	if (c >= 'a' && c <= 'z')
		return c - 'a';
	if ((d & 0xC0u) != 0x80u)
		return -1;
	if (c == 0xC3)
		return d >= 0xA0 && d != 0xB7 ? 26 + (d & 31) : -1;
	if (g < 64u)
		return -1;
	if (c == 0xC4 || c == 0xC5)              /* a pair each: the capital's number is even, but odd in two stretches */
		return (low & 1u) != ((low >= 0x39 && low <= 0x48) || low >= 0x79) ? 26 + (int)g - 64 : -1;
	return (c == 0xD0 || c == 0xD1) && low >= 0x30 ? 26 + (int)g - 64 : -1;
}
static int text(int x, int y, const char *s, uint16_t c)
{
	if (!rows(y, 8))
		return x + 6 * (int)FONT_Length(s);
	for (; *s; x += 6) {
		const char *t = s;
		unsigned g = FONT_Index(FONT_Next(&s));
		int k = little(t, g);
		const uint8_t *p = k >= 0 ? SMALL + 5 * k : g < 64u ? F5 + 5u * g : F5L + 5u * (g - 64u);
		for (int i = 0; i < 5; i++)
			for (int j = 0; j < 8; j++)
				if (p[i] >> j & 1)
					px(x + i, y + j, c);
	}
	return x;
}
static void right(int x, int y, const char *s, uint16_t c) { text(x + 1 - 6 * (int)FONT_Length(s), y, s, c); }     /* its last column is x - 1 */
static void middle(int y, const char *s, uint16_t c) { text(64 - 3 * (int)FONT_Length(s), y, s, c); }
static int large(int x, int y, const char *s, uint16_t c)
{
	for (; *s; x += 9) {
		const char *t = s;
		unsigned g = FONT_Index(FONT_Next(&s));
		int k = little(t, g);
		if (!rows(y, 13))
			continue;
		if (k >= 0 && k < 26) {
			for (int j = 0; j < 13; j++)
				for (int i = 0; i < 8; i++)
					if (LITTLE[13 * k + j] & 0x80 >> i)
						px(x + i, y + j, c);
			continue;
		}
		if (g >= 64u) {                      /* no large ones of these */
			const uint8_t *p = k >= 0 ? SMALL + 5 * k : F5L + 5u * (g - 64u);
			for (int i = 0; i < 5; i++)
				for (int j = 0; j < 8; j++)
					if (p[i] >> j & 1)
						px(x + 1 + i, y + 3 + j, c);
			continue;
		}
		for (int j = 0; j < 11; j++)
			for (int i = 0; i < 8; i++)
				if (LET[11u * g + (unsigned)j] & 0x80 >> i)
					px(x + i, y + j, c);
	}
	return x;
}
static int digits(int x, int y, const char *s, uint16_t c)       /* 14 across, 19 high; 0 to 9, a point and a colon */
{
	for (; *s; s++) {
		if (*s == ':') {
			box(x + 2, y + 6, 3, 3, c);
			box(x + 2, y + 13, 3, 3, c);
			x += 7;
			continue;
		}
		int g = *s == '.' ? 10 : *s - '0', w = g == 10 ? 7 : 14;
		if (rows(y, 19)) {
			const uint8_t *p = DIG + DIG_AT[g];
			for (int n = 0; n < w * 19; p++)
				for (int k = (*p & 15) + 1; k--; n++)
					over(x + n % w, y + n / w, c, (*p >> 4) + (*p >> 7));
		}
		x += w;
	}
	return x;
}
static void disc(int x, int y, int r, uint16_t c)
{
	for (int j = -r; j <= r; j++)
		for (int i = -r; i <= r && rows(y + j, 1); i++) {
			int k = (4 * r * r + 4 * r + 1 - 4 * (i * i + j * j)) * 2 / r;
			over(x + i, y + j, c, k > 16 ? 16 : k);
		}
}
static void ring(int x, int y, int r, uint16_t c)
{
	for (int j = -r - 1; j <= r + 1; j++)
		for (int i = -r - 1; i <= r + 1 && rows(y + j, 1); i++) {
			int e = (i * i + j * j - r * r) * 8 / r;
			over(x + i, y + j, c, 16 - (e < 0 ? -e : e));
		}
}
/* n long in this direction, degrees from north: x to the right, y down */
static int east(int deg, int n) { deg %= 360; float v = sine((float)(deg > 180 ? deg - 360 : deg) * (PI / 180)) * (float)n; return (int)(v < 0 ? v - 0.5f : v + 0.5f); }
static int down(int deg, int n) { return east(deg + 270, n); }
static void line(int x, int y, int x2, int y2, uint16_t c)
{
	int dx = x2 - x, dy = y2 - y, a = dx < 0 ? -dx : dx, b = dy < 0 ? -dy : dy, n = a > b ? a : b;

	for (int k = 0; k <= n; k++)
		px(x + (n ? (2 * dx * k + (dx < 0 ? -n : n)) / (2 * n) : 0), y + (n ? (2 * dy * k + (dy < 0 ? -n : n)) / (2 * n) : 0), c);
}
static int edge(const int *a, const int *b, int x, int y) { return (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]); }
static bool inside(const int *a, const int *b, const int *c, int x, int y)
{
	int p = edge(a, b, x, y), q = edge(b, c, x, y), r = edge(c, a, x, y);

	return (p >= 0 && q >= 0 && r >= 0) || (p <= 0 && q <= 0 && r <= 0);
}
static void arrow(int x, int y, int r, int deg, uint16_t c)
{
	int p[4][2];

	if (!rows(y - r, 2 * r + 1))
		return;
	for (int i = 0; i < 4; i++) {            /* tip, right corner, notch, left corner; 64ths */
		static const uint16_t TURN[4] = { 0, 143, 180, 217 };
		int n = 64 * r * (i == 0 ? 10 : i == 2 ? 3 : 8) / 10;
		p[i][0] = east(deg + TURN[i], n);
		p[i][1] = down(deg + TURN[i], n);
	}
	for (int j = -r; j <= r; j++)
		for (int i = -r; i <= r && rows(y + j, 1); i++) {
			int k = 0;
			for (int s = 0; s < 16; s++) {
				int u = i * 64 + (s & 3) * 16 - 24, v = j * 64 + (s >> 2) * 16 - 24;
				k += inside(p[0], p[1], p[2], u, v) || inside(p[0], p[2], p[3], u, v);
			}
			over(x + i, y + j, c, k);
		}
}
static void picture(int x, int y, const uint8_t *p, int w, int h, uint16_t c)   /* up to 8 wide, a byte a row */
{
	for (int j = 0; j < h; j++)
		for (int i = 0; i < w; i++)
			if (p[j] & 0x80 >> i)
				px(x + i, y + j, c);
}
static void battery(int x, int y, int pct)               /* 15 x 7 */
{
	uint16_t c = pct > 40 ? C_GRN : pct > 20 ? C_WARN : C_ERR;

	box(x, y, 13, 7, C_DIM);
	box(x + 1, y + 1, 11, 5, at(x - 1, y + 3) ? C_BG : C_BG);
	box(x + 13, y + 2, 2, 3, C_DIM);
	box(x + 2, y + 2, (9 * (pct > 100 ? 100 : pct) + 50) / 100, 3, c);
}
static void bars(int x, int y, const Node_t *e)          /* how well it was heard: 11 x 7 */
{
	int n = e->snr >= 20 ? 4 : e->snr >= 0 ? 3 : e->snr >= -28 ? 2 : 1;

	for (int k = 0; k < 4; k++)
		box(x + 3 * k, y + 6 - 2 * k, 2, 1 + 2 * k, k < n ? n > 2 ? C_GRN : C_WARN : C_LINE);
}
static void gps(int x, int y)
{
	static const uint8_t SAT[6] = { 0x80, 0xC0, 0x68, 0x38, 0x78, 0x24 };

	picture(x, y, SAT, 6, 6, s_gps == 2 ? C_GRN : C_MUTE);
}
static void tick_mark(int x, int y)
{
	static const uint8_t OK[4] = { 0x02, 0x84, 0x48, 0x30 };

	picture(x, y, OK, 7, 4, C_GRN);
}

/* ---- the nodes */
static uint16_t color_of(u32 num)        /* its number's last six digits, as the phone apps do it; a dark one is made lighter, to be seen */
{
	int r = num >> 16 & 255, g = num >> 8 & 255, b = num & 255;

	while (299 * r + 587 * g + 114 * b < 100000)
		r += (255 - r) / 4 + 1, g += (255 - g) / 4 + 1, b += (255 - b) / 4 + 1;
	return RGB565(r > 255 ? 255 : r, g > 255 ? 255 : g, b > 255 ? 255 : b);
}
static uint16_t on(uint16_t c)           /* what can be read on it */
{
	return 299 * (c >> 11 << 3) + 587 * ((c >> 5 & 63) << 2) + 114 * ((c & 31) << 3) > 127000 ? C_INK : 0xFFFF;
}
static void dot(int x, int y, u32 num) { disc(x, y, 3, color_of(num)); }
static void circle(int x, int y, u32 num, uint8_t ch)    /* 25 across, with its short name; a channel with its number */
{
	char b[8];
	uint16_t c = num == TO_ALL ? C_HIGH : color_of(num), ink = num == TO_ALL ? C_GRN : on(c);
	const char *s = b;
	int n;

	if (!rows(y - 12, 25))
		return;
	disc(x, y, 12, c);
	if (num == TO_ALL)
		PutInt(Put(b, "#"), ch);
	else
		who(b, num);
	n = (int)FONT_Length(b);
	if (n < 4) {
		text(x + 1 - 3 * n, y - 3, b, ink);
		return;
	}
	x -= 9;
	for (n = 0; n < 4; n++, x += 5) {
		unsigned char g = FONT_Next(&s);
		int i = g >= '0' && g <= '9' ? g - '0' : g >= 'A' && g <= 'Z' ? g - 'A' + 10 : -1;
		const uint8_t *p = i >= 0 ? N4 + 4 * i : 0;
		for (int j = 0; j < 7; j++)
			for (int k = 0; k < 4; k++) {
				unsigned f = FONT_Index(g);
				if (p ? (j & 1 ? p[j / 2] : p[j / 2] >> 4) >> (3 - k) & 1 : (f < 64u ? F5[5u * f + (unsigned)k] : F5L[5u * (f - 64u) + (unsigned)k]) >> j & 1)
					px(x + k, y - 3 + j, ink);
			}
	}
}
static char *ago(char *o, u32 ms, bool words)            /* since then, by the radio's own clock */
{
	u32 min = (gAppsUptimeMs - ms) / 60000u;

	if (!min)
		return Put(o, "NOW");
	return Put(PutInt(o, min > 5999u ? 99 : min > 99u ? (int)(min / 60u) : (int)min), min > 99u ? words ? " HOURS" : "H" : words ? " MIN" : "M");
}
static char *path_of(char *o, const Node_t *e)
{
	if (e->hops == 255)
		return Put(o, e->net ? "INTERNET" : "");
	return e->hops ? Put(PutInt(o, e->hops), e->hops == 1 ? " HOP" : " HOPS") : Put(o, "DIRECT");
}
static char *snr_of(char *o, const Node_t *e)
{
	int q = e->snr < 0 ? -e->snr : e->snr;

	return PutInt(Put(PutInt(Put(o, e->snr < 0 ? "-" : ""), q / 4), "."), (q % 4 * 10 + 2) / 4);
}
/* metres and degrees to it, how far off that may be; false: not known */
static bool way_to(const Node_t *e, float *m, int *deg, float *off)
{
	if (!e->bits || !(s_fix.have & FIX_PLACE))
		return false;
	*m = way(s_fix.lat, s_fix.lon, e->lat, e->lon, deg);
	*off = blur(e->bits) + blur(s_rough);
	return true;
}
static const Node_t *selected(void)
{
	const Node_t *e = node_of(s_look);

	return e && e->num != s_me ? e : beside(0, true);
}
static unsigned place_in_list(const Node_t *e) { return place_of(e->num) + 1u; }
static const char *const WIND[8] = { "NORTH", "NE", "EAST", "SE", "SOUTH", "SW", "WEST", "NW" };
/* the big number: x is where it starts; its unit after it, if there is room */
static void distance(int x, int y, float m, uint16_t c)
{
	char b[12], *o = m < 160 ? PutInt(b, (int)(m * 3.28084f + 0.5f)) : tenths(b, m / 1609.344f, "");

	(void)o;
	x = digits(x, y, b, c);
	if (x < 113)
		text(x + 3, y + 11, m < 160 ? "FT" : "MI", C_DIM);
}
static void direction(char *b, float m, int deg, float off)
{
	if (m <= off || m < 5)
		Put(b, "UNCERTAIN");
	else
		PutInt(Put(Put(b, WIND[(deg * 2 + 45) / 90 % 8]), " "), deg);
}

/* ---- parts of the pages */
static void foot(const char *key, const char *what, const char *rest)
{
	text(text(4, 119, key, C_GRN) + 4, 119, what, C_TEXT);
	right(125, 119, rest, C_DIM);
}
static void tabs(int sel)
{
	static const char *const NAME[3] = { "NODE", "CHAT", "NODES" };
	static const uint8_t X[4] = { 0, 41, 81, 128 };

	box(0, 115, 128, 13, C_CARD);
	for (int i = 0; i < 3; i++) {
		if (i == sel)
			box(X[i], 115, X[i + 1] - X[i], 2, C_GRN);
		text(X[i] + 4, 119, (const char[2]){ (char)('1' + i), 0 }, i == sel ? C_GRN : C_MUTE);
		text(X[i] + 12, 119, NAME[i], i == sel ? C_TEXT : C_DIM);
	}
}
/* t's next line of up to cols letters, at a space if it can be, into out (4 * COLS + 1); where the one after it starts */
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
static int lines_of(const char *t, unsigned cols)
{
	char b[4 * COLS + 1];
	int n = 0;

	do {
		t = wrap(t, b, cols);
		n++;
	} while (*t);
	return n;
}
static const char *state(char *b)        /* how far the link is */
{
	static const char *const STATE[] = { "", "SEARCHING", "CONNECTING", "READING SERVICES", "PAIRING", "LOADING NODES ", "CONNECTED", "RETRYING", "STOPPED" };
	char *o = Put(b, STATE[s_phase]);

	if (s_phase == P_SYNC)
		PutInt(o, s_nodes);
	if (s_phase == P_WAIT && D->tries)
		PutInt(Put(o, "  TRY "), D->tries + 1);
	return b;
}
/* our node: its battery and its GPS, a picture and a word each; else how far the link is. Only what is known */
static void own_row(int y)
{
	char b[4 * COLS + 1];

	box(0, y, 128, 11, C_LOW);
	if (s_phase != P_READY) {
		text(4, y + 2, state(b), s_phase == P_STOP ? C_WARN : C_TEXT);
		return;
	}
	if (s_batt != 255) {
		battery(4, y + 2, s_batt);
		put_batt(b);
		text(22, y + 2, b, s_batt <= 20 ? C_WARN : C_TEXT);
	}
	if (s_gps) {
		gps(50, y + 2);
		text(59, y + 2, s_gps == 1 ? "OFF" : s_gps == 3 ? "NONE" : "GPS", s_gps == 2 ? C_TEXT : C_MUTE);
	}
	if (s_me) {
		who(b, s_me);
		right(125, y + 2, b, C_DIM);
	}
}
/* where there is no message yet: what to do, or why there is no link */
static void nothing_yet(int y)
{
	if (s_phase != P_WAIT && s_phase != P_STOP) {
		middle(y, "NO MESSAGES", C_TEXT);
		if (writes())
			middle(y + 14, "MENU: WRITE", C_DIM);
		if (s_keep.look == CHAT)
			middle(y + 25, "2: CONVERSATIONS", C_DIM);
		if (writes())
			middle(y + (s_keep.look == CHAT ? 36 : 25), "7: QUICK REPLIES", C_DIM);
		middle(y + (s_keep.look == CHAT ? 47 : 36), "5: KEY HELP", C_DIM);
	} else {
		middle(y - 8, "NOT CONNECTED", C_TEXT);
		if (D->note)
			middle(y + 6, D->note, C_WARN);
		middle(y + 20, s_phase == P_STOP ? "MENU: RETRY" : "RETRYING", s_phase == P_STOP ? C_GRN : C_DIM);
	}
}
static const char *kind_of(char *b, const Msg_t *m)      /* to whom, if it is not simply the first channel */
{
	if (m->direct)
		return s_only ? "" : "TO YOU";
	if (m->kind == 2)
		return "REACTION";
	b[0] = 0;
	if (s_only)
		;
	else if (m->ch < 8 && D->chan[m->ch][0])
		put_n(b, D->chan[m->ch], 9);
	else if (m->ch)
		PutInt(Put(b, "CH "), m->ch);
	return b;
}
/* what is only for one: encrypted with the keys of the two (green), or only with the channel's, which others have too (open) */
static void lock(int x, int y, bool shut)
{
	static const uint8_t L[2][7] = { { 0x70, 0x80, 0x80, 0xF8, 0xF8, 0xF8, 0x00 }, { 0x70, 0x88, 0x88, 0xF8, 0xD8, 0xF8, 0x00 } };

	picture(x, y, L[shut], 5, 7, shut ? C_GRN : C_WARN);
}
static bool locks(const Msg_t *m) { return m->direct && (!m->mine || (m->st != S_WAIT && m->st < S_FAILED)); }      /* known only once it is sent */
static bool shut_to(u32 num) { const Node_t *e = node_of(num); return e && e->key && D->keys; }
static bool done(const Msg_t *m) { return m->st == S_HEARD || m->st == S_THERE; }
static uint16_t became_color(const Msg_t *m) { return m->st >= S_FAILED ? C_WARN : m->st >= S_HEARD ? C_GRN : C_MUTE; }
static void name_of(char *b, u32 num, unsigned max)      /* TO_ALL: ours, YOU */
{
	target_name(b, num, 0, max);
}
static int name_row(int x, int y, const Node_t *e, unsigned max, uint16_t c)     /* and a star after a favorite's */
{
	static const uint8_t STAR[7] = { 0x10, 0x10, 0xFE, 0x7C, 0x38, 0x6C, 0x44 };
	char b[4 * COLS + 1];

	name_of(b, e->num, max - 2u * e->fav);
	x = text(x, y, b, c);
	if (!e->fav)
		return x;
	picture(x + 1, y, STAR, 7, 7, RGB565(255, 214, 64));
	return x + 9;
}
/* what there is to say on the last row before the hints: true if something is */
static bool note(int y)
{
	if (!s_note)
		return false;
	box(0, y, 128, 12, C_HIGH);
	middle(y + 3, s_note, C_WARN);
	return true;
}

/* ---- CHAT: the messages one under the other, newest at the bottom */
static int chat_height(const Msg_t *m)
{
	int h = 9 * lines_of(m->text, m->mine ? 17 : 15) + 4;

	return m->mine ? h + 13 : h + 9 < 27 ? 29 : h + 11;
}
static void chat(void)
{
	char b[4 * COLS + 1], k[4 * COLS + 1];
	int y = 114 + 9 * s_scroll - (s_note ? 11 : 0);

	if (!shown_n())
		nothing_yet(54);
	for (const Msg_t *m = msg_first(); m && y > 22; m = msg_next(m)) {
		if (!in_view(m))
			continue;
		int h = chat_height(m), n = 0, w = 0;
		y -= h;
		if (!rows(y, h))
			continue;
		n = lines_of(m->text, m->mine ? 17 : 15);
		const char *t = m->text;
		for (int l = 0; l < n; l++) {
			t = wrap(t, b, m->mine ? 17 : 15);
			w = (int)cols_of(b) > w ? (int)cols_of(b) : w;
		}
		int x = m->mine ? 119 - 6 * w : 29, top = m->mine ? y : y + 9;
		if (m->mine) {
			ours(b, m);
			right(done(m) ? 116 : 125, y + 9 * n + 6, b, became_color(m));
			if (locks(m))
				lock((done(m) ? 116 : 125) - 6 * (int)cols_of(b) - 7, y + 9 * n + 6, m->key);
			if (done(m))
				tick_mark(118, y + 9 * n + 8);
		} else {
			circle(14, y + 13, m->from, 0);
			Put(ago(b, m->ms, true), " ");
			int e = text(text(29, y, b, C_MUTE), y, kind_of(k, m), m->kind ? C_BLUE : C_DIM);
			if (locks(m))
				lock(e + (s_only ? 0 : 3), y, m->key);
		}
		card(x, top, 6 * w + 7, 9 * n + 4, m->mine ? C_DEEP : C_CARD);
		t = m->text;
		for (int l = 0; l < n; l++) {
			t = wrap(t, b, m->mine ? 17 : 15);
			text(x + 4, top + 3 + 9 * l, b, C_TEXT);
		}
	}
	box(0, 11, 128, 12, C_BG);
	own_row(11);
	(void)note(103);
	tabs(1);
}
static char *short_way(char *b, float m)
{
	if (m > 1609344.0f)
		return PutInt(b, (int)(m / 1609.344f));
	return m < 160 ? Put(PutInt(b, (int)(m * 3.28084f + 0.5f)), "FT") : tenths(b, m / 1609.344f, "MI");
}
static void sorted_by(char *b, const Node_t *e)          /* the column at the right */
{
	float m, off;
	int deg;

	b[0] = 0;
	if (s_keep.order == BY_MILES) {
		if (way_to(e, &m, &deg, &off))
			short_way(b, m);
	} else if (s_keep.order == BY_SIGNAL && !e->hops && e->snr != -128)
		Put(snr_of(b, e), "DB");
	else if (s_keep.order == BY_HOPS || (s_keep.order == BY_SIGNAL && e->hops != 255))
		path_of(b, e);
	else
		since(b, e->heard, false);
}
static void chat_nodes(void)
{
	char b[4 * COLS + 1];
	const Node_t *sel = selected(), *e = sel, *p;
	float m, off;
	int deg;

	if (e && (p = beside(e, false)))
		e = p;
	if (!e)
		middle(50, "NO NODES", C_DIM);
	for (int y = 11; e && y < 115; y += 26, e = beside(e, true)) {
		if (!rows(y, 26))
			continue;
		if (e == sel) {
			box(0, y, 128, 26, C_HIGH);
			box(0, y, 2, 26, C_GRN);
		}
		circle(15, y + 12, e->num, 0);
		name_row(31, y + 4, e, 15, C_TEXT);
		path_of(b, e);
		int x = text(31, y + 15, b, C_DIM) + 4;
		if (s_keep.order == BY_SIGNAL && !e->hops && e->snr != -128) {
			Put(snr_of(b, e), "DB");
			right(126, y + 15, b, C_GRN);
			continue;
		}
		since(b, e->heard, false);
		right(126, y + 15, b, C_DIM);
		if (way_to(e, &m, &deg, &off)) {
			short_way(b, m);
			text(x > 73 ? x : 73, y + 15, b, C_GRN);
		}
	}
	tabs(2);
}

/* ---- one node: with a compass if it is known where it is */
static void head(const Node_t *e, int y)
{
	circle(16, y, e->num, 0);
	name_row(33, y - 9, e, 15, C_TEXT);
}
static void tile(int x, int y, int w, const char *what, const char *val, uint16_t c)
{
	card(x, y, w, 24, C_CARD);
	text(x + 4, y + 4, what, C_DIM);
	text(x + 4, y + 13, val, c);
}
static void node_foot(void)
{
	foot("MENU", "WRITE", "8 TRACE");
}
static void tiles(const Node_t *e)       /* where it is isn't known */
{
	char b[4 * COLS + 1];

	head(e, 28);
	if (since(Put(b, "HEARD "), e->heard, false) == b + 6)
		b[0] = 0;
	text(33, 30, b, C_DIM);
	card(3, 43, 122, 24, C_CARD);
	middle(47, !e->bits ? "NO POSITION SHARED" : "LOCAL NODE HAS NO", C_DIM);
	middle(56, !e->bits ? "BY THIS NODE" : "POSITION", C_DIM);
	path_of(b, e);
	tile(3, 70, e->batt == 255 ? 122 : 60, "PATH", b[0] ? b : "UNKNOWN", C_TEXT);
	if (e->batt != 255) {
		if (e->batt > 100)
			Put(b, "USB");
		else
			Put(PutInt(b, e->batt), "%");
		tile(65, 70, 60, "BATTERY", b, e->batt <= 20 ? C_WARN : C_TEXT);
		battery(105, 83, e->batt);
	}
	if (e->snr != -128) {
		card(3, 97, 122, 15, C_CARD);
		text(7, 101, e->hops && e->hops != 255 ? "LAST HOP" : "SIGNAL", C_DIM);
		Put(snr_of(b, e), " DB");
		text(61, 101, b, C_TEXT);
		bars(110, 100, e);
	}
	node_foot();
}
static void signal_row(const Node_t *e, int y)           /* what our node heard may be the one that passed it on: LAST */
{
	char b[4 * COLS + 1];

	if (e->snr != -128) {
		Put(snr_of(Put(b, e->hops && e->hops != 255 ? "LAST " : "SNR "), e), "DB");
		bars(text(8, y, b, C_TEXT) + 1, y - 1, e);
	}
	if (e->batt != 255) {
		if (e->batt > 100)
			Put(b, "USB");
		else
			Put(PutInt(b, e->batt), "%");
		right(125, y, b, e->batt <= 20 ? C_WARN : C_TEXT);
		battery(125 - 6 * (int)cols_of(b) - 17, y, e->batt);
	}
}
static void node_page(void)
{
	char b[4 * COLS + 1], *o;
	const Node_t *e = selected();
	float m, off;
	int deg;

	if (!e) {
		middle(50, "NO NODES", C_DIM);
		return;
	}
	if (!way_to(e, &m, &deg, &off)) {
		tiles(e);
		return;
	}
	bool sure = m > off && m >= 5;
	direction(b, m, deg, off);
	if (s_keep.look == SCOPE) {
		ring(64, 56, 41, mix(C_GRN, C_BG, 10));
		for (int k = 0; k < 36; k++)
			line(64 + east(10 * k, k % 9 ? 38 : 35), 56 + down(10 * k, k % 9 ? 38 : 35), 64 + east(10 * k, 40), 56 + down(10 * k, 40), mix(C_GRN, C_BG, k % 9 ? 8 : 14));
		if (!sure || (deg > 25 && deg < 335))
			text(62, 24, "N", C_DIM);
		if (!sure || deg < 155 || deg > 205)
			text(62, 82, "S", C_DIM);
		if (sure)
			arrow(64 + east(deg, 31), 56 + down(deg, 31), 9, deg, C_GRN);
		int w = 0;
		if (m < 160)
			PutInt(b, (int)(m * 3.28084f + 0.5f));
		else
			tenths(b, m / 1609.344f, "");
		for (o = b; *o; o++)
			w += *o == '.' ? 7 : 14;
		(void)digits(64 - w / 2, 41, b, C_TEXT);
		middle(62, m < 160 ? "FEET" : "MILES", C_DIM);
		if (off > 0) {
			miles(Put(b, "+-"), off);
			middle(72, b, C_MUTE);
		}
		if (e->hops != 255) {
			text(2, 15, "HOPS", C_MUTE);
			PutInt(b, e->hops);
			text(2, 25, b, C_TEXT);
		}
		if (e->batt != 255) {
			right(127, 15, "BATT", C_MUTE);
			if (e->batt > 100)
				Put(b, "USB");
			else
				Put(PutInt(b, e->batt), "%");
			right(127, 25, b, e->batt <= 20 ? C_WARN : C_TEXT);
		}
		if (e->snr != -128) {
			text(2, 83, e->hops && e->hops != 255 ? "LAST" : "SNR", C_MUTE);
			snr_of(b, e);
			text(2, 92, b, C_TEXT);
		}
		since(b, e->heard, false);
		if (b[0]) {
			right(127, 83, "HEARD", C_MUTE);
			right(127, 92, b, C_TEXT);
		}
		box(0, 102, 128, 26, C_CARD);
		dot(7, 109, e->num);
		int x = name_row(15, 106, e, 18, C_TEXT);
		direction(b, m, deg, off);
		if (sure && x + 6 * (int)cols_of(b) < 124)
			right(125, 106, b, C_GRN);
		node_foot();
		return;
	}
	ring(32, 44, 29, C_LINE);
	for (int k = 0; k < 24; k++)
		line(32 + east(15 * k, k % 6 ? 26 : 24), 44 + down(15 * k, k % 6 ? 26 : 24), 32 + east(15 * k, 28), 44 + down(15 * k, 28), k % 6 ? C_MUTE : C_TEXT);
	text(30, 22, "N", C_TEXT);
	text(49, 41, "E", C_MUTE);
	text(30, 60, "S", C_MUTE);
	text(10, 41, "W", C_MUTE);
	if (sure)
		arrow(32, 44, 14, deg, C_GRN);
	else
		text(30, 41, "?", C_WARN);
	distance(70, 16, m, C_GRN);
	text(70, 41, b, sure ? C_TEXT : C_WARN);
	if (m < 1000)
		Put(PutInt(b, (int)(m + 0.5f)), " M");
	else
		tenths(b, m / 1000, " KM");
	text(70, 52, b, C_DIM);
	if (off > 0) {
		miles(Put(b, "+-"), off);
		text(70, 63, b, C_DIM);
	} else if (e->at) {
		since(b, e->at, false);
		text(70, 63, b, C_DIM);
	}
	box(0, 77, 128, 38, C_CHAR);
	box(0, 77, 3, 38, C_GRN);
	circle(17, 90, e->num, 0);
	name_row(33, 81, e, 15, C_TEXT);
	path_of(b, e);
	text(33, 92, b, C_DIM);
	since(b, e->heard, false);
	right(125, 92, b, C_DIM);
	signal_row(e, 105);
	node_foot();
}

/* ---- WHEEL: one large, the others small above and below it */
static void small_message(const Msg_t *m, int y)
{
	char b[4 * COLS + 1];

	if (!rows(y - 1, 9))
		return;
	if (m->mine) {
		text(4, y, "YOU", C_MUTE);
		put_n(b, m->text, 15);
		text(26, y, b, C_DIM);
		if (done(m))
			tick_mark(118, y + 2);
		return;
	}
	dot(7, y + 3, m->from);
	put_n(b, m->text, 15);
	text(15, y, b, C_DIM);
	ago(b, m->ms, false);
	right(125, y, b, C_MUTE);
}
static void wheel(void)
{
	char b[4 * COLS + 1], k[4 * COLS + 1];
	const Msg_t *m = shown(s_scroll), *o;

	if (s_phase == P_READY) {                /* what is on the air */
		for (int i = 0; i < 74; i++) {
			int h = 4 * W->air[i] > 19 ? 19 : W->air[i] ? 4 * W->air[i] : 1;
			box(4 + i, 34 - h, 1, h, C_DEEP);
			box(4 + i, 34 - h, 1, 1, C_GRN);
		}
		box(4, 34, 74, 1, C_LINE);
		if (s_batt != 255) {
			battery(86, 15, s_batt);
			put_batt(b);
			right(125, 15, b, s_batt <= 20 ? C_WARN : C_TEXT);
		}
		if (s_gps) {
			gps(90, 27);
			right(125, 27, s_gps == 1 ? "OFF" : s_gps == 3 ? "NONE" : "GPS", s_gps == 2 ? C_TEXT : C_MUTE);
		}
	} else
		own_row(17);
	if (!m) {
		box(0, 41, 128, 62, C_CHAR);
		box(0, 41, 3, 62, s_phase == P_READY ? C_GRN : C_WARN);
		nothing_yet(s_phase == P_READY ? 62 : 57);
	} else {
		bool big = cols_of(m->text) <= 13u;
		int n = big ? 1 : lines_of(m->text, 19), h = big ? 49 : 31 + 9 * n, y = 53;
		if (n > 2)
			y = 102 - h;
		if (y < 12)
			y = 12;
		if (n > 8)                           /* all of a long one, no more around it */
			h = 104;
		if (y > 50 && (o = shown(s_scroll + 1)))
			small_message(o, 41);
		if (n <= 8 && s_scroll)
			small_message(shown(s_scroll - 1), 106);
		uint16_t c = m->mine ? became_color(m) : C_GRN;
		box(0, y - (y > 12 && y < 53), 128, h + (y > 12 && y < 53), C_CHAR);
		box(0, y - (y > 12 && y < 53), 3, h + (y > 12 && y < 53), c);
		int t = y + 28;
		if (n > 8) {
			t = y + 13;
			n = 10;
		} else
			circle(17, y + 14, m->mine ? m->from : m->from, m->ch);
		name_of(b, m->mine && s_me ? s_me : m->from, locks(m) ? 14 : 15);
		if (locks(m))
			lock(120, y + (n > 9 ? 3 : 5), m->key);
		if (m->mine)
			Put(b, m->direct ? "YOU TO" : "YOU");
		text(n > 9 ? 8 : 33, y + 5 - (n > 9 ? 2 : 0), b, C_TEXT);
		if (n <= 9) {
			if (m->mine)
				ours(k, m);
			if (m->mine && cols_of(k) > 15u)     /* YOU TO, and whom below it */
				memcpy(b, k + 3, len_of(k) - 2u), Put(k, b);
			text(33, y + 16, m->mine ? k : kind_of(k, m), m->mine ? c : m->kind ? C_BLUE : C_DIM);
		}
		ago(b, m->ms, false);
		if (!m->mine || cols_of(k) < 12u)
			right(125, y + (n > 9 ? 3 : 16), b, C_GRN);
		if (big)
			(void)large(8, y + 32, m->text, C_TEXT);
		else {
			const char *p = m->text;
			for (int l = 0; l < n && *p; l++) {
				if (n > 9) {                 /* as much as fits a row: 200 letters are 10 of them */
					put_n(b, p, 20);
					p += len_of(b);
				} else
					p = wrap(p, b, 19);
				text(n > 9 ? 6 : 8, t + 9 * l, b, C_TEXT);
			}
		}
	}
	if (!note(116))
		foot(writes() || s_phase == P_STOP ? "MENU" : "", writes() ? "WRITE" : s_phase == P_STOP ? "RETRY" : "", "");
	if (!s_note) {
		text(84, 119, "2", C_GRN);
		text(95, 119, "CHATS", C_DIM);
	}
}
static void small_node(const Node_t *e, int y, bool sel)
{
	char b[4 * COLS + 1];

	if (!e || !rows(y - 2, 12))
		return;
	if (sel) {
		box(0, y - 2, 128, 12, C_HIGH);
		box(0, y - 2, 2, 12, C_GRN);
	}
	dot(7, y + 3, e->num);
	sorted_by(b, e);
	int n = 18 - (int)len_of(b);
	name_row(15, y, e, n < 14 ? (unsigned)n : 14u, sel ? C_TEXT : C_DIM);
	right(125, y, b, sel ? C_TEXT : C_MUTE);
}
static void wheel_nodes(void)
{
	char b[4 * COLS + 1];
	const Node_t *e = selected(), *p, *q;
	float m, off;
	int deg;

	if (!e) {
		middle(50, "NO NODES", C_DIM);
		return;
	}
	p = beside(e, false);
	small_node(p, 28, false);
	small_node(p ? beside(p, false) : 0, 16, false);
	q = beside(e, true);
	small_node(q, 101, false);
	small_node(q ? beside(q, true) : 0, 113, false);
	box(0, 40, 128, 57, C_CHAR);
	box(0, 40, 3, 57, C_GRN);
	circle(17, 54, e->num, 0);
	name_row(33, 45, e, 15, C_TEXT);
	path_of(b, e);
	text(33, 56, b, C_DIM);
	since(b, e->heard, false);
	right(125, 56, b, C_DIM);
	if (!way_to(e, &m, &deg, &off)) {
		text(8, 72, "POSITION UNKNOWN", C_DIM);
		signal_row(e, 85);
		return;
	}
	bool sure = m > off && m >= 5, room = m < 160 ? m > 30 : m < 160934.4f;
	distance(8, 72, m, C_GRN);
	if (room || m < 30) {
		int x = m >= 160 && m < 16093.4f ? 60 : m < 160 && m > 30 ? 70 : 57;
		if (sure)
			text(x, 73, WIND[(deg * 2 + 45) / 90 % 8], C_TEXT);
		if (e->batt <= 100) {
			Put(PutInt(b, e->batt), "%");
			text(x, 84, b, e->batt <= 20 ? C_WARN : C_TEXT);
		}
	}
	ring(112, 80, 11, C_LINE);
	if (sure)
		arrow(112, 80, 9, deg, C_GRN);
	else
		text(110, 77, "?", C_WARN);
}

/* ---- SCOPE: the nodes where they are, ours in the middle, and the lines of an old tube */
static void survey(const Node_t *want)
{
	static const uint16_t STEP[] = { 1, 2, 5, 10, 25, 50, 75, 150, 300, 1000, 3000, 13000 };
	unsigned in[12] = { 0 }, all = 0, i = 0;
	float m, off;
	int deg;

	for (const Node_t *e = node_first(); e; e = node_next(e)) {
		if (e->num == s_me || !way_to(e, &m, &deg, &off))
			continue;
		all++;
		for (unsigned k = 0; k < 12; k++)
			in[k] += m <= STEP[k] * 1609.344f;
	}
	while (i < 11 && in[i] * 10u < all * 9u)         /* nine of ten are in it, the others at its edge */
		i++;
	if (want && way_to(want, &m, &deg, &off))
		while (i < 11 && m > STEP[i] * 1609.344f)
			i++;
	s_reach = STEP[i];
	int n = 0;
	for (const Node_t *e = node_first(); e && n < NODES; e = node_next(e), n++) {
		W->dot[n][0] = 127;
		if (e->num == s_me || !way_to(e, &m, &deg, &off))
			continue;
		m = m * 40 / (s_reach * 1609.344f);
		int r = m > 42 ? 42 : (int)(m + 0.5f);
		W->dot[n][0] = (int8_t)east(deg, r);
		W->dot[n][1] = (int8_t)down(deg, r);
	}
}
static void beam(void)
{
	for (int i = 0; i < 6; i++) {
		int d = s_sweep * 10 + 360 - 14 * i;
		s_beam[i][0] = (int8_t)east(d, 100);
		s_beam[i][1] = (int8_t)down(d, 100);
	}
}
static void scope(int x, int y, int r, const Node_t *sel)
{
	if (!rows(y - r - 4, 2 * r + 9))
		return;
	if (s_phase == P_READY)
		for (int j = -r; j <= r; j++)
			for (int i = -r; i <= r && rows(y + j, 1); i++) {
				if (i * i + j * j >= r * r)
					continue;
				for (int k = 0; k < 5; k++)      /* behind the beam's front edge, before its next one back */
					if (s_beam[k][0] * j - s_beam[k][1] * i <= 0 && s_beam[k + 1][0] * j - s_beam[k + 1][1] * i > 0) {
						px(x + i, y + j, mix(C_GRN, C_BG, 6 - k));
						break;
					}
			}
	for (int i = -r; i <= r; i++) {
		px(x + i, y, mix(C_GRN, C_BG, 3));
		px(x, y + i, mix(C_GRN, C_BG, 3));
	}
	ring(x, y, r / 3, mix(C_GRN, C_BG, 5));
	ring(x, y, 2 * r / 3, mix(C_GRN, C_BG, 5));
	ring(x, y, r, mix(C_GRN, C_BG, 10));
	int n = 0, at_sel = -1;
	for (const Node_t *e = node_first(); e && n < NODES; e = node_next(e), n++) {
		if (e == sel)
			at_sel = n;
		if (W->dot[n][0] != 127)
			disc(x + W->dot[n][0] * r / 42, y + W->dot[n][1] * r / 42, r > 35 ? 2 : 1, color_of(e->num));
	}
	disc(x, y, 2, C_TEXT);
	if (at_sel >= 0 && W->dot[at_sel][0] != 127) {
		x += W->dot[at_sel][0] * r / 42;
		y += W->dot[at_sel][1] * r / 42;
		disc(x, y, 2, color_of(sel->num));
		ring(x, y, 5, C_TEXT);
	}
}
static bool opened(void) { return shown_n() && gAppsUptimeMs - s_open_ms < 15000u; }     /* the message as large as it needs */
static void scope_page(void)
{
	char b[4 * COLS + 1], k[4 * COLS + 1];
	const Msg_t *m = shown(s_scroll);
	int n = m && opened() ? lines_of(m->text, 20) : 1, y = 113 - 9 * n - (n > 1 ? 2 : 0);

	if (y < 13)
		y = 13;
	if (s_phase != P_READY && !m) {
		own_row(17);
		nothing_yet(56);
	} else {
		scope(44, 56, 42, 0);
		text(42, 16, "N", C_DIM);
		if (s_phase != P_READY)
			middle(53, state(b), C_WARN);
		else if (!(s_fix.have & FIX_PLACE)) {
			text(8, 66, "LOCAL NODE HAS", C_WARN);
			text(8, 76, "NO POSITION", C_WARN);
		}
		if (s_batt != 255 && s_phase == P_READY) {
			battery(92, 17, s_batt);
			put_batt(b);
			text(92, 27, b, s_batt <= 20 ? C_WARN : C_TEXT);
		}
		if (s_gps && s_phase == P_READY) {
			gps(92, 42);
			text(101, 42, s_gps == 1 ? "OFF" : s_gps == 3 ? "NONE" : "GPS", s_gps == 2 ? C_TEXT : C_MUTE);
		}
		if (s_fix.have & FIX_PLACE && y >= 80) {
			text(90, 61, "RANGE", C_MUTE);
			Put(PutInt(b, s_reach), s_reach < 1000u ? " MI" : "");
			text(90, 71, b, C_TEXT);
		}
	}
	box(0, y, 128, 128 - y, C_CARD);
	if (m) {
		if (m->mine) {
			text(4, y + 4, "YOU", C_DIM);
			if (locks(m))
				lock(24, y + 4, m->key);
			ours(k, m);
			right(125, y + 4, cols_of(k) > 15u ? k + 3 : k, became_color(m));
		} else {
			dot(7, y + 7, m->from);
			name_of(b, m->from, 14);
			int x = text(15, y + 4, b, C_DIM);
			if (locks(m)) {
				lock(x + 1, y + 4, m->key);
				x += 7;
			}
			ago(b, m->ms, false);
			right(125, y + 4, b, C_GRN);
			if (m->direct && x < 60 && !s_only)
				text(x + 6, y + 4, "TO YOU", C_BLUE);
		}
		const char *t = m->text;
		for (int l = 0; l < n; l++) {
			t = wrap(t, b, 20);
			if (l == n - 1 && *t) {          /* the rest when UP or DOWN is pressed */
				b[0] = 0;
				put_n(b, m->text, 18);
				if (n == 1)
					Put(b, "..");
			}
			text(4, y + 15 + 9 * l, b, C_TEXT);
		}
	} else if (s_phase == P_READY)
		text(4, y + 4, "NO MESSAGES", C_DIM);
	if (!m)
		foot(writes() || s_phase == P_STOP ? "MENU" : "", writes() ? "WRITE" : s_phase == P_STOP ? "RETRY" : "", "2 CHATS");
	(void)note(90);
}
static void scope_nodes(void)
{
	char b[4 * COLS + 1];
	const Node_t *sel = selected(), *e = sel, *p;
	float m, off;
	int deg;

	if (!e) {
		middle(50, "NO NODES", C_DIM);
		return;
	}
	scope(31, 44, 29, sel);
	if (way_to(e, &m, &deg, &off)) {
		distance(68, 16, m, C_GRN);
		direction(b, m, deg, off);
		text(68, 41, b, m > off && m >= 5 ? C_TEXT : C_WARN);
	} else {
		text(68, 19, "POSITION", C_DIM);
		text(68, 30, "UNKNOWN", C_DIM);
	}
	path_of(b, e);
	text(68, 52, b, C_DIM);
	if (e->batt <= 100) {
		battery(68, 63, e->batt);
		Put(PutInt(b, e->batt), "%");
		text(86, 63, b, e->batt <= 20 ? C_WARN : C_TEXT);
	}
	if ((p = beside(e, false)))
		e = p;
	for (int y = 81; e && y < 124; y += 12, e = beside(e, true))
		small_node(e, y, e == sel);
}

/* ---- writing */
/* the end of what is typed: from which letter, so that it fills so many rows of so many letters */
static void typing(int x, int y, int cols, int rows_n, int step, bool big)
{
	char b[8];
	int n = (int)cols_of(s_te.buf), first = n / cols >= rows_n ? (n / cols - rows_n + 1) * cols : 0, i = 0;
	bool open = s_te.tap_key >= 0 && gAppsUptimeMs - s_te.tap_ms < TEXT_TAP_MS && n;     /* the last letter can still change */
	int cur = open ? n - 1 : n;

	for (const char *t = s_te.buf; ; i++) {
		int cx = x + (i - first) % cols * (big ? 9 : 6), cy = y + (i - first) / cols * step;
		bool end = !*t;
		if (!end) {
			unsigned l = 1;
			b[0] = *t++;
			while (((uint8_t)*t & 0xC0u) == 0x80u && l < 5)
				b[l++] = *t++;
			b[l] = 0;
		} else
			b[0] = 0;
		if (i >= first && (!end || i == cur)) {
			if (i == cur)
				box(cx - 1, cy - 1, big ? 10 : 7, big ? 15 : 9, C_GRN);
			if (big)
				(void)large(cx, cy, b, i == cur ? C_INK : C_TEXT);
			else
				text(cx, cy, b, i == cur ? C_INK : C_TEXT);
		}
		if (end)
			break;
	}
}
static void write_page(void)
{
	char b[4 * COLS + 1];
	const char *mode = CASE[s_case];

	target_name(b, s_to_num, s_to_ch, s_keep.look == CHAT ? 15 : 10);
	if (s_editing)
		PutInt(Put(b, "REPLY "), s_editing);
	if (s_keep.look == CHAT) {
		if (s_editing)
			circle(16, 26, TO_ALL, s_editing);
		else
			circle(16, 26, s_to_num, s_to_ch);
		text(33, 18, b, C_TEXT);
		text(33, 29, s_editing ? "MAX 31 CHARS" : s_to_num == TO_ALL ? "CHANNEL MESSAGE" : "DIRECT MESSAGE", C_BLUE);
		if (s_to_num != TO_ALL && !s_editing)
			lock(119, 29, shut_to(s_to_num));
		card(3, 42, 122, 49, C_CARD);
		typing(8, 47, 19, 4, 11, false);
		PutInt(Put(PutInt(b, (int)len_of(s_te.buf)), " OF "), s_te.max);
		text(4, 95, b, C_DIM);
		right(125, 95, mode, C_GRN);
		box(4, 106, 120, 3, C_HIGH);
		box(4, 106, s_te.max ? 120 * (int)len_of(s_te.buf) / s_te.max : 0, 3, C_GRN);
		box(0, 115, 128, 13, C_CARD);
	} else {
		int y = 16;
		if (s_keep.look == SCOPE) {
			for (int i = 3; i >= 0; i--) {   /* the last ones said */
				const Msg_t *m = shown(i);
				if (!m)
					continue;
				small_message(m, y);
				y += 11;
			}
			box(0, 62, 128, 53, C_CARD);
			box(0, 62, 128, 1, C_GRN);
			y = 66;
		}
		int x = text(4, y, s_editing ? "" : "TO", C_MUTE);
		bool one = s_to_num != TO_ALL && !s_editing;
		if (one)
			dot(x + 6, y + 3, s_to_num);
		x = text(x + (one ? 14 : 4), y, b, C_TEXT);
		if (one)
			lock(x + 2, y, shut_to(s_to_num));
		if (s_keep.look == SCOPE) {
			typing(4, 78, 20, 3, 11, false);
			right(125, y, mode, C_GRN);
		} else {
			box(0, 28, 128, 85, C_CHAR);
			box(0, 28, 3, 85, C_GRN);
			typing(8, 34, 13, 5, 16, true);
			right(125, y, mode, C_GRN);
		}
	}
	foot("MENU", s_editing ? "SAVE" : "SEND", "* DELETE");
}
static void to_page(void)
{
	char b[4 * COLS + 1];
	unsigned top = s_pick > 4u ? s_pick - 4u : 0;

	for (int i = 0; i < 8; i++) {
		int y = 15 + 12 * i;
		u32 num;
		uint8_t ch;
		bool sel = top + (unsigned)i == s_pick;
		if (!rows(y - 2, 12) || !target(top + (unsigned)i, &num, &ch))
			continue;
		if (sel) {
			box(0, y - 2, 128, 12, C_HIGH);
			box(0, y - 2, 2, 12, C_GRN);
		}
		target_name(b, num, ch, 18);
		if (num != TO_ALL)
			dot(8, y + 3, num);
		text(num == TO_ALL ? 5 : 16, y, b, sel ? C_TEXT : C_DIM);
	}
	foot("MENU", "WRITE", "2-9 FIND");
}

static void chats_page(void)             /* which conversation to read */
{
	char b[4 * COLS + 1];
	chat_now();
	unsigned top = s_chat > 4u ? s_chat - 4u : 0;

	for (unsigned i = top; i < top + (s_keep.look == CHAT ? 7u : 8u); i++) {
		int y = 15 + 12 * (int)(i - top), n = 0, new = 0;
		u32 num = 0;
		uint8_t ch = 0;
		bool sel = i == s_chat;
		if (!rows(y - 2, 12) || (i && !talk(i - 1u, &num, &ch)))
			continue;
		if (sel) {
			box(0, y - 2, 128, 12, C_HIGH);
			box(0, y - 2, 2, 12, C_GRN);
		}
		for (const Msg_t *m = msg_first(); m; m = msg_next(m))
			if (!i || of(m, num, ch)) {
				n++;
				new += !m->seen;
			}
		if (!i)
			Put(b, "ALL MESSAGES");
		else
			target_name(b, num, ch, num == TO_ALL ? 14 : 12);
		if (i && num != TO_ALL)
			dot(8, y + 3, num);
		text(i && num != TO_ALL ? 16 : 5, y, b, sel ? C_TEXT : C_DIM);
		if (n) {
			Put(PutInt(b, new ? new : n), new ? " NEW" : "");
			right(125, y, b, new ? C_GRN : C_MUTE);
		}
	}
	if (s_keep.look == CHAT) {
		text(text(4, 103, "MENU", C_GRN) + 4, 103, "OPEN", C_TEXT);
		right(125, 103, "7 QUICK", C_DIM);
		tabs(1);
	} else
		foot("MENU", "OPEN", "2 BACK");
}

/* ---- quick replies, and the way to a node: the same in every look */
static void quick_page(void)
{
	char b[4 * COLS + 1];
	int x = text(4, 15, "TO", C_MUTE);

	target_name(b, s_to_num, s_to_ch, 14);
	if (s_to_num != TO_ALL)
		dot(x + 6, 18, s_to_num);
	x = text(x + (s_to_num == TO_ALL ? 4 : 14), 15, b, C_TEXT);
	if (s_to_num != TO_ALL)
		lock(x + 2, 15, shut_to(s_to_num));
	for (int i = 0; i < QUICK; i++) {
		int y = 28 + 11 * i;
		if (i == s_slot)
			box(0, y - 2, 128, 11, C_HIGH);
		text(4, y, (const char[2]){ (char)('1' + i), 0 }, C_GRN);
		put_n(b, W->quick[i][0] ? W->quick[i] : "EMPTY", 18);
		text(16, y, b, !W->quick[i][0] ? C_MUTE : i == s_slot ? C_TEXT : C_DIM);
	}
	foot("MENU", "SEND", "* EDIT");
}
static void way_page(void)
{
	char b[4 * COLS + 1];
	const Trace_t *t = way_to_it();
	int n = way_lines();

	dot(7, 18, s_look);
	name_of(b, s_look, 18);
	text(15, 15, b, C_TEXT);
	if (!n) {
		u32 s = t ? (gAppsUptimeMs - t->ms) / 1000u : 0;
		bool lost = t && t->st > S_THERE;
		card(3, 45, 122, 38, C_CARD);
		middle(52, !t ? s_phase == P_READY ? "QUEUED" : "NOT CONNECTED" : t->st == S_ALONE ? "NO ACK" : lost ? "FAILED" : "REQUESTING ROUTE", lost ? C_WARN : C_TEXT);
		if (!t)
			Put(b, s_phase == P_READY ? "LIMIT: 1 EVERY 30 S" : "REQUEST QUEUED");
		else if (lost)
			Put(b, t->st == S_ALONE ? "OUT OF RANGE OR OFF" : "REJECTED BY NODE");
		else
			Put(PutInt(b, (int)s), " S");
		middle(67, b, C_DIM);
	}
	for (int k = 0; k < 9 && s_line + k < n; k++) {
		int i = s_line + k, y = 28 + 10 * k, w = i > 1 + t->there, hops = w ? t->back : t->there;
		if (w)
			i -= 2 + t->there;
		if (!rows(y - 1, 10))
			continue;
		if (!i) {                            /* from the one to the other */
			box(0, y - 1, 128, 9, C_CARD);
			text(4, y, w ? "RETURN" : "OUTBOUND", C_GRN);
			if (w && !t->back_told)
				Put(b, "NOT REPORTED");
			else if (!hops)
				Put(b, "DIRECT");
			else
				Put(PutInt(b, hops), hops > 1 ? " HOPS" : " HOP");
			right(125, y, b, C_DIM);
			continue;
		}
		u32 num = i <= hops ? t->way[w][i - 1] : w ? s_me : t->to;
		int q = t->snr[w][i - 1], a = q < 0 ? -q : q;
		if (num == TO_ALL)
			Put(b, "UNKNOWN");
		else if (num == s_me)
			Put(b, "YOU");
		else
			name_of(b, num, 11);
		if (num != TO_ALL)
			dot(8, y + 3, num);
		text(16, y, b, num == TO_ALL ? C_MUTE : C_TEXT);
		if (q == -128)
			Put(b, "?");
		else
			Put(PutInt(Put(PutInt(Put(b, q < 0 ? "-" : ""), a / 4), "."), (a % 4 * 10 + 2) / 4), "DB");
		right(125, y, b, q == -128 ? C_MUTE : q >= 0 ? C_GRN : q >= -28 ? C_TEXT : C_WARN);
	}
	foot("MENU", "REPEAT", n > 9 ? "UP/DN" : "EXIT BACK");
}

/* ---- the others, the same in every look */
static void opening(void)
{
	char b[4 * COLS + 1];
	int full = 100, done = s_phase == P_LOOK ? 0 : s_phase == P_CONNECT ? 6 : s_phase == P_FIND ? 14 : s_phase == P_PAIR ? 22 : 30;

	(void)large(24, 79, "MINI MESH", C_TEXT);
	if (s_phase == P_SYNC)
		done += 70 * (s_nodes < full ? s_nodes : full) / full;
	middle(95, s_phase == P_LOOK ? "SEARCHING FOR NODES" : state(b), C_DIM);
	if (s_phase == P_LOOK) {
		middle(107, "SELECT A NEW NODE", C_MUTE);
		middle(118, "IN MESH LINK", C_MUTE);
		return;
	}
	box(14, 107, 100, 4, C_CARD);
	box(14, 107, done, 4, C_GRN);
	put_n(b, D->name, COLS);
	middle(116, b, C_MUTE);
}
static void look_page(void)
{
	static const char *const NAME[3] = { "CHAT", "WHEEL", "SCOPE" }, *const WHAT[3] = { "FULL MESSAGE LIST", "LARGE CURRENT ITEM", "RADAR VIEW OF NODES" };

	for (int i = 0; i < 3; i++) {
		int y = 14 + 33 * i;
		bool sel = i == s_keep.look;
		box(0, y, 128, 30, sel ? C_HIGH : C_CARD);
		if (sel)
			box(0, y, 3, 30, C_GRN);
		(void)large(8, y + 5, NAME[i], sel ? C_GRN : C_DIM);
		text(8, y + 19, WHAT[i], sel ? C_TEXT : C_MUTE);
	}
	foot("UP/DN", "SELECT", "4 BACK");
}
static void about_page(void)
{
	static const char *const T[] = { "A CLIENT FOR NODES", "RUNNING MESHTASTIC", "FIRMWARE.", "MESHTASTIC   IS A", "REGISTERED TRADEMARK", "OF MESHTASTIC LLC.", "NOT AFFILIATED WITH", "OR ENDORSED BY THEM." };

	(void)large(4, 17, "MINI MESH", C_TEXT);
	for (int i = 0; i < 8; i++)
		text(4, 33 + 10 * i + i / 3 * 5, T[i], i / 3 == 1 ? C_TEXT : C_DIM);
	static const uint8_t R[5] = { 0xC0, 0xA0, 0xC0, 0xA0, 0xA0 };
	ring(69, 69, 4, C_TEXT);
	picture(68, 67, R, 3, 5, C_TEXT);
}
static void help_page(void)
{
	const char *const *l = HELP[s_help];

	text(4, 14, l[0], C_GRN);
	for (int i = 1; i < 11 && l[i]; i++) {
		char b[8];
		const char *t = l[i];
		if (!*t)
			continue;
		memcpy(b, t, 5);
		b[5] = 0;
		text(4, 16 + 9 * i, b, C_TEXT);
		text(38, 16 + 9 * i, t + 5, C_DIM);
	}
	foot("UP/DN", "PAGE", "EXIT BACK");
}
static void fix_page(void)               /* our node */
{
	static const char DAY[7][4] = { "THU", "FRI", "SAT", "SUN", "MON", "TUE", "WED" };
	char b[4 * COLS + 1], *o;

	if (s_fix.have & FIX_TIME) {
		bool summer = false, zone = s_fix.have & FIX_ZONE;
		u32 t = utc_now(), l = zone ? local_of(t, &summer) : t;
		int y, m, d;
		o = Put(two(b, (int)(l / 3600u % 24u)), ":");
		o = Put(two(o, (int)(l / 60u % 60u)), ":");
		two(o, (int)(l % 60u));
		(void)digits(15, 15, b, C_GRN);
		date_of(l / 86400u, &y, &m, &d);
		o = Put(Put(b, DAY[l / 86400u % 7u]), " ");
		o = Put(PutInt(o, y), "-");
		o = two(Put(two(o, m), "-"), d);
		Put(o, !zone ? " UTC" : summer ? " DST" : "");
		middle(38, s_exact ? b : "TIME APPROXIMATE", s_exact ? C_DIM : C_WARN);
	} else
		middle(24, "NO TIME FROM NODE", C_WARN);
	card(3, 49, 122, 35, C_CARD);
	if (s_fix.have & FIX_PLACE) {
		degrees(b, s_fix.lat, "NS");
		text(8, 53, b, C_TEXT);
		degrees(b, s_fix.lon, "EW");
		text(8, 63, b, C_TEXT);
		u32 now = utc_now(), min = s_fix.have & FIX_TIME && s_fix.place_utc && now >= s_fix.place_utc ? (now - s_fix.place_utc) / 60u : 0;
		o = Put(PutInt(b, s_fix.alt), " M  ");
		if (s_fixed)
			Put(o, "MANUAL");
		else if (s_rough)
			Put(o, "APPROXIMATE");
		else if (s_fix.place_utc && s_fix.have & FIX_TIME)
			Put(PutInt(o, min > 5999u ? 99 : min > 99u ? (int)(min / 60u) : (int)min), min > 99u ? " H AGO" : " MIN AGO");
		text(8, 73, b, C_DIM);
	} else {
		text(8, 56, "NO POSITION DATA", C_WARN);
		text(8, 68, s_gps == 1 ? "NODE GPS IS OFF" : s_gps == 3 ? "NODE HAS NO GPS" : "WAITING FOR GPS FIX", C_DIM);
	}
	int x = 4;
	if (s_batt != 255) {
		battery(x, 88, s_batt);
		put_batt(b);
		x = text(22, 88, b, s_batt <= 20 ? C_WARN : C_TEXT) + 6;
	}
	if (s_volt) {
		o = Put(PutInt(b, s_volt / 100), ".");
		Put(two(o, s_volt % 100), "V");
		text(x, 88, b, C_DIM);
	}
	right(125, 88, GPS[s_gps], s_gps == 2 ? C_GRN : C_MUTE);
	bool asking = D->asking || (s_asked && W->ask.ch == OP_AGAIN);
	if (s_keep.look == CHAT) {
		text(4, 102, asking ? "REQUESTING" : s_phase == P_READY ? "MENU: REFRESH" : "NOT CONNECTED", C_DIM);
		tabs(0);
	} else {
		text(4, 102, "SHARED WITH APPS", C_DIM);
		foot(s_phase == P_READY ? "MENU" : "", asking ? "LOADING" : s_phase == P_READY ? "REFRESH" : "NOT CONNECTED", "1 BACK");
	}
}
static bool splash(void)                 /* until the first link of the session is there */
{
	return s_view == V_MAIN && !D->ready_ms && s_phase >= P_LOOK && s_phase <= P_SYNC;
}
static void page(void)
{
	uint8_t look = s_keep.look;

	if (s_phase == P_OFF) {
		(void)large(24, 40, "MINI MESH", C_TEXT);
		middle(80, D->magic == 0x314B4C4Du || (D->magic == DOOR && D->rev < 4) ? "NEEDS MESH LINK 0.4" : "MESH LINK NOT RUNNING", C_WARN);
		middle(94, "OPEN MESH LINK FROM", C_DIM);
		middle(104, "THE BLUETOOTH MENU.", C_DIM);
		middle(114, "RUNS IN BACKGROUND", C_DIM);
	} else if (splash())
		opening();
	else if (s_view == V_LOOK)
		look_page();
	else if (s_view == V_ABOUT)
		about_page();
	else if (s_view == V_HELP)
		help_page();
	else if (s_view == V_FIX)
		fix_page();
	else if (s_view == V_CHATS)
		chats_page();
	else if (s_view == V_TO)
		to_page();
	else if (s_view == V_WRITE)
		write_page();
	else if (s_view == V_QUICK)
		quick_page();
	else if (s_view == V_TRACE)
		way_page();
	else if (s_view == V_NODE)
		node_page();
	else if (s_view == V_NODES)
		look == CHAT ? chat_nodes() : look == WHEEL ? wheel_nodes() : scope_nodes();
	else
		look == CHAT ? chat() : look == WHEEL ? wheel() : scope_page();
}
static bool on_scope(void) { return s_keep.look == SCOPE && !splash() && s_phase == P_READY && (s_view == V_NODES || s_view == V_MAIN); }
static void title(void)
{
	static const char *const ORDER[ORDERS] = { "BY HEARD", "BY NAME", "BY RANGE", "BY HOPS", "BY SIGNAL" };
	static const char *const TITLE[] = { "", "SEND TO", "WRITE", "LOCAL NODE", "NODES", "NODE", "DISPLAY", "ABOUT", "CHATS", "QUICK REPLY", "TRACEROUTE", "KEYS" };
	char b[24] = "", name[4 * 14 + 1], *o;
	const char *t = s_view == V_MAIN ? splash() || s_phase == P_OFF ? "MINI MESH" : s_keep.look == SCOPE ? "SCOPE" : "CHAT" : s_view == V_NODES ? ORDER[s_keep.order] : TITLE[s_view];
	const Node_t *e;
	u32 h = 2166136261u ^ s_view ^ (u32)(splash() || s_phase == P_OFF) << 8 ^ (u32)s_keep.look << 9;

	if (s_view == V_ABOUT)
		Put(b, APP_VERSION);
	else if (s_view == V_HELP)
		PutInt(Put(PutInt(b, s_help + 1), " OF "), PAGES);
	else if (s_view == V_WRITE)
		PutInt(Put(PutInt(b, (int)len_of(s_te.buf)), "/"), s_te.max);
	else if ((s_view == V_NODES || s_view == V_NODE) && (e = selected()))
		{
			o = PutInt(b, (int)place_in_list(e));
			PutInt(Put(o, s_view == V_NODES ? "/" : " OF "), s_nodes - (node_of(s_me) != 0));
			if (6u * (len_of(t) + len_of(b)) > 84u)          /* the bar has no room for all of it */
				*o = 0;
		}
	else if (s_view == V_MAIN && s_phase != P_OFF && !splash()) {
		int new = unseen();
		if (s_only) {
			if (new && s_only_num != TO_ALL)
				who(name, s_only_num);
			else
				target_name(name, s_only_num, s_only_ch, new ? 7 : 14);
			t = name;
			for (o = name; *o; o++)
				h = (h ^ (uint8_t)*o) * 16777619u;
		}
		if (new)
			Put(PutInt(b, new), " NEW");
		else if (s_nodes && !s_only)
			Put(PutInt(b, s_nodes), " NODES");
	}
	for (o = s_view == V_NODES ? (char *)(uintptr_t)t : b + len_of(b); *o; o++)
		h = (h ^ (uint8_t)*o) * 16777619u;
	for (o = b; *o; o++)
		h = (h ^ (uint8_t)*o) * 16777619u;
	if (h == s_bar && !s_full)
		return;
	s_bar = h;
	UI_TitleBar(t, b);
}
static void strip(int i)
{
	u32 h = 2166136261u;
	unsigned n;

	Y0 = TOP + STRIP * i;
	Y1 = Y0 + STRIP < 128 ? Y0 + STRIP : 128;
	n = (unsigned)(Y1 - Y0) * 128u;
	for (unsigned k = 0; k < n; k++)
		W->strip[k] = C_BG;
	page();
	if (s_keep.look == SCOPE)
		for (int y = Y0; y < Y1; y++)
			for (int x = 0; x < 128 && y & 1; x++) {
				uint16_t c = W->strip[(y - Y0) * 128 + x];
				W->strip[(y - Y0) * 128 + x] = (uint16_t)((c >> 1 & 0x7BEF) + (c >> 2 & 0x39E7));
			}
	for (unsigned k = 0; k < n; k++)
		h = (h ^ W->strip[k]) * 16777619u;
	h |= 1u;
	if (h == s_there[i])
		return;
	s_there[i] = h;
	ST7735S_SetWindow(0, (uint8_t)Y0, 128, (uint8_t)(Y1 - Y0));
	for (unsigned k = 0; k < n; k++)
		ST7735S_PushPixel(W->strip[k]);
	ST7735S_End();
}
static void begin(void)                  /* a new picture: what is the same for all of its strips */
{
	int h = 0;

	if (s_view == V_MAIN && !splash())
		for (Msg_t *m = msg_first(); m; m = msg_next(m))
			m->seen = m->seen || in_view(m);
	if (s_view == V_NODES || s_view == V_NODE)
		sorted();
	if (s_view == V_MAIN || s_view == V_NODES) {
		if (s_keep.look == CHAT) {
			for (const Msg_t *m = msg_first(); m; m = msg_next(m))
				h += in_view(m) ? chat_height(m) : 0;
			h = h > 91 ? (h - 91 + 8) / 9 : 0;
		} else
			h = shown_n() ? shown_n() - 1 : 0;
		s_most = (uint16_t)h;
		if (s_scroll > h)
			s_scroll = (uint8_t)h;
		if (on_scope())
			survey(s_view == V_NODES ? selected() : 0);
	}
	beam();
	title();
	if (s_full) {                            /* the system drew here: the only time it is wiped */
		ST7735S_FillRect(0, TOP, LCD_WIDTH, LCD_HEIGHT - TOP, C_BG);
		memset(s_there, 0, sizeof s_there);
	}
	s_full = false;
	s_strip = 0;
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
static AppsResult_t tick(bool full)
{
	static u32 s_shown;
	static bool s_tapping, s_was_open;

	if (full)
		s_full = true;
	if (!W) {                                /* there is always enough, unless another app keeps it */
		if (full) {
			UI_TitleBar("MINI MESH", "");
			ST7735S_FillRect(0, TOP, LCD_WIDTH, LCD_HEIGHT - TOP, C_BG);
			UI_PrintPadded("NOT ENOUGH MEMORY", 22, 60, C_WARN, C_BG, 84);
		}
		return APPS_STAY;
	}
	if (copy()) {
		D->reader = (gAppsUptimeMs - 1u) | 1u;
		W->air[73] = (uint8_t)(W->air[73] + D->air - s_air_n);
		s_air_n = D->air;
	} else if (s_view != V_MAIN)
		s_view = V_MAIN;
	if (s_want && !s_asked && s_phase == P_READY && gAppsUptimeMs - s_want_ms >= 1000u) {      /* its turn comes: see MESH LINK's TRACE_EVERY */
		s_want_ms = gAppsUptimeMs;
		(void)door(OP_TRACE, s_want, 0);
	}
	if (s_note && gAppsUptimeMs - s_note_ms > 4000u) {
		s_note = 0;
		s_dirty = true;
	}
	if (s_unsaved && gAppsUptimeMs - s_draw_ms > 1000u)
		save();
	if (gAppsUptimeMs - s_draw_ms > 15000u)                 /* the minutes */
		s_dirty = true;
	if ((s_view == V_FIX && utc_now() != s_shown) || (s_view == V_TRACE && gAppsUptimeMs / 1000u != s_shown)) {      /* the seconds */
		s_shown = s_view == V_FIX ? utc_now() : gAppsUptimeMs / 1000u;
		s_dirty = true;
	}
	if (gAppsUptimeMs - s_air_ms >= 10000u) {
		s_air_ms = gAppsUptimeMs;
		for (int i = 0; i < 73; i++)
			W->air[i] = W->air[i + 1];
		W->air[73] = 0;
		s_dirty = s_dirty || (s_keep.look == WHEEL && s_view == V_MAIN);
	}
	bool now = s_view == V_WRITE && s_te.tap_key >= 0 && gAppsUptimeMs - s_te.tap_ms < TEXT_TAP_MS, large_one = opened();
	if (now != s_tapping || large_one != s_was_open)         /* the cursor moves on; a message is folded up again */
		s_dirty = true;
	s_tapping = now;
	s_was_open = large_one;
	/* while the node list comes in the screen has to wait its turn: a drawing takes longer than a reading */
	if (s_strip >= STRIPS || s_full) {
		if (s_full || (s_dirty && gAppsUptimeMs - s_draw_ms >= ((s_phase == P_SYNC || s_phase == P_LOOK) && !s_quick ? 400u : 50u))) {
			s_dirty = s_quick = false;
			s_draw_ms = gAppsUptimeMs;
			begin();
		} else if (on_scope() && gAppsUptimeMs - s_sweep_ms >= 200u && SCREEN_LIT()) {
			s_sweep_ms = gAppsUptimeMs;
			s_sweep = (uint8_t)((s_sweep + 1u) % 36u);
			beam();
			s_strip = 0;
		}
	}
	for (int i = 0; i < 4 && s_strip < STRIPS; i++)
		strip(s_strip++);
	return APPS_STAY;
}

USER_APP("MINI MESH", enter, key, tick, leave,
         "REQUIRES MESH LINK\n"
         "MENU  WRITE\n"
         "UP/DN  SELECT, SCROLL\n"
         "1  LOCAL NODE\n"
         "2  CONVERSATIONS\n"
         "3  ALL NODES\n"
         "4  DISPLAY STYLE\n"
         "7  QUICK REPLIES\n"
         "5 =  KEY HELP\n"
         "8  NODE: TRACEROUTE\n"
         "0  NODES: SORT ORDER\n"
         "*  NODE: FAVORITE\n"
         "#  WRITING: Abc abc ABC 123\n"
         "0  CLEAR CHAT (TWICE)\n"
         "6  ABOUT\n"
         "EXIT  CLOSE APP\nMESH LINK KEEPS THE\nCONNECTION OPEN.\n"
         "RELAYED: REPEATED BY\nANOTHER NODE.\n"
         "CLOSED LOCK:\nENCRYPTED FOR THE\nRECIPIENT ONLY.\nOPEN LOCK: CHANNEL\nKEY ONLY.");
