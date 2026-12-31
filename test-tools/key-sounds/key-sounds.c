/* KEY SOUNDS 1.2: try a sound for each key without flashing, and see in a quiz how well they tell apart. For Open-UV5R-Mini 1.0.28.
 * Nothing here transmits, nothing is saved, and all of it goes to the speaker only: the radio's own key beep stays as it is.
 *
 * Every key plays its sound: DTMF for the numbers and *, two-tone figures for UP, DOWN, MENU, EXIT, A/B and V/M.
 * In this version 1 to 6 set what all of them are made of: 1 sines, as in the firmware ks4 and ks5, 2 those through a low-pass filter, 3 a
 * sawtooth, 4 a filtered one, 5 that lower in pitch, 6 as 5 with a note of a scale for each number. They play UP, DOWN, MENU, EXIT, 4, 5, 6.
 * 7 to 9 make UP and DOWN synth pops with any of those, 0 puts the arrows of 1 to 6 back; they play UP, DOWN and MENU.
 * = changes the loudness. MENU twice starts the quiz, EXIT twice leaves. (The flashlight key does not reach apps.)
 * QUIZ: 20 sounds, half of them UP and DOWN; press the key each belongs to (any number for a number's). = plays it again, * goes back. */
#include "app/userapp.h"
#include "app/input.h"
#include "platform/jl_sdk/fmrx.h"

#define APP_VERSION "1.2"
#define APP_SYSTEM  "1.0.28"

/* ---- from keysound.h, unchanged ---- */
/* A sound for each key, as samples at 48 kHz: DTMF for the numbers, * and #, and for the others short figures of the same kind of
 * two-tone notes. Nothing of the radio in here: fmrx.c plays them, tests/beep_host.py checks them on the PC. */


static uint8_t s_voice = 3;              /* 0 and 1 sines, 2-5 a saw */
static uint8_t s_pops = 1;               /* UP and DOWN as pops, 0 not */
#define KEYSOUND_VOICE s_voice
#define KEYSOUND_POPS s_pops
enum { KEYSOUND_BEEP, KEYSOUND_TICK, KEYSOUND_DTMF /* KEYSOUND_StartDtmf */, KEYSOUND_UP, KEYSOUND_DOWN, KEYSOUND_MENU,
       KEYSOUND_EXIT, KEYSOUND_A, KEYSOUND_B, KEYSOUND_TO_VFO, KEYSOUND_TO_MEM, KEYSOUND_COUNT };
#define KEYSOUND_NOTES 4u

typedef struct {
	uint16_t hz, hz2;                         /* the two tones, as loud as each other; hz2 0 = one tone */
	uint8_t  ms;
	uint8_t  decay;                           /* 0 = as loud all through; else it falls to a third in 2^decay samples */
	uint8_t  edge;                            /* it comes up and goes down over this many 1/8 ms */
	uint8_t  level;                           /* of 256; 0 = a rest */
} KeyNote_t;

#define N(hz, hz2, ms, level) { hz, hz2, ms, 0, 16, level }
#define K(hz, hz2, level)     { hz, hz2, 18, 8, 3, level }      /* a knock */
#define REST(ms)              { 1000, 0, ms, 0, 0, 0 }
static const KeyNote_t KEYSOUND_TAB[KEYSOUND_COUNT][KEYSOUND_NOTES] = {
	{ { 1000, 0, 40, 0, 0, 255 } },                                                   /* the radio's own beep */
	{ { 1700, 0, 12, 7, 4, 170 } },                                                   /* the keys without one of their own */
	{ N(697, 1209, 50, 110) },
	{ N(640, 800, 14, 53), N(1100, 1380, 52, 43) },                                   /* UP: a blip, then long and higher */
	{ N(1000, 1660, 14, 43), N(550, 690, 52, 63) },                                  /* DOWN: a blip, then long and low */
	{ N(1000, 1660, 18, 90), N(1240, 2060, 18, 85), N(1000, 1660, 18, 90), N(1240, 2060, 18, 85) },   /* MENU: a high trill */
	{ N(500, 840, 18, 125), N(620, 1040, 18, 120), N(500, 840, 18, 125), N(620, 1040, 18, 120) },     /* EXIT: a low one */
	{ N(1450, 2400, 20, 105), REST(34), N(1450, 2400, 20, 105) },                       /* on side A: a high note twice */
	{ N(740, 1230, 20, 135), REST(34), N(740, 1230, 20, 135) },                       /* on side B: a low one twice */
	{ K(1500, 2500, 190), REST(30), K(560, 930, 240) },                               /* to the VFO: a switch, tick-tock */
	{ K(560, 930, 240), REST(30), K(1500, 2500, 190) },                               /* to the channels: tock-tick */
};
#undef N
#undef K
#undef REST

/* What they are made of: 0 two sines, as written above; 1 the same through a low-pass at 1000 Hz (24 dB an octave), which takes the
 * clicks of their edges too. From 2 on the lower tone is a sawtooth and the higher one a quieter sine, as two saws grate: 2 plain,
 * 3 through a low-pass, 4 that at 0.6 of the pitch, 5 as 4 with one note of a scale for each number key instead of its two tones.
 * gain makes each note as loud as at 0, where they were matched by ear on a radio, as far as a PC can tell (tests/keyvoice.py). */
#ifndef KEYSOUND_VOICE
#define KEYSOUND_VOICE 3
#endif
typedef struct {
	uint16_t f;                               /* 2 sin(pi * cutoff / 48000), of 4096 */
	uint16_t pitch;                           /* of 256 */
	uint8_t  tail;                            /* ms for the filter to die away */
	uint8_t  saw;                             /* 0 two sines; else a saw, and the higher tone so loud, of 256 */
	uint8_t  scale;                           /* one note for each number */
	uint16_t gain[KEYSOUND_COUNT][KEYSOUND_NOTES];   /* of 256, before the filter */
} KeyTone_t;
static const KeyTone_t KEYVOICE[6] = {
	{ 0, 256, 0, 0, 0, { { 0 } } },
	{ 536, 256, 5, 0, 0, { { 362, 0, 0, 0 }, { 1600, 0, 0, 0 }, { 413, 0, 0, 0 }, { 262, 576, 0, 0 }, { 548, 267, 0, 0 }, { 513, 918, 513, 918 }, { 280, 328, 280, 328 }, { 1497, 0, 1497, 0 }, { 378, 0, 378, 0 }, { 1729, 0, 267, 0 }, { 264, 0, 1710, 0 } } },
	{ 1808, 256, 2, 110, 0, { { 214, 0, 0, 0 }, { 521, 0, 0, 0 }, { 307, 0, 0, 0 }, { 285, 314, 0, 0 }, { 313, 272, 0, 0 }, { 320, 331, 320, 331 }, { 284, 294, 284, 294 }, { 338, 0, 338, 0 }, { 306, 0, 306, 0 }, { 350, 0, 308, 0 }, { 308, 0, 350, 0 } } },
	{ 643, 256, 4, 128, 0, { { 283, 0, 0, 0 }, { 1734, 0, 0, 0 }, { 390, 0, 0, 0 }, { 324, 441, 0, 0 }, { 434, 311, 0, 0 }, { 425, 573, 425, 573 }, { 321, 347, 321, 347 }, { 810, 0, 810, 0 }, { 377, 0, 377, 0 }, { 954, 0, 317, 0 }, { 320, 0, 964, 0 } } },
	{ 803, 154, 4, 128, 0, { { 274, 0, 0, 0 }, { 636, 0, 0, 0 }, { 381, 0, 0, 0 }, { 459, 367, 0, 0 }, { 375, 440, 0, 0 }, { 380, 386, 380, 386 }, { 439, 464, 439, 464 }, { 396, 0, 396, 0 }, { 386, 0, 386, 0 }, { 400, 0, 459, 0 }, { 456, 0, 397, 0 } } },
	{ 803, 154, 4, 128, 1, { { 274, 0, 0, 0 }, { 636, 0, 0, 0 }, { 442, 0, 0, 0 }, { 459, 367, 0, 0 }, { 375, 440, 0, 0 }, { 380, 386, 380, 386 }, { 439, 464, 439, 464 }, { 396, 0, 396, 0 }, { 386, 0, 386, 0 }, { 400, 0, 459, 0 }, { 456, 0, 397, 0 } } },
};

/* UP and DOWN as synth pops instead, whatever the others are made of: a saw plucked, with a filter that snaps shut. UP goes up and DOWN
 * down, and all of UP is higher than all of DOWN, as the direction alone was too little to tell them apart. 0 none, 1 two pops, 2 three,
 * 3 two lower ones. gain as above. */
#ifndef KEYSOUND_POPS
#define KEYSOUND_POPS 1
#endif
typedef struct {
	uint16_t hz[2][3];                        /* UP's and DOWN's; 0 = no more */
	uint8_t  gap;                             /* ms from one to the next */
	uint16_t gain[2];                         /* of 256 */
} KeyPops_t;
static const KeyPops_t KEYPOPS[4] = {
	{ { { 0 } }, 0, { 0 } },
	{ { { 740, 1175, 0 }, { 494, 294, 0 } }, 62, { 73, 119 } },
	{ { { 659, 880, 1175 }, { 440, 330, 247 } }, 45, { 60, 113 } },
	{ { { 587, 880, 0 }, { 370, 208, 0 } }, 62, { 77, 198 } },
};
#define KEYSOUND_POP_MS 75u                  /* the last one */

static const int16_t KEYSOUND_SIN[32] = {
	0, 2341, 4592, 6667, 8485, 9978, 11087, 11769, 12000, 11769, 11087, 9978, 8485, 6667, 4592, 2341,
	0, -2341, -4592, -6667, -8485, -9978, -11087, -11769, -12000, -11769, -11087, -9978, -8485, -6667, -4592, -2341
};

typedef struct {
	uint32_t ph, step, ph2, step2, left, len;  /* phase and phase step (2^32 = one cycle); samples left of this note, and all of it */
	int32_t  env;                             /* the loudness of a knock, 2^24 = all of it */
	int32_t  low[2], band[2];                 /* the filter, 8ths */
	int32_t  snap;                            /* how far a pop's filter is still open, 2^24 = all */
	uint32_t shut;                            /* and where it ends up, as KeyTone_t's f */
	uint8_t  sound, note, harm;               /* harm: harmonics of the saw, up to 3.5 kHz: no aliases, in an app's 8 kHz neither */
} KeyVoice_t;

static inline uint32_t keysound_step(uint32_t hz) { hz = hz * KEYVOICE[KEYSOUND_VOICE].pitch / 256u; return hz * 89478u + hz * 485u / 1000u; }   /* hz * 2^32 / 48000 */

static void keysound_hz(KeyVoice_t *v, uint32_t hz, uint32_t hz2)
{
	uint32_t n = 3500u * 256u / (hz * KEYVOICE[KEYSOUND_VOICE].pitch + 1u);

	v->step = keysound_step(hz);
	v->step2 = keysound_step(hz2);
	v->harm = (uint8_t)(n > 16u ? 16u : n ? n : 1u);
}

static void keysound_note(KeyVoice_t *v)
{
	const KeyNote_t *p = &KEYSOUND_TAB[v->sound][v->note];

	v->left = v->len = p->ms * 48u;
	v->env = 1 << 24;
	keysound_hz(v, p->hz, p->hz2);
}

static bool keysound_pops(uint8_t sound) { return KEYSOUND_POPS && (sound == KEYSOUND_UP || sound == KEYSOUND_DOWN); }

static void keysound_pop(KeyVoice_t *v)
{
	const KeyPops_t *p = &KEYPOPS[KEYSOUND_POPS];
	uint32_t hz = p->hz[v->sound == KEYSOUND_DOWN][v->note];

	v->left = v->len = (v->note < 2u && p->hz[v->sound == KEYSOUND_DOWN][v->note + 1u] ? p->gap : KEYSOUND_POP_MS) * 48u;
	v->env = v->snap = 1 << 24;
	v->step = hz * 89478u + hz * 485u / 1000u;
	v->step2 = 0;
	v->harm = (uint8_t)(3500u / hz > 16u ? 16u : 3500u / hz);
	v->shut = hz * 549u / 1024u;              /* 2 pi / 48000 * 4096: the note itself */
}

static void KEYSOUND_Start(KeyVoice_t *v, uint8_t sound)
{
	v->sound = sound < KEYSOUND_COUNT ? sound : 0;
	v->note = 0;
	v->ph = v->ph2 = 0;
	v->low[0] = v->low[1] = v->band[0] = v->band[1] = 0;
	if (keysound_pops(v->sound))
		keysound_pop(v);
	else
		keysound_note(v);
}

/* a number key's own pair. key: 0-9, 10 = *, 11 = # */
static void KEYSOUND_StartDtmf(KeyVoice_t *v, uint8_t key)
{
	static const uint16_t ROW[4] = { 697, 770, 852, 941 }, COL[3] = { 1209, 1336, 1477 };
	uint8_t n = key == 0 ? 10u : key == 10u ? 9u : key == 11u ? 11u : (uint8_t)(key - 1u);

	KEYSOUND_Start(v, KEYSOUND_DTMF);
	keysound_hz(v, ROW[n / 3u % 4u], COL[n % 3u]);
	if (KEYVOICE[KEYSOUND_VOICE].scale) {    /* D minor pentatonic from D4, higher here for the pitch: 1-9, 0, *, # */
		static const uint16_t NOTE[12] = { 488, 580, 652, 731, 870, 976, 1161, 1303, 1463, 1953, 1740, 2322 };

		keysound_hz(v, NOTE[n % 12u], 0);
	}
}

static uint32_t KEYSOUND_Ms(uint8_t sound)
{
	uint32_t ms = KEYVOICE[KEYSOUND_VOICE].tail;

	if (keysound_pops(sound)) {
		const KeyPops_t *p = &KEYPOPS[KEYSOUND_POPS];

		return KEYSOUND_POP_MS + p->gap * (p->hz[sound == KEYSOUND_DOWN][2] ? 2u : 1u);
	}
	for (unsigned i = 0; i < KEYSOUND_NOTES; i++)
		ms += KEYSOUND_TAB[sound < KEYSOUND_COUNT ? sound : 0][i].ms;
	return ms;
}

static int32_t keysound_sin(uint32_t ph)
{
	int32_t a = KEYSOUND_SIN[ph >> 27], b = KEYSOUND_SIN[((ph >> 27) + 1u) & 31u];

	return a + (b - a) * (int32_t)(ph >> 19 & 255u) / 256;
}

static int32_t keysound_saw(const KeyVoice_t *v)
{
	static const uint16_t PART[16] = { 4096, 2048, 1365, 1024, 819, 683, 585, 512, 455, 410, 372, 341, 315, 293, 273, 256 };
	int32_t s = 0;

	for (uint32_t n = 0, ph = v->ph; n < v->harm; n++, ph += v->ph)
		s += keysound_sin(ph) * PART[n] / 4096;
	if (v->step2)
		s += keysound_sin(v->ph2) * KEYVOICE[KEYSOUND_VOICE].saw / 256;
	return s / 2;
}

static int32_t keysound_raw(KeyVoice_t *v)
{
	const KeyNote_t *p;
	uint32_t edge, at;
	int32_t s;

	if (!v->left && v->note + 1u < KEYSOUND_NOTES) {
		v->note++;
		keysound_note(v);
	}
	p = &KEYSOUND_TAB[v->sound][v->note];
	edge = p->edge * 6u;
	at = v->len - v->left < v->left ? v->len - v->left : v->left;
	s = KEYVOICE[KEYSOUND_VOICE].saw ? keysound_saw(v) : KEYSOUND_SIN[v->ph >> 27];
	if (p->hz2 && !KEYVOICE[KEYSOUND_VOICE].saw)
		s = (s + KEYSOUND_SIN[v->ph2 >> 27]) / 2;
	if (at < edge)
		s = s * (int32_t)at / (int32_t)edge;
	if (p->decay) {
		s = s * (v->env >> 10) >> 14;
		v->env -= v->env >> p->decay;
	}
	v->ph += v->step;
	v->ph2 += v->step2;
	if (v->left)
		v->left--;
	return s * (p->level == 255u ? 256 : p->level) / 256;
}

static int32_t keysound_pop_next(KeyVoice_t *v)
{
	const KeyPops_t *p = &KEYPOPS[KEYSOUND_POPS];
	int32_t s, f;
	uint32_t at;

	if (!v->left) {
		if (v->note >= 2u || !p->hz[v->sound == KEYSOUND_DOWN][v->note + 1u])
			return 0;
		v->note++;
		keysound_pop(v);
	}
	at = v->len - v->left--;
	s = keysound_saw(v) * (v->env >> 12) / 4096;
	if (at < 40u)                            /* 0.8 ms to come up */
		s = s * (int32_t)at / 40;
	v->env -= v->env >> 10;                  /* a third after 21 ms, */
	v->snap -= v->snap >> 9;                 /* the filter after 11 */
	v->ph += v->step;
	f = (int32_t)(v->shut + v->shut * 5u / 2u * (uint32_t)(v->snap >> 12) / 4096u);
	f = f > 1700 ? 1700 : f;                 /* 3.2 kHz */
	s = s * p->gain[v->sound == KEYSOUND_DOWN] / 32;
	v->low[0] += v->band[0] * f / 4096;
	v->band[0] += (s - v->low[0] - v->band[0] / 16 * 2300 / 256) * f / 4096;   /* Q 1.8, a little resonance */
	return v->low[0] / 8;
}

/* the next sample; ask for KEYSOUND_Ms() * 48 of them */
static int32_t KEYSOUND_Next(KeyVoice_t *v)
{
	const KeyTone_t *q = &KEYVOICE[KEYSOUND_VOICE];
	int32_t s;

	if (keysound_pops(v->sound))
		return keysound_pop_next(v);
	s = keysound_raw(v);

	if (!q->f)
		return s;
	s = s * q->gain[v->sound][v->note] / 32;     /* 8ths */
	for (unsigned i = 0; i < 2u; i++) {      /* two state-variable filters, Butterworth together */
		static const uint16_t DAMP[2] = { 7568, 3135 };   /* 1.848 and 0.765, of 4096 */

		v->low[i] += v->band[i] * q->f / 4096;
		v->band[i] += (s - v->low[i] - v->band[i] / 16 * DAMP[i] / 256) * q->f / 4096;
		s = v->low[i];
	}
	return s / 8;
}

/* ---- the app ---- */
#define AHEAD  160u                      /* samples waiting at most: 20 ms */
#define ROUND  20u
#define TWICE  1200u                     /* MENU or EXIT again within this many ms */
#define NONE   255u

enum { C_NUMBER, C_UP, C_DOWN, C_MENU, C_EXIT, C_AB, C_VM, C_COUNT };          /* the answers of the quiz */
static const char *const CNAME[C_COUNT] = { "NUMBER", "UP", "DOWN", "MENU", "EXIT", "A/B", "V/M" };
static const char *const VOICENAME[6] = { " STANDARD", " FILTERED", " SAW", " WARM SAW", " LOW SAW", " LOW SAW+SCALE" };
static const char *const POPSNAME[4] = { " NO POPS", " TWO POPS", " THREE POPS", " LOW POPS" };
static const char *const LOUD[3] = { "LOW", "MEDIUM", "HIGH" };              /* 6 dB apart */
static const uint8_t CLASS[KEYSOUND_COUNT] = { 0, 0, C_NUMBER, C_UP, C_DOWN, C_MENU, C_EXIT, C_AB, C_AB, C_VM, C_VM };

static KeyVoice_t s_v;
static uint32_t   s_left, s_quiet;       /* 48 kHz samples to come; when the last one was put in */
static int32_t    s_last, s_join;
static uint8_t    s_join_n, s_loud, s_sound, s_dtmf;     /* the sound played last; which number for DTMF */
static bool       s_ok, s_draw, s_all, s_arrow, s_side_b, s_mem;
static uint8_t    s_demos;               /* how many follow UP */
static uint8_t    s_demo;                /* the next of the sounds a voice is shown with */
static uint32_t   s_then;                /* when it plays, 0 = none due */
static uint32_t   s_twice;               /* when MENU or EXIT was pressed */
static uint8_t    s_twice_key;
static bool       s_quiz, s_wait;        /* in the quiz; a sound waits for its answer */
static uint8_t    s_n, s_right, s_said, s_order[ROUND];
static uint8_t    s_miss[C_COUNT][C_COUNT];
static uint32_t   s_next;                /* when the next sound comes, 0 = none due */

static void play(uint8_t sound, uint8_t dtmf)
{
	s_sound = sound;
	s_dtmf = dtmf;
	s_draw = true;
	if (!s_ok)
		return;
	if (sound == KEYSOUND_DTMF)
		KEYSOUND_StartDtmf(&s_v, dtmf);
	else
		KEYSOUND_Start(&s_v, sound);
	s_left = KEYSOUND_Ms(sound) * 48u;
	s_join = s_last;
	s_join_n = s_join ? 10u : 0u;
}

static uint8_t arrow(bool up) { return up ? KEYSOUND_UP : KEYSOUND_DOWN; }

static void feed(void)
{
	while (s_left && FMRX_PcmQueued() < AHEAD) {
		int32_t sum = 0;
		int16_t x;

		for (int i = 0; i < 6; i++, s_left--) {
			int32_t v = KEYSOUND_Next(&s_v);
			sum += s_left < 128u ? v * (int32_t)s_left / 128 : v;
		}
		sum = sum * (1 << s_loud) / 12;
		if (s_join_n)
			sum += s_join * --s_join_n / 10;
		s_last = s_left ? sum : 0;
		x = (int16_t)sum;
		(void)FMRX_PcmPut(&x, 1);
		s_quiet = gAppsUptimeMs;
	}
}

static const char *what(uint8_t sound)
{
	static const char *const WHAT[KEYSOUND_COUNT] = { "", "", "", "UP      RISING", "DOWN    FALLING", "MENU    HIGH TRILL", "EXIT    LOW TRILL",
		"A/B     A, HIGH TWICE", "A/B     B, LOW TWICE", "V/M     VFO, TICKTOCK", "V/M     CH, TOCKTICK" };
	return WHAT[sound];
}

/* the quiz's sounds: UP and DOWN five times each, EXIT and MENU twice, the others once and two numbers, mixed. High nibble the number, low the sound */
static void quiz_start(void)
{
	static const uint8_t REST[8] = { KEYSOUND_MENU, KEYSOUND_MENU, KEYSOUND_EXIT, KEYSOUND_EXIT, KEYSOUND_A, KEYSOUND_B, KEYSOUND_TO_VFO,
	                                 KEYSOUND_TO_MEM };

	for (unsigned i = 0; i < ROUND; i++)
		s_order[i] = (uint8_t)(i < 10u ? arrow(i & 1u) : i < 18u ? REST[i - 10u] : (unsigned)Random(10) << 4 | KEYSOUND_DTMF);
	for (unsigned i = ROUND - 1u; i; i--) {
		unsigned j = (unsigned)Random((int)i + 1);
		uint8_t t = s_order[i];
		s_order[i] = s_order[j];
		s_order[j] = t;
	}
	memset(s_miss, 0, sizeof s_miss);
	s_quiz = true;
	s_wait = false;
	s_n = s_right = 0;
	s_said = NONE;
	s_next = gAppsUptimeMs + 900u;
	s_draw = s_all = true;
}

static void quiz_play(void) { play(s_order[s_n] & 15u, s_order[s_n] >> 4); }

static void quiz_key(KEY_Code_t k)
{
	uint8_t c = KEY_Digit(k) >= 0 ? C_NUMBER : k == KEY_UP ? C_UP : k == KEY_DOWN ? C_DOWN : k == KEY_ACT_MENU ? C_MENU
	          : k == KEY_ACT_EXIT ? C_EXIT : k == KEY_ACT_AB ? C_AB : k == KEY_ACT_VM ? C_VM : NONE;

	if (k == KEY_STAR) {
		s_quiz = false;
		s_next = 0;
		s_sound = 0;
		s_twice_key = NONE;
		s_draw = s_all = true;
	} else if (k == KEY_EQUALS) {
		if (s_n >= ROUND)
			quiz_start();
		else if (s_wait)
			quiz_play();
	} else if (s_wait && c != NONE) {
		uint8_t want = CLASS[s_order[s_n] & 15u];

		s_wait = false;
		s_said = c;
		if (c == want)
			s_right++;
		else
			s_miss[want][c]++;
		s_n++;
		s_next = gAppsUptimeMs + (c == want ? 900u : 2000u);
		s_draw = true;
	}
}

static void enter(void)
{
	s_loud = 1;
	s_side_b = true;                     /* the first press lands on A, and on the channels */
	s_twice_key = NONE;
	s_ok = FMRX_PcmStart();              /* also keeps the radio's own beep quiet while this is open */
}

static void leave(void)
{
	if (s_ok)
		FMRX_PcmStop();
}

static AppsResult_t key(KEY_Code_t k)
{
	int d = KEY_Digit(k);
	bool again = s_twice_key == (uint8_t)k && gAppsUptimeMs - s_twice < TWICE;

	if (k == KEY_UP || k == KEY_DOWN) {
		if (s_arrow)
			return APPS_STAY;            /* held: once is enough */
		s_arrow = true;
	}
	if (s_quiz) {
		quiz_key(k);
		feed();
		return APPS_STAY;
	}
	s_twice_key = (uint8_t)k;
	s_twice = gAppsUptimeMs;
	s_then = 0;
	if (again && k == KEY_ACT_EXIT)
		return APPS_EXIT;
	if (again && k == KEY_ACT_MENU) {
		quiz_start();
		return APPS_STAY;
	}
	if (k == KEY_EQUALS) {
		s_loud = (uint8_t)((s_loud + 1u) % 3u);
		if (!s_sound)
			s_sound = arrow(true);
		play(s_sound, s_dtmf);
	} else if (d >= 0) {
		s_left = 0;                      /* nothing of the old one in the new voice */
		if (d >= 1 && d <= 6)
			s_voice = (uint8_t)(d - 1);
		else
			s_pops = (uint8_t)(d ? d - 6 : 0);
		s_demo = 0;
		s_demos = d >= 1 && d <= 6 ? 6u : 2u;
		play(arrow(true), 0);
		s_then = gAppsUptimeMs + 450u;
	} else if (d >= 0 || k == KEY_STAR || k == KEY_HASH)
		play(KEYSOUND_DTMF, (uint8_t)(d >= 0 ? d : k == KEY_STAR ? 10 : 11));
	else if (k == KEY_UP)
		play(arrow(true), 0);
	else if (k == KEY_DOWN)
		play(arrow(false), 0);
	else if (k == KEY_ACT_MENU)
		play(KEYSOUND_MENU, 0);
	else if (k == KEY_ACT_EXIT)
		play(KEYSOUND_EXIT, 0);
	else if (k == KEY_ACT_AB) {
		s_side_b = !s_side_b;
		play(s_side_b ? KEYSOUND_B : KEYSOUND_A, 0);
	} else if (k == KEY_ACT_VM) {
		s_mem = !s_mem;
		play(s_mem ? KEYSOUND_TO_MEM : KEYSOUND_TO_VFO, 0);
	}
	feed();
	return APPS_STAY;
}

static void draw_keys(void)
{
	char b[24];

	if (s_all) {
		Clear("KEY SOUNDS", "");
		Print(0, "PRESS ANY KEY", COLOR_TEXT);
		Print(8, "MENU (TWICE)  QUIZ", COLOR_DIM);
		Print(9, "EXIT (TWICE)  CLOSE", COLOR_DIM);
	}
	if (!s_ok)
		Print(3, "AUDIO OUTPUT IN USE", COLOR_WARN);
	else if (s_sound == KEYSOUND_DTMF) {
		static const uint16_t ROW[4] = { 697, 770, 852, 941 }, COL[3] = { 1209, 1336, 1477 };
		int n = s_dtmf == 0 ? 10 : s_dtmf == 10u ? 9 : s_dtmf == 11u ? 11 : s_dtmf - 1;
		char k[2] = { (char)(s_dtmf == 10u ? '*' : s_dtmf == 11u ? '#' : '0' + s_dtmf), 0 };

		if (s_voice > 1u)
			Put(Put(b, k), "       NUMBER KEY");
		else
			PutInt(Put(PutInt(Put(Put(b, k), "       "), ROW[n / 3]), " + "), COL[n % 3]);
		Print(3, b, COLOR_ACCENT);
	} else
		Print(3, what(s_sound), COLOR_ACCENT);
	Put(PutInt(Put(b, "1-6 "), s_voice + 1), VOICENAME[s_voice]);
	Print(5, b, COLOR_INFO);
	Put(PutInt(Put(b, "7-0 "), s_pops ? s_pops + 6 : 0), POPSNAME[s_pops]);
	Print(6, b, COLOR_INFO);
	Put(Put(b, "=   VOLUME "), LOUD[s_loud]);
	Print(7, b, COLOR_INFO);
}

static void draw_quiz(void)
{
	char b[32];

	if (s_all) {
		Clear("QUIZ", "");
		Print(0, "IDENTIFY THE KEY", COLOR_TEXT);
		Print(9, "= REPLAY    * BACK", COLOR_DIM);
	}
	Put(PutInt(Put(PutInt(Put(b, "CORRECT "), s_right), " OF "), s_n), "");
	Print(7, b, COLOR_INFO);
	if (s_n >= ROUND && !s_next) {       /* the end: what was taken for what, the most often first */
		uint8_t m[C_COUNT][C_COUNT];
		int row = 1;

		memcpy(m, s_miss, sizeof m);
		Print(0, s_right == ROUND ? "ALL CORRECT" : "ERRORS:", COLOR_TEXT);
		for (; row < 7; row++) {
			unsigned at = 0;
			for (unsigned i = 1; i < C_COUNT * C_COUNT; i++)
				if (m[i / C_COUNT][i % C_COUNT] > m[at / C_COUNT][at % C_COUNT])
					at = i;
			if (!m[at / C_COUNT][at % C_COUNT])
				break;
			Put(PutInt(Put(Put(Put(Put(b, CNAME[at / C_COUNT]), " AS "), CNAME[at % C_COUNT]), "  "), m[at / C_COUNT][at % C_COUNT]), "X");
			Print(row, b, COLOR_WARN);
			m[at / C_COUNT][at % C_COUNT] = 0;
		}
		for (; row < 7; row++)
			Print(row, "", COLOR_TEXT);
		Print(9, "= NEW ROUND  * BACK", COLOR_DIM);
		return;
	}
	if (s_wait || s_said == NONE) {
		Print(3, s_wait ? "PLAYING" : "GET READY", COLOR_ACCENT);
		Print(4, "", COLOR_TEXT);
	} else {
		uint8_t was = CLASS[s_order[s_n - 1u] & 15u];

		Put(Put(b, s_said == was ? "CORRECT: " : "WRONG. KEY: "), CNAME[was]);
		Print(3, b, s_said == was ? COLOR_ACCENT : COLOR_WARN);
		Put(Put(b, s_said == was ? "" : "ANSWERED: "), s_said == was ? "" : CNAME[s_said]);
		Print(4, b, COLOR_TEXT);
	}
}

static AppsResult_t tick(bool full)
{
	if (s_arrow) {
		const InputFeature_t *in = (const InputFeature_t *)SYS_Feature(SYS_FEATURE_INPUT, INPUT_FEATURE_REV);

		if (!in || !(in->down() & (INPUT_BIT(KEY_UP) | INPUT_BIT(KEY_DOWN))))
			s_arrow = false;
	}
	if (s_next && (int32_t)(gAppsUptimeMs - s_next) >= 0) {
		s_next = 0;
		if (s_n < ROUND) {
			s_wait = true;
			quiz_play();
		}
		s_draw = true;
		s_all = s_all || s_n >= ROUND;
	}
	if (s_then && (int32_t)(gAppsUptimeMs - s_then) >= 0) {
		static const uint8_t DEMO[6] = { KEYSOUND_DOWN, KEYSOUND_MENU, KEYSOUND_EXIT, KEYSOUND_DTMF, KEYSOUND_DTMF, KEYSOUND_DTMF };

		s_then = s_demo + 1u < s_demos ? gAppsUptimeMs + (s_demo < 3u ? 450u : 250u) : 0;
		play(DEMO[s_demo % 6u], (uint8_t)(s_demo + 1u));
		s_demo++;
	}
	feed();
	if (full)
		s_draw = s_all = true;
	/* the screen only once the sound is out: drawing holds the samples up */
	if (full || (s_draw && !s_left && (!s_ok || (!FMRX_PcmQueued() && gAppsUptimeMs - s_quiet > 30u)))) {
		if (s_quiz)
			draw_quiz();
		else
			draw_keys();
		s_draw = s_all = false;
	}
	return APPS_STAY;
}

USER_APP("KEY SOUNDS", enter, key, tick, leave,
         "ANY KEY  PLAY SOUND\n"
         "1 STANDARD 2 FILTERED\n"
         "3-6  SAWTOOTH\n"
         "7-9  UP/DOWN: POPS\n"
         "0  NO POPS\n"
         "=  VOLUME\n"
         "MENU (TWICE)  QUIZ\n"
         "EXIT (TWICE)  CLOSE\n"
         "QUIZ: PRESS THE KEY\n"
         "MATCHING THE SOUND");
