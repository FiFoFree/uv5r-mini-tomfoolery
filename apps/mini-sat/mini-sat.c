// MINI SAT (SAT PLUS until 3.6): follows satellites, old ones' beacons in USB and FM ones, and works out their passes itself. Receive only.
// Grown from the SAT app (MegaTheLEGEND/UV-5R-Mini-Apps, sat 1.1), itself after the Doppler firmware for the UV-K5.
// It needs the date and time (typed in, or sent over the cable or Bluetooth) and keeps each satellite's orbit; newer orbits
// can be sent:   !app utc 20261225224200   !app tle1 1 00965U ...   !app tle2 2 00965 ...   !app loc 51.48 0.00
// Where the system knows them (1.0.29b-ks9, from MESHTASTIC and a node with GPS) the time, place and zone are taken from it.
//                !app tz -5   !app passes   !app marks
// Which satellites it follows is a list (at most 16 of them, 24 signals): radio_lists.py on the PC reads and sends it, and 9 twice
// on the PASSES page takes one off. Without one it has the built-in seven.
#define APP_VERSION "4.0"
#include "app/userapp.h"
#include "app/monitor.h"
#include "driver/bk4819.h"
#include <stddef.h>
#ifndef MON_ENABLE
#define MON_ENABLE 1
#endif
void *malloc(size_t n);
void free(void *p);

// ---- Where the satellites are: two-body orbits with the Earth's flattening turning them (J2) and the drag's lengthening.
// Good to a few km for some weeks after the elements' date. Angles that run on for weeks are kept as whole numbers, a turn
// being 2^64 (or 2^32): a float has too few digits for them.
#define RE 6371.0f
#define PI 3.14159265f

typedef struct {
	uint32_t id;                                       // the catalogue number (NORAD)
	uint16_t ms;                                       // the elements' date: ms, and seconds since 2000 (UTC)
	uint32_t t;
	uint32_t n;                                        // turns a day x 1e8
	int32_t  nd;                                       // the TLE's half rate of n, x 1e8
	uint32_t inc, raan, aop, ma;                       // degrees x 1e4
	uint32_t ecc;                                      // x 1e7
} Orbit_t;

typedef struct { float x, y, z; } Vec_t;
typedef struct { float range, el, az; bool lit; } Look_t;   // km, degrees; in the sun

static float sqrtf_(float v)
{
	union { float f; uint32_t u; } a = { v };
	float r;

	if (v <= 0)
		return 0;
	a.u = (a.u >> 1) + 0x1FBD1DF5u;                    // near it: half the exponent
	r = a.f;
	for (int i = 0; i < 3; i++)
		r = (r + v / r) * 0.5f;
	return r;
}

// sine and cosine of an angle, a turn being 2^32
static void sincos_(uint32_t a, float *s, float *c)
{
	uint32_t q = (a + 0x20000000u) >> 30;              // the nearest quarter
	float x = (float)(int32_t)(a - (q << 30)) * (2 * PI / 4294967296.0f), y = x * x;
	float sn = x * (1 - y / 6 * (1 - y / 20 * (1 - y / 42)));
	float cs = 1 - y / 2 * (1 - y / 12 * (1 - y / 30 * (1 - y / 56)));

	*s = q == 0 ? sn : q == 1 ? cs : q == 2 ? -sn : -cs;
	*c = q == 0 ? cs : q == 1 ? -sn : q == 2 ? -cs : sn;
}

static uint32_t turn(float rad)                        // radians to 2^32 a turn
{
	float t = rad * (1 / (2 * PI));

	t -= (float)(int32_t)t;
	return (uint32_t)(int32_t)(t * 65536.0f * 256.0f) << 8;
}

static uint32_t deg4(uint32_t d) { return (uint32_t)(((uint64_t)d * 1250999896u) >> 20); }   // degrees x 1e4

static float atan2f_(float y, float x)                 // degrees, -180 to 180
{
	float ax = x < 0 ? -x : x, ay = y < 0 ? -y : y, big = ax > ay ? ax : ay, z, a;

	if (big == 0)
		return 0;
	z = (ax > ay ? ay : ax) / big;
	bool far = z > 0.41421356f;                        // over 22.5 degrees: the angle from 45
	if (far)
		z = (z - 1) / (z + 1);
	a = z * z;
	a = z * (1 - a * (1 / 3.0f - a * (1 / 5.0f - a * (1 / 7.0f - a * (1 / 9.0f - a / 11)))));
	a = a * 180 / PI + (far ? 45 : 0);
	if (ay > ax)
		a = 90 - a;
	if (x < 0)
		a = 180 - a;
	return y < 0 ? -a : a;
}

static Vec_t satellite(const Orbit_t *o, uint32_t t)
{
	int64_t  ms = ((int64_t)t - (int64_t)o->t) * 1000 - o->ms;
	float    days = (float)ms / 86400000.0f, sec = days * 86400.0f;
	float    n = (float)o->n * (2 * PI / 1e8f / 86400.0f), e = (float)o->ecc * 1e-7f;
	float    a, p, q, f, si, ci, sr, cr, sw, cw, E, sE, cE, x, y;
	uint32_t m;
	Vec_t    v;

	{                                                  // a = (mu / n^2)^(1/3), by Newton from near it
		float k = 398600.44f / (n * n);
		a = 7500;
		for (int i = 0; i < 9; i++)
			a = (2 * a + k / (a * a)) / 3;
	}
	sincos_(deg4(o->inc), &si, &ci);
	p = a * (1 - e * e);
	q = 1.5f * 1.08262668e-3f * (6378.137f / p) * (6378.137f / p) * n * sec;
	sincos_(deg4(o->raan) - turn(q * ci), &sr, &cr);
	sincos_(deg4(o->aop) + turn(q * (2 - 2.5f * si * si)), &sw, &cw);
	f = (float)o->nd * 1e-8f * days * days;
	f -= (float)(int32_t)f;
	m = deg4(o->ma) + (uint32_t)((((uint64_t)o->n * 2135u + (((uint64_t)o->n * 171039968u) >> 32)) * (uint64_t)ms) >> 32)
		+ ((uint32_t)(int32_t)(f * 65536.0f) << 16);
	E = 0;                                             // Kepler: E = M + e sin E, as what E is over M
	for (int i = 0; i < 4; i++) {
		sincos_(m + turn(E), &sE, &cE);
		E = e * sE;
	}
	sincos_(m + turn(E), &sE, &cE);
	x = a * (cE - e);
	y = a * sqrtf_(1 - e * e) * sE;
	v.x = x * (cr * cw - sr * sw * ci) - y * (cr * sw + sr * cw * ci);
	v.y = x * (sr * cw + cr * sw * ci) - y * (sr * sw - cr * cw * ci);
	v.z = x * sw * si + y * cw * si;
	return v;
}

static bool sunlit(const Vec_t *v, uint32_t t)
{
	float d = (float)(int32_t)(t - 43200u) / 86400.0f; // days from 2000-01-01 12:00
	float g, L, s, c, s2, c2, x, y, z, along, off;

	sincos_(turn((357.528f + 0.9856003f * d) * PI / 180), &s, &c);
	s2 = 2 * s * c;
	g = 1.915f * s + 0.020f * s2;
	L = (280.46f + 0.9856474f * d + g) * PI / 180;
	sincos_(turn(L), &s2, &c2);
	x = c2;
	y = 0.917482f * s2;
	z = 0.397777f * s2;
	along = v->x * x + v->y * y + v->z * z;
	off = v->x * v->x + v->y * v->y + v->z * v->z - along * along;
	return along > 0 || off > 6378.0f * 6378.0f;
}

static int32_t s_lat, s_lon;                           // degrees x 1e4, north and east

static Look_t look(const Orbit_t *o, uint32_t t)
{
	Look_t   l;
	Vec_t    v = satellite(o, t), d;
	float    sa, ca, sh, ch, N, x, y, z, up, east, north;
	uint32_t h;

	// the Earth's turning since 2000-01-01 12:00, and our longitude
	h = (uint32_t)((14371070138404760294ull + 214088536884ull * (uint64_t)(((int64_t)t - 43200) * 1000)) >> 32);
	h += s_lon < 0 ? 0u - deg4((uint32_t)-s_lon) : deg4((uint32_t)s_lon);
	sincos_(h, &sh, &ch);
	sincos_(s_lat < 0 ? 0u - deg4((uint32_t)-s_lat) : deg4((uint32_t)s_lat), &sa, &ca);
	N = 6378.137f / sqrtf_(1 - 0.00669438f * sa * sa);
	x = N * ca * ch;
	y = N * ca * sh;
	z = N * 0.99330562f * sa;
	d.x = v.x - x;
	d.y = v.y - y;
	d.z = v.z - z;
	up = d.x * ca * ch + d.y * ca * sh + d.z * sa;
	east = -d.x * sh + d.y * ch;
	north = -d.x * sa * ch - d.y * sa * sh + d.z * ca;
	l.range = sqrtf_(d.x * d.x + d.y * d.y + d.z * d.z);
	l.el = atan2f_(up, sqrtf_(east * east + north * north));
	l.az = atan2f_(east, north);
	if (l.az < 0)
		l.az += 360;
	l.lit = sunlit(&v, t);
	return l;
}

// The next pass over 5 degrees, looked for a little at a time: a look is about a millisecond of the processor.
#define MIN_EL 5
typedef struct {
	uint32_t rise, peak, set, flip[2];                 // flip: into or out of the shadow while it is up; 0 none
	uint16_t az[3];                                    // rising, highest, setting
	uint8_t  el;
	bool     ok, lit;                                  // lit: in the sun as it rises
} Pass_t;

typedef struct { uint32_t t, end; float best; Pass_t p; bool up, was; uint8_t nf; } Seek_t;

static uint32_t edge(const Orbit_t *o, uint32_t a, uint32_t b, bool sun)   // the second it changes, in a to b
{
	bool was;
	Look_t l = look(o, a);

	was = sun ? l.lit : l.el > 0;
	while (b - a > 1u) {
		uint32_t m = a + (b - a) / 2u;
		l = look(o, m);
		if ((sun ? l.lit : l.el > 0) == was)
			a = m;
		else
			b = m;
	}
	return b;
}

static void seek_start(Seek_t *s, const Orbit_t *o, uint32_t t)
{
	memset(s, 0, sizeof *s);
	for (int i = 0; i < 60 && look(o, t).el > 0; i++)  // up already: from before it rose
		t -= 60u;
	s->t = t;
	s->end = t + 2u * 86400u;
}

static bool seek(Seek_t *s, const Orbit_t *o)          // one step; true: done, s->p.ok says whether there is one
{
	uint32_t t = s->t + (!s->up ? 60u : s->t - s->p.rise > 10800u ? 120u : 20u);
	Look_t   l = look(o, t);

	if (!s->up) {
		if (l.el > 0) {
			Look_t r;
			s->up = true;
			memset(&s->p, 0, sizeof s->p);
			s->p.rise = edge(o, s->t, t, false);
			r = look(o, s->p.rise);
			s->p.az[0] = (uint16_t)r.az;
			s->was = s->p.lit = r.lit;
			s->best = 0;
			s->nf = 0;
			t = s->p.rise;
		} else if (t > s->end)
			return true;
		s->t = t;
		return false;
	}
	if (l.el > s->best) {
		s->best = l.el;
		s->p.peak = t;
		s->p.az[1] = (uint16_t)l.az;
	}
	if (l.lit != s->was && l.el > 0) {
		s->was = l.lit;
		if (s->nf < 2)
			s->p.flip[s->nf++] = edge(o, s->t, t, true);
	}
	if (l.el <= 0 || t > s->end) {                     // the high ones can be up for days
		s->p.set = l.el <= 0 ? edge(o, s->t, t, false) : t;
		s->p.az[2] = (uint16_t)look(o, s->p.set).az;
		s->p.el = (uint8_t)(s->best + 0.5f);
		s->up = false;
		if (s->p.el >= MIN_EL) {
			s->p.ok = true;
			return true;
		}
	}
	s->t = t;
	return false;
}

// ---- The date and time
static uint32_t days_(int y, int m, int d)             // since 2000-01-01
{
	static const uint16_t M[12] = { 0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334 };

	return (uint32_t)(y * 365 + (y + 3) / 4 + M[m - 1] + (m > 2 && y % 4 == 0) + d - 1);
}

typedef struct { uint8_t y, m, d, h, mi, s; } Date_t;

static Date_t date(uint32_t t)
{
	Date_t   r;
	uint32_t d = t / 86400u, s = t % 86400u;
	int      y = (int)(d / 366u), m = 12;

	while (days_(y + 1, 1, 1) <= d)
		y++;
	while (days_(y, m, 1) > d)
		m--;
	r.y = (uint8_t)y;
	r.m = (uint8_t)m;
	r.d = (uint8_t)(d - days_(y, m, 1) + 1);
	r.h = (uint8_t)(s / 3600u);
	r.mi = (uint8_t)(s / 60u % 60u);
	r.s = (uint8_t)(s % 60u);
	return r;
}

static int8_t s_zone;                                  // hours from UTC, without summer time

// US summer time, by the clock without it: the second Sunday of March, 2:00, to the first of November, 1:00
static bool summer(uint32_t local)
{
	int      y = date(local).y;
	uint32_t a = days_(y, 3, 8), b = days_(y, 11, 1);

	a += (7u - (a + 6u) % 7u) % 7u;                    // 2000-01-01 was a Saturday
	b += (7u - (b + 6u) % 7u) % 7u;
	return s_zone <= -4 && s_zone >= -9 && local >= a * 86400u + 7200u && local < b * 86400u + 3600u;
}

static uint32_t to_local(uint32_t utc)
{
	uint32_t l = utc + (uint32_t)(s_zone * 3600);

	return l + (summer(l) ? 3600u : 0u);
}

static uint32_t to_utc(uint32_t local)
{
	uint32_t l = local - 3600u;

	return (summer(l) ? l : local) - (uint32_t)(s_zone * 3600);
}

// ---- A TLE's two lines
static bool digits(const char *s, int n, uint32_t *v)  // n characters; blanks and points passed over
{
	uint32_t r = 0;

	for (int i = 0; i < n; i++) {
		if (s[i] >= '0' && s[i] <= '9')
			r = r * 10u + (uint32_t)(s[i] - '0');
		else if (s[i] != ' ' && s[i] != '.')
			return false;
	}
	*v = r;
	return true;
}

static bool tle_line(const char *s, char no)           // its number, its length and its check figure
{
	unsigned sum = 0, n = 0;

	while (s[n])
		n++;
	if (n < 69 || s[0] != no)
		return false;
	for (n = 0; n < 68; n++)
		sum += s[n] >= '0' && s[n] <= '9' ? (unsigned)(s[n] - '0') : s[n] == '-' ? 1u : 0u;
	return s[68] == (char)('0' + sum % 10u);
}

static bool tle_one(const char *s, Orbit_t *o)
{
	uint32_t id, y, day, f, nd;

	if (!tle_line(s, '1') || !digits(s + 2, 5, &id) || !digits(s + 18, 2, &y) || !digits(s + 20, 3, &day) ||
	    !digits(s + 24, 8, &f) || !digits(s + 35, 8, &nd) || !day || y > 90)
		return false;
	memset(o, 0, sizeof *o);
	o->id = id;
	f = f * 27u / 125u * 4u;                           // 1e-8 day to ms
	o->t = (days_((int)y, 1, 1) + day - 1u) * 86400u + f / 1000u;
	o->ms = (uint16_t)(f % 1000u);
	o->nd = s[33] == '-' ? -(int32_t)nd : (int32_t)nd;
	return true;
}

static bool tle_two(const char *s, Orbit_t *o)
{
	uint32_t id;

	return tle_line(s, '2') && digits(s + 2, 5, &id) && id == o->id && digits(s + 8, 8, &o->inc) &&
		digits(s + 17, 8, &o->raan) && digits(s + 26, 7, &o->ecc) && digits(s + 34, 8, &o->aop) &&
		digits(s + 43, 8, &o->ma) && digits(s + 52, 11, &o->n) && o->n > 100000000u && o->n < 1700000000u;
}

// ---- The satellites
#define MAXO 16                  // satellites
#define MAXS 24                  // their signals
typedef struct { char name[10]; uint8_t obj; bool usb; uint32_t down, up; } Sig_t;   // 10 Hz; up 0: none
typedef struct {
	uint8_t nobj, nsig, spare[2];
	Orbit_t orb[MAXO];
	char    oname[MAXO][8];
	Sig_t   sig[MAXS];
} List_t;

// The built-in list, until another is sent
static const char ONAME0[][8] = { "TRANSIT", "LES-1", "AO-7", "ISS", "SO-50", "AO-123", "PO-101" };
static const Sig_t SIG0[] = {
	{ "TRANSIT5B", 0, true,  13665050u,        0 },    // heard here on a UV-5R Mini, 2026-12-23
	{ "LES-1",     1, true,  23699700u,        0 },
	{ "AO-7 2M",   2, true,  14597300u,        0 },    // nominal 145.9775; it has drifted
	{ "AO-7 70CM", 2, true,  43510600u,        0 },    // nominal 435.100
	{ "ISS FM",    3, false, 43780000u, 14599000u },
	{ "ISS APRS",  3, false, 14582500u,        0 },
	{ "SO-50",     4, false, 43679500u, 14585000u },
	{ "AO-123",    5, false, 43540000u, 14585000u },
	{ "PO-101",    6, false, 14590000u, 43750000u },
};
static const Orbit_t ORBIT[] = {                // of 2026-12-18 to 25
	{ 965, 660, 851498915u, 1357027915u, 66, 900856u, 2047025u, 793619u, 942432u, 43564u },
	{ 1002, 128, 851486503u, 988354693u, 9, 321475u, 3122898u, 2402018u, 1196998u, 14894u },
	{ 7530, 864, 851327905u, 1253701165u, -35, 1019844u, 125041u, 1299127u, 2419009u, 12419u },
	{ 25544, 964, 851488138u, 1549986500u, 6108, 516324u, 747365u, 1650456u, 1950733u, 6737u },
	{ 27607, 244, 851399136u, 1483411264u, 228, 645522u, 2610680u, 2270480u, 1325208u, 64480u },
	{ 61781, 200, 851235025u, 1538345152u, 3401, 972713u, 2232313u, 1874u, 3599374u, 13068u },
	{ 43678, 280, 850889529u, 1501070958u, 1631, 981216u, 1965879u, 2854078u, 745977u, 10569u },
};

#define ORBITS (sizeof ORBIT / sizeof ORBIT[0])

// The list in use
#define SAT     (B->save.list.sig)
#define SATS    (B->save.list.nsig)
#define OBJECTS (B->save.list.nobj)
#define ONAME   (B->save.list.oname)
#define ORB     (B->save.list.orb)
#define IS_TRANSIT (ORB[SAT[s_sat].obj].id == 965u)    // the two with something of their own

// Transit's signal: a carrier, analog telemetry about 5.5 kHz and digital about 10 kHz to either side
static const struct { char name[8]; int16_t off; } PART[] = {
	{ "CARRIER", 0 }, { "PAM-", -550 }, { "PAM+", 550 }, { "PCM-", -1000 }, { "PCM+", 1000 }, { "USB 8.0", 800 },
};
#define PARTS (sizeof PART / sizeof PART[0])

#define BEAT 70                  // USB: tuned 700 Hz under the carrier (10 Hz units)
#define FINE 5                   // USB: tuned again when 50 Hz off
#define MARKS 24
#define GW 120                   // the graph's columns

typedef struct { uint32_t t; uint16_t az; int16_t trim; uint8_t sat, el, level, part; } Mark_t;   // trim: 10 Hz, with the part's

typedef struct {
	uint32_t magic, up, t;                             // the app's time (ms) and the date and time (UTC) at that moment
	int32_t  lat, lon;
	int8_t   zone;
	uint8_t  sat, marks, node;                         // node: what came from a Meshtastic node, FROM_ bits; the rest by hand
	Mark_t   mark[MARKS];
	List_t   list;
} Save_t;
#define MAGIC     0x53415434u
#define MAGIC_OLD 0x53415432u    // 3.7 and before: the same as far as the marks
enum { FROM_TIME = 1, FROM_PLACE = 2 };

enum { P_TRACK, P_PASSES, P_GRAPH, P_MARKS, P_TLM };

enum { NOTE_MARK, NOTE_TRIM, NOTE_PART, NOTE_FILTER, NOTE_CLOCK, NOTE_GAIN };
static uint8_t  s_sat, s_pg, s_part, s_filter, s_scroll;
static uint8_t  s_note;                                // what the bottom line says for a moment: NOTE_
static bool     s_keys;                                // the keys' page is over the others
static bool     s_redraw, s_page, s_clock, s_hear, s_dirty, s_leaving;   // s_page: all of it is drawn; s_hear: sound while waiting
static uint32_t s_next, s_heard, s_saved, s_toast;
static int32_t  s_shift, s_trim[MAXS];                 // 10 Hz; the trims set by hand: the beacons drift, and the radio's crystal
static uint16_t s_level;
static bool     s_usb;                                 // the chip is set for USB
static uint16_t s_r3d, s_r73;                          // as they were
static uint8_t  s_ask, s_nd, s_beeps, s_said;          // 1 the date is asked for, 2 the time, 3 is the clock right; figures typed
static char     s_dig[7];
static uint32_t s_beep_at;
static Look_t   s_look;
static uint8_t  s_most;                                // marks there is room to keep

typedef struct Big Big_t;
static Big_t *B;

#define IS_AO7 (ORB[SAT[s_sat].obj].id == 7530u)
#define s_tlm (s_pg == P_TLM)

static char *khz(char *o, int32_t v)                   // 10 Hz units, as +2.35
{
	int32_t a = v < 0 ? -v : v;

	o = PutInt(Put(o, v < 0 ? "-" : "+"), (int)(a / 100));
	*o++ = '.';
	*o++ = (char)('0' + a / 10 % 10);
	*o++ = (char)('0' + a % 10);
	*o = 0;
	return o;
}

static char *two(char *o, unsigned v)
{
	*o++ = (char)('0' + v / 10u % 10u);
	*o++ = (char)('0' + v % 10u);
	*o = 0;
	return o;
}

static char *hms(char *o, uint32_t utc, bool sec)      // the local time, 19:50:32
{
	Date_t d = date(to_local(utc));

	o = two(Put(two(o, d.h), ":"), d.mi);
	return sec ? two(Put(o, ":"), d.s) : o;
}

static char *span(char *o, int32_t s)                  // 12:34, 3H05
{
	if (s < 0)
		s = 0;
	if (s >= 3600)
		return two(Put(PutInt(o, (int)(s / 3600)), "H"), (unsigned)(s / 60 % 60));
	return two(Put(PutInt(o, (int)(s / 60)), ":"), (unsigned)(s % 60));
}

static const char *wind(unsigned az)
{
	static const char W[16][4] = { "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE", "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW" };

	return W[(az * 2u + 22u) / 45u % 16u];
}

static char *mhz(char *o, uint32_t f)                  // 136.65050
{
	o = PutInt(o, (int)(f / 100000u));
	*o++ = '.';
	for (uint32_t k = 10000, r = f % 100000u; k; k /= 10u)
		*o++ = (char)('0' + r / k % 10u);
	*o = 0;
	return o;
}

// ---- AO-7's telemetry: Morse numbers, on-off keyed. "HI HI", then 6 rows of 4 words; a word is the row (1 to 6) and a value, 00 to 99.
// The audio does not reach the processor, so the keying is read from the signal's strength every 10 ms.
#define HIST 16
typedef struct {
	uint32_t at, word_at, hold;                        // ms: last sample; the last word's start; no samples until
	int32_t  hi, lo;                                   // strength with the key down and up, raw x 64
	uint16_t f[5], run, mark[HIST], gap[HIST], el[8];  // the last samples; ms at this state; past marks and gaps; this letter's marks
	uint8_t  nf, nm, ng, n, nw, dot;                   // dot: ms
	uint16_t pend;                                     // a mark not yet given: a short hole after it may be noise
	int8_t   pos;                                      // the last word's place, 0 to 23; -1 HI; -2 not known
	uint8_t  prev;                                     // the last word's row
	bool     down, lett, spaced;
	char     w[3], text[22], val[24][3];
	uint16_t frames, words;
	uint32_t w_start;
} Tlm_t;

#define T (*(Tlm_t *)B)             // the first thing in it


static void tlm_clear(void)
{
	memset(&T, 0, sizeof T);
	T.dot = 100;
	T.pos = -2;
	T.at = gAppsUptimeMs;
}

static void text_add(char c)
{
	unsigned n = 0;

	while (T.text[n])
		n++;
	if (n == 21) {
		for (n = 0; n < 20; n++)
			T.text[n] = T.text[n + 1];
	}
	T.text[n] = c;
	T.text[n + 1] = 0;
}

static uint16_t low_group(const uint16_t *h, uint8_t n, bool *split)   // the mean of the shorter kind
{
	uint16_t a[HIST];
	unsigned m = n < HIST ? n : HIST, cut = m, best = 160;
	uint32_t sum = 0;

	for (unsigned i = 0; i < m; i++) {
		unsigned j = i;
		for (; j && a[j - 1] > h[i]; j--)
			a[j] = a[j - 1];
		a[j] = h[i];
	}
	for (unsigned i = 1; i < m; i++)
		if (a[i - 1] && a[i] * 100u / a[i - 1] > best) {
			best = a[i] * 100u / a[i - 1];
			cut = i;
		}
	*split = cut < m;
	for (unsigned i = 0; i < cut; i++)
		sum += a[i];
	return cut ? (uint16_t)(sum / cut) : 0;
}

static void learn(void)                                // the dot's length
{
	bool a, b;
	uint16_t m = low_group(T.mark, T.nm, &a), g = low_group(T.gap, T.ng, &b);
	unsigned d;

	if (T.nm < 6)
		return;
	d = a && b ? (m + g) / 2u : b ? g : a ? m : T.dot;   // noise lengthens one and shortens the other
	d = d < 45 ? 45 : d > 170 ? 170 : d;
	T.dot = (uint8_t)((T.dot + d + 1) / 2);
}

static void word_done(void)                            // three figures
{
	int row = T.w[0] - '0', pos, d;
	unsigned step = (T.w_start - T.word_at + 27u * T.dot) / (55u * T.dot);   // a word lasts about 55 dots

	T.nw = 0;
	if (!step)
		step = 1;
	if (T.w[0] == '?') {
		if (T.pos < -1 || step != 1 || T.pos >= 23)
			goto out;
		pos = T.pos + 1;
	} else {
		if (row < 1 || row > 6)
			goto out;
		if (T.pos == -2) {                             // not known where we are: the next row's start says so
			if (T.prev && row == T.prev + 1 && step == 1)
				pos = (row - 1) * 4;
			else {
				T.prev = (uint8_t)row;
				T.word_at = T.w_start;
				return;
			}
		} else {
			pos = T.pos + (int)step;
			d = pos - (row - 1) * 4;                   // its row is read: the place in it nearest to the time's
			if (d < -2 || d > 5) {
				T.pos = -2;
				T.prev = (uint8_t)row;
				T.word_at = T.w_start;
				return;
			}
			pos = (row - 1) * 4 + (d < 0 ? 0 : d > 3 ? 3 : d);
		}
	}
	T.pos = (int8_t)pos;
	T.prev = (uint8_t)(pos / 4 + 1);
	if (T.w[1] != '?' && T.w[2] != '?') {
		T.val[pos][0] = T.w[1];
		T.val[pos][1] = T.w[2];
		T.words++;
	}
	if (pos == 23) {
		T.frames++;
		T.pos = -2;                                    // HI HI next
		T.prev = 0;
	}
out:
	T.word_at = T.w_start;
}

static void letter(void)
{
	unsigned bits = 0, n = T.n;
	char c = '?';

	T.n = 0;
	if (!n)
		return;
	for (unsigned i = 0; i < n && i < 8; i++)
		bits = bits << 1 | (T.el[i] > 2u * T.dot);
	if (n == 5) {
		static const uint8_t CODE[10] = { 31, 15, 7, 3, 1, 0, 16, 24, 28, 30 };
		for (unsigned i = 0; i < 10; i++)
			if (CODE[i] == bits)
				c = (char)('0' + i);
	} else if (!bits && (n == 4 || n == 2))
		c = n == 4 ? 'H' : 'I';
	else if (n == 1)
		return;                                        // a click
	text_add(c);
	if (c == 'H' || c == 'I') {
		T.nw = 0;
		if (c == 'I') {
			T.pos = -1;
			T.prev = 0;
			T.word_at = T.w_start;
		}
		return;
	}
	T.w[T.nw++] = c;
	if (T.nw == 3)
		word_done();
}

static void mark_done(uint16_t ms)
{
	if (!T.n && !T.nw)
		T.w_start = gAppsUptimeMs - ms;
	T.mark[T.nm % HIST] = ms;
	if (++T.nm >= 2 * HIST)
		T.nm = HIST;
	if (T.n < 8)
		T.el[T.n++] = ms;
	learn();
}

static void keying(bool down, uint16_t dt)             // the state now, for dt ms
{
	uint16_t least = (uint16_t)(T.dot * 2u / 5u);

	if (down != T.down) {
		if (down) {                                    // a gap ends
			if (T.pend && T.run < least)
				T.run = (uint16_t)(T.run + T.pend);    // a hole in a mark
			else {
				if (T.pend)
					mark_done(T.pend);
				if (T.run < 3u * T.dot) {
					T.gap[T.ng % HIST] = T.run;
					if (++T.ng >= 2 * HIST)
						T.ng = HIST;
				}
				T.run = 0;
			}
			T.pend = 0;
		} else {                                       // a mark ends
			if (T.run >= least)
				T.pend = T.run;
			T.run = 0;
		}
		T.down = down;
	}
	if (T.run < 60000u)
		T.run = (uint16_t)(T.run + dt);
	if (down) {
		T.lett = T.spaced = false;
		return;
	}
	if (T.pend && T.run >= least) {
		mark_done(T.pend);
		T.pend = 0;
	}
	if (!T.lett && T.run > 2u * T.dot) {
		T.lett = true;
		letter();
	}
	if (!T.spaced && T.run > 5u * T.dot) {
		T.spaced = true;
		T.nw = 0;                                      // a word cut short
		text_add(' ');
	}
}

static int tlm_span(void) { return (int)(T.hi - T.lo) / 64; }   // key down over key up, half dBs

static void tlm_sample(uint16_t raw, uint16_t dt)
{
	unsigned n = T.dot < 80 ? 3 : 5;
	int32_t x = 0, mid, h;

	for (unsigned i = 4; i; i--)
		T.f[i] = T.f[i - 1];
	T.f[0] = raw;
	if (T.nf < 5) {
		if (++T.nf == 5)
			T.hi = T.lo = raw * 64;
		return;
	}
	for (unsigned i = 0; i < n; i++)
		x += T.f[i] * 64;
	x /= (int32_t)n;
	T.hi += (x - T.hi) / (x > T.hi ? 6 : 250);
	T.lo += (x - T.lo) / (x < T.lo ? 6 : 250);
	mid = (T.hi + T.lo) / 2;
	h = (T.hi - T.lo) / 10;
	keying(tlm_span() >= 7 && x > (T.down ? mid - h : mid + h), dt);
}

static int val(int p) { return T.val[p][0] ? (T.val[p][0] - '0') * 10 + T.val[p][1] - '0' : -1; }

static char *tenth(char *o, int v)                     // tenths
{
	if (v < 0) {
		o = Put(o, "-");
		v = -v;
	}
	o = PutInt(o, v / 10);
	o = Put(o, ".");
	return PutInt(o, v % 10);
}

static void sense(char *b, unsigned which)             // what the numbers mean (the calibration AMSAT gave)
{
	int v, u;

	*b = 0;
	switch (which) {
	case 0:
		if ((v = val(23)) >= 0)
			Put(PutInt(Put(b, "6D "), v), v >= 49 && v <= 51 ? "  VALUES GOOD" : "  VALUES BAD");
		break;
	case 1:
		if ((v = val(8)) >= 0)
			Put(tenth(Put(b, "BATTERY "), v + 64), " V");
		break;
	case 2:
		if ((v = val(11)) >= 0)
			Put(tenth(Put(b, "BATTERY "), (9580 - 148 * v) / 10), " C");
		break;
	case 3:
		if ((v = val(7)) >= 0)
			Put(PutInt(Put(b, v < 50 ? "DISCHARGE " : "CHARGE "), v < 50 ? 40 * (50 - v) : 40 * (v - 50)), " MA");
		break;
	case 4:
		if ((v = val(5)) >= 0) {
			u = 100 - v;
			Put(tenth(Put(b, "2M TX "), 8 * u * u / 1000), " W");
		}
		break;
	case 5:
		if ((v = val(12)) >= 0)
			Put(tenth(Put(b, "BASEPLATE "), (9580 - 148 * v) / 10), " C");
		break;
	}
}
#define SENSES 6u

#define MAP 65                   // the sky map, a square of this many pixels; its circle's radius
#define MR  30
#define PATH 64                  // points of the pass on it
#define COLS 80                  // the timeline: columns, seconds of one
#define COL_S 270u
#define CELLS 12

struct Big {
	Tlm_t    tlm;
	Seek_t   seek;
	Pass_t   pass[MAXO];
	uint32_t from[MAXO];                            // the next pass is looked for from here; 0: now
	Save_t   save;
	uint32_t g_set;
	uint32_t g_rise;                                   // the graph's pass
	uint32_t g_sum;
	uint16_t g_n;
	uint8_t  g_at, job;                                // job: the satellite whose pass is looked for, + 1
	uint8_t  g[2][GW];                                 // strength over the pass, and over the one before; 0 none
	char     was[10][22];
	uint16_t was_c[10];
	struct { uint16_t c; char s[10]; } cell[CELLS];    // what the tracking page shows
	uint32_t shown;                                    // the map as it was drawn: the dot, the points
	uint8_t  strip, icon[3], pic[MAP][(MAP + 1) / 2];
	uint32_t path_rise;                                // the pass the path is of
	uint8_t  path_obj, path_n;
	int8_t   px[PATH], py[PATH];
	bool     plit[PATH];
	uint32_t tl_t;                                     // the timeline's first column; heights 1 to 10, 0x80 in the sun, UNSEEN
	uint16_t tl_at;
	uint8_t  tl_sel, tl_top, tl[MAXO][COLS];   // tl_top: the first satellite shown
	bool     tl_up[MAXO];
	uint8_t  row;
	List_t  *in;                                       // a list on its way in
	Orbit_t  one;                                      // a TLE's first line, till the second comes
};

static uint32_t now(void) { return B->save.t + (gAppsUptimeMs - B->save.up) / 1000u; }

static void clock_set(uint32_t t)
{
	B->save.t = t;
	B->save.up = gAppsUptimeMs;
	B->save.node &= (uint8_t)~FROM_TIME;               // from_system puts it back
	s_clock = s_dirty = true;
}

static void forget(void)                               // the passes are worked out anew
{
	memset(B->pass, 0, sizeof B->pass);
	memset(B->from, 0, sizeof B->from);
	B->path_rise = B->tl_t = 0;
	B->job = 0;
	s_said = 0;
	s_next = 0;
}

static bool is_up(const Pass_t *p, uint32_t t) { return p->ok && t >= p->rise && t < p->set; }

static bool in_sun(const Pass_t *p, uint32_t t)
{
	return p->lit ^ (p->flip[0] && t >= p->flip[0]) ^ (p->flip[1] && t >= p->flip[1]);
}

static void passes(void)                               // a step of the search, the chosen satellite's first
{
	uint32_t t = now();
	unsigned o = SAT[s_sat].obj;

	for (unsigned i = 0; i < OBJECTS; i++)
		if (B->pass[i].set && t >= B->pass[i].set) {   // over
			B->from[i] = B->pass[i].set + 60u;
			memset(&B->pass[i], 0, sizeof B->pass[i]);
			if (B->job == i + 1u)
				B->job = 0;
		}
	if (B->job && B->job != o + 1u && !B->pass[o].set)
		B->job = 0;
	if (!B->job) {
		for (unsigned i = 0; i < OBJECTS && B->pass[o].set; i++)
			o = i;
		if (B->pass[o].set)
			return;
		B->job = (uint8_t)(o + 1u);
		if (B->from[o] < t)
			B->from[o] = B->from[o] && t - B->from[o] < 600u ? B->from[o] : t;
		seek_start(&B->seek, &ORB[o], B->from[o]);
		return;
	}
	o = B->job - 1u;
	if (seek(&B->seek, &ORB[o])) {
		B->pass[o] = B->seek.p;
		if (!B->pass[o].ok)
			B->pass[o].set = t + 21600u;               // none for two days: asked again in six hours
		B->job = 0;
		s_redraw = true;
	}
}

// ---- What is kept: the clock, the place, the marks, the orbits
static const StorageFeature_t *store(void) { return (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1); }

static uint32_t room(const StorageFeature_t *s)
{
	uint32_t n = APPDATA_MAX;

	if (s->rev >= 2 && s->size >= offsetof(StorageFeature_t, capacity) + sizeof s->capacity)
		n = s->capacity();
	return n < sizeof(Save_t) ? n : sizeof(Save_t);
}

static void keep(void)
{
	const StorageFeature_t *s = store();

	if (!s_dirty || gAppsUptimeMs - s_saved < 5200u)
		return;
	s_saved = gAppsUptimeMs;
	B->save.magic = MAGIC;
	B->save.sat = s_sat;
	if (!s || s->save(MAGIC, &B->save, room(s)))
		s_dirty = false;
}

static void built_in(void)
{
	List_t *l = &B->save.list;

	memset(l, 0, sizeof *l);
	l->nobj = ORBITS;
	l->nsig = sizeof SIG0 / sizeof SIG0[0];
	memcpy(l->orb, ORBIT, sizeof ORBIT);
	memcpy(l->oname, ONAME0, sizeof ONAME0);
	memcpy(l->sig, SIG0, sizeof SIG0);
}

static bool whole(const List_t *l)                     // each signal has its satellite, and each satellite a signal
{
	uint32_t has = 0;

	if (!l->nobj || l->nobj > MAXO || !l->nsig || l->nsig > MAXS)
		return false;
	for (unsigned i = 0; i < l->nsig; i++) {
		if (l->sig[i].obj >= l->nobj)
			return false;
		has |= 1u << l->sig[i].obj;
	}
	return has == (1u << l->nobj) - 1u;
}

static void recall(void)
{
	const StorageFeature_t *s = store();
	uint32_t n = s ? s->load(MAGIC, &B->save, sizeof B->save) : 0;

	if (s && !n)
		n = s->load(MAGIC_OLD, &B->save, offsetof(Save_t, list));
	if (n < offsetof(Save_t, mark) || (B->save.magic != MAGIC && B->save.magic != MAGIC_OLD)) {
		memset(&B->save, 0, sizeof B->save);
		// no place yet: 0, 0 and UTC until it is sent (!app loc, !app tz) or comes from the system; the page says POS:NONE
	}
	if (B->save.marks > MARKS)
		B->save.marks = MARKS;
	s_most = s ? (uint8_t)((room(s) - offsetof(Save_t, mark)) / sizeof(Mark_t)) : MARKS;
	if (s_most > MARKS)
		s_most = MARKS;
	if (B->save.marks > s_most)
		B->save.marks = s_most;
	if (n < sizeof B->save || !whole(&B->save.list))
		built_in();
	for (unsigned i = 0; i < OBJECTS; i++)             // the newer of the kept and the app's own
		for (unsigned k = 0; k < ORBITS; k++)
			if (ORB[i].id == ORBIT[k].id && ORB[i].t < ORBIT[k].t)
				ORB[i] = ORBIT[k];
	s_lat = B->save.lat;
	s_lon = B->save.lon;
	s_zone = B->save.zone;
	s_sat = B->save.sat < SATS ? B->save.sat : 0;
}

// The time and the place another app has learnt: app/fix.h of the system, copied, since older systems don't have it
#ifndef FIX_FEATURE_REV
#define FIX_FEATURE_REV 1u
enum { FIX_TIME = 1, FIX_PLACE = 2, FIX_ZONE = 4 };
typedef struct { uint32_t have, utc; uint16_t ms; int16_t zone; int32_t lat, lon; int16_t alt; uint8_t us_dst, spare; uint32_t place_utc; } Fix_t;
typedef struct { uint16_t size, rev; bool (*get)(Fix_t *f); void (*set)(const Fix_t *f); } FixFeature_t;
#endif
#ifndef SYS_FEATURE_FIX
#define SYS_FEATURE_FIX 54554u
#endif
static int32_t deg4_of(int32_t v) { return (v + (v < 0 ? -500 : 500)) / 1000; }

static void from_system(void)
{
	const FixFeature_t *s = (const FixFeature_t *)SYS_Feature(SYS_FEATURE_FIX, FIX_FEATURE_REV);
	Fix_t f;

	if (!s || s->size < sizeof *s || !s->get(&f))
		return;
	if (f.have & FIX_ZONE && f.zone % 60 == 0)
		B->save.zone = s_zone = (int8_t)(f.zone / 60);
	if (f.have & FIX_PLACE) {
		B->save.lat = s_lat = deg4_of(f.lat);
		B->save.lon = s_lon = deg4_of(f.lon);
		s_dirty = true;
		B->save.node |= FROM_PLACE;
	}
	if (f.have & FIX_TIME && f.utc > 946684800u) {     // counted from 2000 here
		clock_set(f.utc - 946684800u);
		B->save.up -= f.ms;
		B->save.node |= FROM_TIME;
	}
}

// ---- The receiver
static uint16_t s_r7e, s_r13;                          // as they were
static void usb_off(void)
{
	if (!s_usb)
		return;
	BK4819_WriteRegister(0x3D, s_r3d);
	BK4819_WriteRegister(0x73, s_r73);
	BK4819_WriteRegister(0x7E, s_r7e);
	BK4819_WriteRegister(0x13, s_r13);
	s_usb = false;
}

// The chip sets its gain by itself, in steps, and at zero IF a step is a thump in the speaker: something strong nearby can keep
// it stepping. So in USB the gain stands still (REG_7E bit 15), at its place 3, the one for weak signals, as the system's AM FIX
// has it; or lower (REG_13), when the band's noise or a strong signal is too much.
static uint8_t  s_gain;                                // V/M: 0 still, 1 and 2 lower, 3 the chip's own

static void gain(void)
{
	BK4819_WriteRegister(0x13, s_gain == 1 ? 0x02BF : s_gain == 2 ? 0x007F : s_r13);
	BK4819_WriteRegister(0x7E, s_gain == 3 ? s_r7e : (uint16_t)((s_r7e & 0x0FFFu) | 0xB000u));
}

// The receiver takes the new frequency. The system's BK4819_RxOn turns the chip's sound output off and on too, which pops.
static void restart(bool first)
{
	BK4819_WriteRegister(0x30, first ? 0 : 0x0200);
	BK4819_WriteRegister(0x30, 0xBFF1);
}

static const uint16_t FILTER[3] = { 0x3658, 0x0058, 0x7F18 };   // REG_43: 3 kHz as the system's, 1.7 kHz, 4.5 kHz
static const char FNAME[3][5] = { "", "NARR", "WIDE" };

// USB as the system sets it (radio.c, demod and RADIO_Apply): the IF at 0, no AFC, a narrow filter, the second baseband heard.
// There is no sideband filter: what is on the other side of the dial is heard too.
static void listen_usb(uint32_t f)
{
	int32_t d = (int32_t)(f - s_heard);

	if (s_usb && d < FINE && d > -FINE)
		return;
	if (s_tlm && s_usb && d < 60 && d > -60 && (T.down || T.run < 5u * T.dot / 2u))
		return;                                        // between two letters: tuning is a hole in the signal
	bool first = !s_usb;
	s_heard = f;
	T.hold = gAppsUptimeMs + 30u;
	if (s_usb)
		BK4819_SetFrequency(f - BEAT);
	else {
		RADIO_ProbeListen(f - BEAT);                   // the front end, the volume and the amplifier; FM so far
		s_r3d = BK4819_ReadRegister(0x3D);
		s_r73 = BK4819_ReadRegister(0x73);
		s_r7e = BK4819_ReadRegister(0x7E);
		s_r13 = BK4819_ReadRegister(0x13);
		gain();
		BK4819_WriteRegister(0x43, FILTER[s_filter]);
		BK4819_WriteRegister(0x3D, 0);
		BK4819_WriteRegister(0x73, (uint16_t)(s_r73 | 0x10u));
		BK4819_WriteRegister(0x47, (uint16_t)((BK4819_ReadRegister(0x47) & ~0x0F00u) | 0x0500u));
		s_usb = true;
	}
	restart(first);
}

static void listen(uint32_t f)
{
	if (SAT[s_sat].usb) {
		listen_usb(f);
		return;
	}
	f = (f + 50u) / 100u * 100u;                       // 1 kHz is near enough for FM
	if (f != s_heard || s_usb) {
		usb_off();
		s_heard = f;
		RADIO_ProbeListen(f);
	}
}

// Silent while a pass is waited for, until 10 s before it. The chip goes on listening, only its sound is cut.
static void quiet(bool on)
{
	static uint16_t af;
	uint16_t v = BK4819_ReadRegister(0x47);

	if (on && (v & 0x0F00u)) {
		af = v & 0x0F00u;
		BK4819_WriteRegister(0x47, (uint16_t)(v & ~0x0F00u));
	} else if (!on && !(v & 0x0F00u) && af)
		BK4819_WriteRegister(0x47, (uint16_t)(v | af));
}

// The screen stays lit through a pass. The system turns the light off by its own timer, so it is turned on again and
// again. Afterwards it is left alone: the next key starts the system's timer, and leaving the app puts the light right.
static void screen_light(void)
{
	const LightFeature_t *l = (const LightFeature_t *)SYS_Feature(SYS_FEATURE_LIGHT, 1);

	if (l)
		l->backlight(true);
}

// The system lights the green LED for as long as an app listens. It would say nothing here, so it is put out.
static void led_off(void)
{
	const LightFeature_t *l = (const LightFeature_t *)SYS_Feature(SYS_FEATURE_LIGHT, 1);

	if (l)
		l->led(false, false);
}

// Beeps before a pass: two a minute before, three when the sound comes back at 10 s, a long one as it rises. They come from
// the processor's own sound output, not the radio chip: the receiver is not touched.
static void alerts(const Pass_t *p, uint32_t t)
{
	int32_t left = p->ok ? (int32_t)(p->rise - t) : 1000000;

	if (left > 60)
		s_said = 0;
	else if (left > 10) {
		if (s_said < 1) {
			s_said = 1;
			s_beeps = 2;
			s_beep_at = gAppsUptimeMs;
		}
	} else if (left > 0) {
		if (s_said < 2) {
			s_said = 2;
			s_beeps = 3;
			s_beep_at = gAppsUptimeMs;
		}
	} else {
		if (s_said) {                                  // not for one that was up already
			s_beeps = 0;
			s_redraw = true;
			RADIO_Beep(1500, 700);
		}
		s_said = 0;
	}
	if (s_beeps && (int32_t)(gAppsUptimeMs - s_beep_at) >= 0) {
		s_beeps--;
		s_beep_at = gAppsUptimeMs + 300u;
		RADIO_Beep(1000, 120);
	}
}

static void graph(const Pass_t *p, uint32_t t)         // a sample of the strength
{
	unsigned at;

	if (B->g_rise != p->rise) {                        // a new pass: the last one is kept to compare
		if (B->g_rise)
			memcpy(B->g[1], B->g[0], GW);
		memset(B->g[0], 0, GW);
		B->g_rise = p->rise;
		B->g_set = p->set;
		B->g_sum = B->g_n = 0;
		B->g_at = 0;
	}
	at = (t - p->rise) * GW / (p->set - p->rise);
	if (at >= GW)
		return;
	if (at != B->g_at) {
		B->g_sum = B->g_n = 0;
		B->g_at = (uint8_t)at;
	}
	B->g_sum += RADIO_ProbeLevel();
	B->g_n++;
	at = B->g_sum / B->g_n;
	B->g[0][B->g_at] = (uint8_t)(at > 255u ? 255u : at < 1u ? 1u : at);
}

static void note(uint8_t what)
{
	s_note = what;
	s_toast = gAppsUptimeMs + 2500u;
}

static void mark(void)
{
	Mark_t *m;

	if (B->save.marks >= s_most) {                     // the oldest goes
		for (unsigned i = 1; i < s_most; i++)
			B->save.mark[i - 1u] = B->save.mark[i];
		B->save.marks--;
	}
	m = &B->save.mark[B->save.marks++];
	m->t = now();
	m->sat = s_sat;
	m->part = s_part;
	m->el = (uint8_t)(s_look.el > 0 ? s_look.el + 0.5f : 0);
	m->az = (uint16_t)s_look.az;
	m->trim = (int16_t)(s_trim[s_sat] + PART[s_part].off);
	m->level = (uint8_t)(RADIO_ProbeLevel() > 255u ? 255u : RADIO_ProbeLevel());
	s_dirty = true;
	note(NOTE_MARK);
}

// ---- Another list. Marks and trims go with their signals; a mark of one that is gone says so.
static void other(int by);

static bool same_text(const char *a, const char *b)
{
	while (*a && *a == *b)
		a++, b++;
	return *a == *b;
}

static void take(const List_t *l)
{
	uint8_t to[MAXS];
	int32_t trim[MAXS] = { 0 };

	for (unsigned i = 0; i < SATS; i++) {
		to[i] = 0xFF;
		for (unsigned k = 0; k < l->nsig; k++)
			if (same_text(SAT[i].name, l->sig[k].name) && ORB[SAT[i].obj].id == l->orb[l->sig[k].obj].id) {
				to[i] = (uint8_t)k;
				trim[k] = s_trim[i];
				break;
			}
	}
	for (unsigned i = 0; i < B->save.marks; i++) {
		Mark_t *m = &B->save.mark[i];
		m->sat = m->sat < SATS ? to[m->sat] : 0xFF;
	}
	bool stays = to[s_sat] != 0xFF;
	uint8_t part = s_part;
	s_sat = stays ? to[s_sat] : 0;
	memcpy(s_trim, trim, sizeof s_trim);
	B->save.list = *l;
	forget();
	other(0);
	if (stays)
		s_part = part;
	s_page = s_dirty = true;
}

static bool remove_sat(unsigned o)
{
	List_t *l = (List_t *)malloc(sizeof *l);
	unsigned n = 0;

	if (!l)
		return false;
	*l = B->save.list;
	l->nobj--;
	for (unsigned i = o; i < l->nobj; i++) {
		l->orb[i] = l->orb[i + 1u];
		memcpy(l->oname[i], l->oname[i + 1u], sizeof l->oname[i]);
	}
	for (unsigned i = 0; i < l->nsig; i++)
		if (l->sig[i].obj != o) {
			l->sig[n] = l->sig[i];
			l->sig[n].obj -= l->sig[n].obj > o;
			n++;
		}
	l->nsig = (uint8_t)n;
	take(l);
	for (unsigned i = 0; i < SATS; i++)                // on to its neighbour
		if (SAT[i].obj == (o < OBJECTS ? o : OBJECTS - 1u)) {
			s_sat = (uint8_t)i;
			break;
		}
	free(l);
	return true;
}

// ---- Over the cable or Bluetooth
#if MON_ENABLE
#define LIST_KIND "SAT"
#define LIST_MOST (MAXO + MAXS)
// ---- A list from the PC (radio_lists.py). This part is the same in MINI SAT, ID SCANNER and TONE OUT.
//   list            answers "@list KIND ROWS MOST SAVED *HHHH"
//   list get I      "@row I TEXT *HHHH", up to 8 rows from I on
//   list begin N    then  list row I TEXT  for each, then  list end CRC : nothing changes before that, or if anything is wrong
static bool        list_begin(unsigned n);              // the app's own side of it
static bool        list_row(const char *text);
static bool        list_end(void);
static unsigned    list_rows(void);
static void        list_text(char *b, unsigned i);
static uint32_t    s_lcrc;
static uint16_t    s_ln, s_lwant;
static bool        s_lopen;

static const char *list_word(const char *s, const char *w)   // what follows w, or 0
{
	while (*w)
		if (*s++ != *w++)
			return 0;
	return *s && *s != ' ' ? 0 : *s ? s + 1 : s;
}

static bool list_num(const char **s, uint32_t *v)      // a number, and the blank after it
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

static bool list_name(char *to, unsigned size, const char *s)   // the rest of the line: 1 to size - 1 letters the screen has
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

static void list_say(char *b)                          // the cable flips bits: a sum at the end, x = 31 x + letter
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
		if (i + 1u == s_ln)                            // again: its answer was lost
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

// Its rows: the satellites first,  O NORAD T MS N ND INC RAAN AOP MA ECC NAME  (Orbit_t's numbers), then  S OBJ USB DOWN UP NAME
static bool list_begin(unsigned n)
{
	(void)n;
	if (!B->in)
		B->in = (List_t *)malloc(sizeof *B->in);
	if (B->in)
		memset(B->in, 0, sizeof *B->in);
	return B->in != 0;
}

static bool list_row(const char *s)
{
	List_t *l = B->in;
	uint32_t v[10];
	bool neg = false;
	const char *a;

	if ((a = list_word(s, "O")) != 0) {
		Orbit_t *o = &l->orb[l->nobj];
		if (l->nobj >= MAXO)
			return false;
		for (int i = 0; i < 10; i++) {
			if (i == 4 && *a == '-') {
				neg = true;
				a++;
			}
			if (!list_num(&a, &v[i]))
				return false;
		}
		if (!v[0] || v[2] > 999u || v[3] < 50000000u || v[3] > 1700000000u || v[4] > 100000000u || v[5] > 1800000u ||
		    v[6] > 3600000u || v[7] > 3600000u || v[8] > 3600000u || v[9] > 9000000u)
			return false;
		for (unsigned i = 0; i < l->nobj; i++)
			if (l->orb[i].id == v[0])
				return false;
		*o = (Orbit_t){ v[0], (uint16_t)v[2], v[1], v[3], neg ? -(int32_t)v[4] : (int32_t)v[4], v[5], v[6], v[7], v[8], v[9] };
		return list_name(l->oname[l->nobj], sizeof l->oname[0], a) && ++l->nobj;
	}
	if ((a = list_word(s, "S")) != 0) {
		Sig_t *g = &l->sig[l->nsig];
		if (l->nsig >= MAXS)
			return false;
		for (int i = 0; i < 4; i++)
			if (!list_num(&a, &v[i]))
				return false;
		if (v[0] >= l->nobj || v[1] > 1u || v[2] < 1800000u || v[2] > 130000000u || v[3] > 1000000000u)
			return false;
		g->obj = (uint8_t)v[0];
		g->usb = v[1];
		g->down = v[2];
		g->up = v[3];
		return list_name(g->name, sizeof g->name, a) && ++l->nsig;
	}
	return false;
}

static bool list_end(void)
{
	if (!whole(B->in))
		return false;
	take(B->in);
	free(B->in);
	B->in = 0;
	return true;
}

static unsigned list_rows(void) { return OBJECTS + SATS; }

static char *list_put(char *o, uint32_t v) { return Put(PutInt(o, (int)v), " "); }

static void list_text(char *b, unsigned i)
{
	if (i < OBJECTS) {
		const Orbit_t *o = &ORB[i];
		b = list_put(list_put(list_put(list_put(Put(b, "O "), o->id), o->t), o->ms), o->n);
		b = list_put(list_put(list_put(list_put(b, (uint32_t)o->nd), o->inc), o->raan), o->aop);
		Put(list_put(list_put(b, o->ma), o->ecc), ONAME[i]);
	} else {
		const Sig_t *g = &SAT[i - OBJECTS];
		Put(list_put(list_put(list_put(list_put(Put(b, "S "), g->obj), g->usb), g->down), g->up), g->name);
	}
}

static const char *word(const char *s, const char *w)  // what follows w, or 0
{
	while (*w)
		if (*s++ != *w++)
			return 0;
	if (*s && *s != ' ')
		return 0;
	while (*s == ' ')
		s++;
	return s;
}

static bool degrees(const char **s, int32_t *v)        // x 1e4
{
	bool neg = **s == '-', any = false;
	int32_t r = 0;
	int places = -1;

	for (*s += neg ? 1 : 0; (**s >= '0' && **s <= '9') || **s == '.'; (*s)++) {
		if (**s == '.')
			places = 0;
		else if (places < 4) {
			if (r > 1800000)
				return false;
			r = r * 10 + **s - '0';
			any = true;
			if (places >= 0)
				places++;
		}
	}
	for (places = places < 0 ? 0 : places; places < 4; places++)
		r *= 10;
	while (**s == ' ')
		(*s)++;
	*v = neg ? -r : r;
	return any && r <= 1800000;
}

static char *day(char *o, uint32_t utc)                // 12/25
{
	Date_t d = date(to_local(utc));

	return two(Put(two(o, d.m), "/"), d.d);
}

static bool command(const char *s)
{
	const char *a;
	char b[100], *o;

	if (!B)
		return false;
	if (list_line(s))
		return true;
	if ((a = word(s, "utc")) != 0) {
		uint32_t v[6];
		for (int i = 0; i < 6; i++)
			if (!digits(a + (i ? 2 + 2 * i : 2), 2, &v[i]))
				return false;
		if (a[0] != '2' || a[1] != '0' || !v[1] || v[1] > 12 || !v[2] || v[2] > 31 || v[3] > 23 || v[4] > 59 || v[5] > 59)
			return false;
		clock_set(((days_((int)v[0], (int)v[1], (int)v[2]) * 24u + v[3]) * 60u + v[4]) * 60u + v[5]);
		if (s_ask) {
			s_ask = 0;
			s_page = true;
		}
		forget();
		return true;
	}
	if ((a = word(s, "tle1")) != 0)
		return tle_one(a, &B->one);
	if ((a = word(s, "tle2")) != 0) {
		if (!tle_two(a, &B->one))
			return false;
		for (unsigned i = 0; i < OBJECTS; i++)
			if (ORB[i].id == B->one.id) {
				ORB[i] = B->one;
				s_dirty = true;
				forget();
				Put(Put(b, "@sat orbit "), ONAME[i]);
				MON_Line(b);
				return true;
			}
		return false;
	}
	if ((a = word(s, "loc")) != 0) {
		int32_t n, e;
		if (!degrees(&a, &n) || !degrees(&a, &e) || n > 900000 || n < -900000)
			return false;
		B->save.lat = s_lat = n;
		B->save.lon = s_lon = e;
		B->save.node &= (uint8_t)~FROM_PLACE;
		s_dirty = true;
		forget();
		return true;
	}
	if ((a = word(s, "tz")) != 0) {
		int32_t h;
		if (!degrees(&a, &h) || h > 140000 || h < -120000)
			return false;
		B->save.zone = s_zone = (int8_t)(h / 10000);
		s_dirty = s_redraw = true;
		return true;
	}
	if (word(s, "passes")) {
		for (unsigned i = 0; i < OBJECTS; i++) {
			const Pass_t *p = &B->pass[i];
			o = Put(Put(b, "@pass "), ONAME[i]);
			if (!p->ok)
				Put(o, " -");
			else {
				o = hms(Put(day(Put(o, " "), p->rise), " "), p->rise, true);
				o = hms(Put(o, " to "), p->set, true);
				o = PutInt(Put(o, " el "), p->el);
				o = Put(Put(Put(o, " "), wind(p->az[0])), ">");
				o = Put(Put(Put(o, wind(p->az[1])), ">"), wind(p->az[2]));
				Put(o, in_sun(p, p->peak) ? " sun" : " dark");
			}
			MON_Line(b);
		}
		return true;
	}
	if (word(s, "marks")) {
		for (unsigned i = 0; i < B->save.marks; i++) {
			const Mark_t *m = &B->save.mark[i];
			o = Put(Put(b, "@mark "), (m->sat < SATS ? SAT[m->sat].name : "REMOVED"));
			o = hms(Put(day(Put(o, " "), m->t), " "), m->t, true);
			o = PutInt(Put(o, " el "), m->el);
			o = PutInt(Put(o, " az "), m->az);
			o = khz(Put(o, " tuned "), m->trim);
			PutInt(Put(o, " dbm "), m->level / 2 - 160);
			MON_Line(b);
		}
		return true;
	}
	return false;
}
#endif

// ---- The pages
static void row(int r, const char *b, uint16_t c)      // only what changed
{
	char t[22];
	int  n = 0;

	for (; b[n] && n < 21; n++)
		t[n] = b[n];
	t[n] = 0;
	for (int i = 0; ; i++) {
		if (t[i] != B->was[r][i])
			break;
		if (!t[i]) {
			if (B->was_c[r] == c)
				return;
			break;
		}
	}
	B->was_c[r] = c;
	memcpy(B->was[r], t, sizeof t);
	Print(r, t, c);
}

static void line(int r, int y, const char *b, uint16_t c)   // the same at any height
{
	char t[22];
	int  n = 0;
	bool same = B->was_c[r] == c;

	for (; b[n] && n < 21; n++)
		t[n] = b[n];
	t[n] = 0;
	for (int i = 0; same && i <= n; i++)
		same = t[i] == B->was[r][i];
	if (same)
		return;
	B->was_c[r] = c;
	memcpy(B->was[r], t, sizeof t);
	UI_PrintPadded(t, 1, (uint8_t)y, c, COLOR_BG, 21);
}

static void foot(const char *b, uint16_t c) { line(0, 119, b, c); }

static uint32_t s_opened;                              // when the app was
static void sources(uint16_t c)                        // where the time and the place are from: 22 letters, so in two pieces
{
	bool t = B->save.node & FROM_TIME, p = B->save.node & FROM_PLACE;
	char k[4] = { 1, t ? 'N' : 'M', p ? 'N' : s_lat || s_lon ? 'M' : '0', 0 };

	if (B->was_c[0] == c && B->was[0][0] == k[0] && B->was[0][1] == k[1] && B->was[0][2] == k[2])
		return;
	B->was_c[0] = c;
	memcpy(B->was[0], k, sizeof k);
	UI_PrintPadded(t ? "TIME:NODE" : "TIME:MANUAL", 1, 119, c, COLOR_BG, 11);
	ST7735S_FillRect(67, 119, 1, 8, COLOR_BG);
	UI_PrintPadded(p ? "POS:NODE" : s_lat || s_lon ? "POS:MANUAL" : "POS:NONE", 68, 119, c, COLOR_BG, 10);
}

static void blank(const char *title, const char *right)
{
	Clear(title, right);
	memset(B->was, 0, sizeof B->was);
	memset(B->was_c, 0, sizeof B->was_c);
	memset(B->cell, 0, sizeof B->cell);
	memset(B->icon, 0xFF, sizeof B->icon);
	B->strip = 0xFF;
	B->shown = 0xFFFFFFFFu;
	B->tl_sel = 0xFF;
}

// Gold is sunlight and grey is shadow, on every page.
#define SUN    RGB565(255, 190, 60)
#define SHADE  RGB565(125, 132, 165)
#define SUN2   RGB565(135, 98, 30)                     // still to come
#define SHADE2 RGB565(66, 70, 92)
#define RING   RGB565(75, 82, 100)
#define GRID   RGB565(30, 33, 42)
#define PICKED RGB565(12, 34, 66)

static bool cell(unsigned i, int x, int y, const char *b, int w, uint16_t c, int scale)   // w characters; true: it was drawn
{
	char t[10];
	int  n = 0;
	bool same = B->cell[i].c == c;

	for (; n < w && b[n]; n++)
		t[n] = b[n];
	while (n < w)
		t[n++] = ' ';
	t[n] = 0;
	for (int k = 0; same && k <= n; k++)
		same = t[k] == B->cell[i].s[k];
	if (same)
		return false;
	B->cell[i].c = c;
	memcpy(B->cell[i].s, t, sizeof t);
	UI_PrintString(t, (uint8_t)x, (uint8_t)y, c, COLOR_BG, (uint8_t)scale);
	return true;
}

enum { I_NONE, I_SUN, I_MOON, I_UP, I_DOWN };
static void icon(unsigned i, int x, int y, uint8_t what)
{
	static const uint8_t BITS[5][7] = {
		{ 0 }, { 0x1C, 0x3E, 0x7F, 0x7F, 0x7F, 0x3E, 0x1C }, { 0x1C, 0x30, 0x60, 0x60, 0x60, 0x31, 0x1E },
		{ 0x08, 0x1C, 0x3E, 0x7F, 0x1C, 0x1C, 0x1C }, { 0x1C, 0x1C, 0x1C, 0x7F, 0x3E, 0x1C, 0x08 } };
	uint16_t c = what == I_SUN ? SUN : what == I_MOON ? SHADE : what == I_UP ? COLOR_RX : COLOR_WARN;

	if (B->icon[i] == what)
		return;
	B->icon[i] = what;
	ST7735S_SetWindow((uint8_t)x, (uint8_t)y, 7, 7);
	for (int r = 0; r < 7; r++)
		for (int k = 6; k >= 0; k--)
			ST7735S_PushPixel(BITS[what][r] >> k & 1 ? c : COLOR_BG);
	ST7735S_End();
}

// The sky as seen lying on one's back, but with east to the right, as on a map: the middle is straight up, the rim the horizon.
static void dot(int x, int y, uint8_t c)
{
	uint8_t *p;

	if (x < 0 || y < 0 || x >= MAP || y >= MAP)
		return;
	p = &B->pic[y][x / 2];
	*p = (uint8_t)(x & 1 ? (*p & 0x0F) | c << 4 : (*p & 0xF0) | c);
}

static void stroke(int x, int y, int x2, int y2, uint8_t c)
{
	int dx = x2 > x ? x2 - x : x - x2, dy = y2 > y ? y - y2 : y2 - y, e = dx + dy;

	for (;;) {
		int e2 = 2 * e;
		dot(x, y, c);
		if (x == x2 && y == y2)
			return;
		if (e2 >= dy) {
			e += dy;
			x += x2 > x ? 1 : -1;
		}
		if (e2 <= dx) {
			e += dx;
			y += y2 > y ? 1 : -1;
		}
	}
}

static void ring(int r, uint8_t c)
{
	int x = r, y = 0, e = 1 - r;

	while (x >= y) {
		for (int k = 0; k < 8; k++) {
			int a = k & 1 ? x : y, b = k & 1 ? y : x;
			dot(MAP / 2 + (k & 2 ? a : -a), MAP / 2 + (k & 4 ? b : -b), c);
		}
		y++;
		if (e < 0)
			e += 2 * y + 1;
		else {
			x--;
			e += 2 * (y - x) + 1;
		}
	}
}

static void place(const Look_t *l, int *x, int *y)     // where it is on the map
{
	float s, c, r = (l->el < 0 ? 90 : 90 - l->el) * (MR / 90.0f);

	sincos_(turn(l->az * PI / 180), &s, &c);
	*x = (int)(MAP / 2 + 0.5f + r * s);
	*y = (int)(MAP / 2 + 0.5f - r * c);
}

static void path_step(const Pass_t *p)                 // one more point of the chosen pass
{
	uint8_t o = SAT[s_sat].obj;
	int     x, y;
	Look_t  l;

	if (!p->ok)
		return;
	if (B->path_rise != p->rise || B->path_obj != o) {
		B->path_rise = p->rise;
		B->path_obj = o;
		B->path_n = 0;
	}
	if (B->path_n == PATH)
		return;
	l = look(&ORB[o], p->rise + (p->set - p->rise) * B->path_n / (PATH - 1u));
	place(&l, &x, &y);
	B->px[B->path_n] = (int8_t)x;
	B->py[B->path_n] = (int8_t)y;
	B->plit[B->path_n++] = l.lit;
}

#define MX 7                     // the map's corner on the screen
#define MY 44
static void sky_map(const Pass_t *p, uint32_t t, bool up, bool blink)
{
	static const uint16_t PAL[8] = { COLOR_BG, GRID, RING, SUN, SHADE, SUN2, SHADE2, COLOR_TEXT };
	unsigned n = p->ok && B->path_rise == p->rise && B->path_obj == SAT[s_sat].obj ? B->path_n : 0;
	unsigned gone = up ? (t - p->rise) * (PATH - 1u) / (p->set - p->rise) : n;
	int      x = 0, y = 0;
	uint32_t is;

	if (up)
		place(&s_look, &x, &y);
	else if (n) {
		x = B->px[0];
		y = B->py[0];
	}
	is = (uint32_t)x | (uint32_t)y << 7 | n << 14 | gone << 21 | (uint32_t)(up ? s_look.lit : 0) << 28 | (uint32_t)blink << 29;
	if (is == B->shown)
		return;
	B->shown = is;
	memset(B->pic, 0, sizeof B->pic);
	ring(MR / 3, 1);
	ring(MR * 2 / 3, 1);
	stroke(MAP / 2 - MR, MAP / 2, MAP / 2 + MR, MAP / 2, 1);
	stroke(MAP / 2, MAP / 2 - MR, MAP / 2, MAP / 2 + MR, 1);
	ring(MR, 2);
	for (unsigned i = 1; i < n; i++)
		stroke(B->px[i - 1u], B->py[i - 1u], B->px[i], B->py[i], (uint8_t)((B->plit[i] ? 3 : 4) + (i > gone ? 2 : 0)));
	if (n && !blink)
		for (int r = -3; r <= 3; r++)
			for (int k = -3; k <= 3; k++) {
				int d = r * r + k * k;
				if (d <= 10)
					dot(x + k, y + r, d > 5 ? 7 : !up ? 0 : s_look.lit ? 3 : 4);
			}
	ST7735S_SetWindow(MX, MY, MAP, MAP);
	for (int r = 0; r < MAP; r++)
		for (int k = 0; k < MAP; k++)
			ST7735S_PushPixel(PAL[B->pic[r][k / 2] >> (k & 1 ? 4 : 0) & 7]);
	ST7735S_End();
}

#define GH 78                    // the graph's height
static int level_y(unsigned l)                         // -135 to -80 dBm
{
	int y = ((int)l - 50) * GH / 110;

	return y < 1 ? 1 : y > GH ? GH : y;
}

static char *brief(char *o, int32_t s)                 // four characters: 9:59, 32M, 3H05, 14H
{
	return s < 600 ? span(o, s) : s < 3600 ? Put(PutInt(o, (int)(s / 60)), "M") : s < 36000 ? span(o, s) : Put(PutInt(o, (int)(s / 3600)), "H");
}

#define RX_ 80                   // the right side's column
static void track_page(bool full, const Pass_t *p, uint32_t t, bool up)
{
	char b[48], *o;
	uint32_t f = 0;
	int32_t  left = 0;
	bool     sun = false, soon;
	uint8_t  w;

	if (full) {
		UI_PrintString("N", MX + MAP / 2 - 2, MY - 7, COLOR_DIM, COLOR_BG, 1);
		UI_PrintString("S", MX + MAP / 2 - 2, MY + MAP, COLOR_DIM, COLOR_BG, 1);
		UI_PrintString("W", 1, MY + MAP / 2 - 3, COLOR_DIM, COLOR_BG, 1);
		UI_PrintString("E", MX + MAP, MY + MAP / 2 - 3, COLOR_DIM, COLOR_BG, 1);
	}
	mhz(b, s_heard);
	cell(0, 4, 14, b, 9, up ? COLOR_RX : COLOR_TEXT, 2);
	w = (uint8_t)(level_y(s_level) * 120 / GH);
	if ((w | (up ? 0x80 : 0)) != B->strip) {
		B->strip = (uint8_t)(w | (up ? 0x80 : 0));
		ST7735S_FillRect(4, 32, w, 2, up ? COLOR_RX : COLOR_DIM);
		if (w < 120)
			ST7735S_FillRect((uint8_t)(4 + w), 32, (uint8_t)(120 - w), 2, COLOR_FAINT);
	}
	if (s_clock && p->ok) {
		sun = up ? in_sun(p, t) : p->lit;
		f = p->flip[0] && (!up || t < p->flip[0]) ? p->flip[0] : up && p->flip[1] && t < p->flip[1] ? p->flip[1] : 0;
		left = (int32_t)((up ? p->set : p->rise) - t);
	}
	// the dot blinks before it rises, sets, or goes in or out of the sun
	soon = s_clock && p->ok && (left <= 60 || (up && f && f - t <= 60u));
	sky_map(p, t, up, soon && gAppsUptimeMs / 500u % 2u);

	if (!s_clock || !p->ok) {
		cell(1, RX_, 36, "", 4, COLOR_TEXT, 2);
		cell(2, RX_, 54, "", 4, COLOR_TEXT, 2);
		icon(0, 118, 58, I_NONE);
		icon(1, RX_, 74, I_NONE);
		icon(2, RX_, 97, I_NONE);
		cell(3, RX_ + 10, 74, "", 6, COLOR_TEXT, 1);
		cell(4, RX_ - 2, 86, !s_clock || p->set ? " NO" : "", 3, COLOR_DIM, 1);
		cell(5, RX_ + 18, 86, !s_clock ? "CLOCK" : p->set ? " PASS" : "WAIT", 5, COLOR_DIM, 1);
		cell(6, RX_ + 10, 97, "", 6, COLOR_TEXT, 1);
	} else {
		cell(1, RX_, 36, wind(up ? (unsigned)s_look.az : p->az[0]), 4, COLOR_TEXT, 2);
		if (up) {
			int el = (int)(s_look.el + 0.5f), x = RX_ + (el > 9 ? 25 : 13);
			PutInt(b, el);
			if (cell(2, RX_, 54, b, 4, COLOR_TEXT, 2)) {        // over the countdown's four
				B->icon[0] = 0xFF;
				ST7735S_FillRect((uint8_t)x, 54, 4, 4, COLOR_TEXT);
				ST7735S_FillRect((uint8_t)(x + 1), 55, 2, 2, COLOR_BG);
			}
			icon(0, 118, 58, t < p->peak ? I_UP : I_DOWN);
			cell(4, RX_ - 2, 86, "SET", 3, COLOR_DIM, 1);
			span(b, left);
		} else {
			brief(b, left);
			icon(0, 118, 58, I_NONE);
			cell(2, RX_, 54, b, 4, left <= 60 ? COLOR_WARN : COLOR_INFO, 2);
			cell(4, RX_ - 2, 86, "MAX", 3, COLOR_DIM, 1);
			PutInt(Put(b, " "), p->el);
		}
		cell(5, RX_ + 18, 86, b, 5, COLOR_TEXT, 1);
		icon(1, RX_, 74, sun ? I_SUN : I_MOON);
		cell(3, RX_ + 10, 74, sun ? "SUN" : "SHADOW", 6, sun ? SUN : SHADE, 1);
		icon(2, RX_, 97, !f ? I_NONE : sun ? I_MOON : I_SUN);   // what comes next, and when
		b[0] = 0;
		if (f && up)
			span(b, (int32_t)(f - t));
		else if (f)
			hms(b, f, false);
		else if (!up)
			Put(b, "RISE");
		cell(6, RX_ + 10, 97, b, 6, !f ? COLOR_DIM : sun ? SHADE : SUN, 1);
	}
	b[0] = 0;
	if (up || !s_clock || !p->ok) {
		if (IS_TRANSIT)
			Put(b, PART[s_part].name);
		else if (SAT[s_sat].up)
			APPS_FormatMhz(b, SAT[s_sat].up);
		cell(7, RX_, 108, b, 8, COLOR_INFO, 1);
	} else {
		hms(b, p->rise, true);
		cell(7, RX_, 108, b, 8, COLOR_TEXT, 1);
	}

	f = COLOR_DIM;
	if (s_leaving) {
		Put(b, "EXIT AGAIN: CLOSE");
		f = COLOR_WARN;
	} else if ((int32_t)(s_toast - gAppsUptimeMs) > 0) {
		if (s_note == NOTE_MARK)
			PutInt(Put(b, "MARKS SAVED: "), B->save.marks);
		else if (s_note == NOTE_FILTER)
			Put(Put(b, "FILTER "), !SAT[s_sat].usb ? "USB ONLY" : s_filter == 1 ? "NARROW 1.7 KHZ" : s_filter ? "WIDE 4.5 KHZ" : "3 KHZ");
		else if (s_note == NOTE_GAIN)
			Put(Put(b, "GAIN "), s_gain == 0 ? "LOCKED, MAX" : s_gain == 1 ? "LOCKED, -16 DB" : s_gain == 2 ? "LOCKED, -30 DB" : "AUTOMATIC");
		else if (s_note == NOTE_CLOCK)
			hms(Put(b, "CLOCK "), t, true);
		else {
			bool part = s_note == NOTE_PART && IS_TRANSIT;
			o = khz(Put(Put(b, part ? PART[s_part].name : "TRIM"), " "), s_trim[s_sat] + PART[s_part].off);
			if (!part)
				khz(Put(o, " DOP"), s_shift);
		}
		f = COLOR_ACCENT;
	} else if (!s_clock) {
		Put(b, "5: SET CLOCK");
		f = COLOR_WARN;
	} else if (gAppsUptimeMs - s_opened < 6000u || (!up && (gAppsUptimeMs - s_opened) % 12000u < 4000u)) {
		sources(gAppsUptimeMs - s_opened < 6000u ? COLOR_ACCENT : COLOR_DIM);      // on opening, and now and then while waiting
		return;
	} else if (up) {
		o = Put(PutInt(b, (int)s_level / 2 - 160), "DBM");
		while (o < b + 13)
			*o++ = ' ';
		hms(o, t, true);
		if (SAT[s_sat].usb && s_filter)
			memcpy(b + 8, FNAME[s_filter], 4);
	} else
		Put(hms(b, t, true), s_hear ? " AUDIO ON" : " MENU: AUDIO");
	foot(b, (uint16_t)f);
}

// The next six hours, a line for each satellite: the higher the pass, the higher its hump.
#define TX_ 46
#define TY(o) (23 + 12 * (int)((o) - B->tl_top))
#define TL_ROWS 7u
#define UNSEEN 0x7F
static bool hour_at(unsigned c)                        // an hour begins in this column
{
	uint32_t a = to_local(B->tl_t + c * COL_S);

	return a / 3600u != (a + COL_S) / 3600u;
}

static void timeline(unsigned o, unsigned c, unsigned n)   // n columns of a line
{
	uint16_t bg = o == B->tl_sel ? PICKED : COLOR_BG;
	uint8_t  hours[COLS / 8] = { 0 };

	if (o < B->tl_top || o >= B->tl_top + TL_ROWS)
		return;
	for (unsigned i = c; i < c + n; i++)
		if (hour_at(i))
			hours[i / 8] |= (uint8_t)(1u << i % 8);
	ST7735S_SetWindow((uint8_t)(TX_ + c), (uint8_t)TY(o), (uint8_t)n, 10);
	for (int y = 9; y >= 0; y--)
		for (unsigned i = c; i < c + n; i++) {
			uint8_t v = B->tl[o][i];
			bool bar = v != UNSEEN && (v & 0x0F) > y;
			ST7735S_PushPixel(bar ? v & 0x80 ? SUN : SHADE : !i ? COLOR_RX : hours[i / 8] >> i % 8 & 1 ? GRID : bg);
		}
	ST7735S_End();
}

static void timeline_step(bool show)                   // a column more; two looks
{
	uint32_t t = now(), by = B->tl_t && t >= B->tl_t ? (t - B->tl_t) / COL_S : COLS;

	if (by) {
		if (by >= COLS) {
			B->tl_t = t;
			memset(B->tl, UNSEEN, sizeof B->tl);
		} else {
			B->tl_t += by * COL_S;
			for (unsigned o = 0; o < OBJECTS; o++)
				for (unsigned i = 0; i < COLS; i++)
					B->tl[o][i] = i + by < COLS ? B->tl[o][i + by] : UNSEEN;
		}
		B->tl_at = 0;
		s_page = show;
		return;
	}
	while (B->tl_at < OBJECTS * COLS) {
		unsigned i = B->tl_at++, c = i / OBJECTS, o = i % OBJECTS;
		uint8_t *v = &B->tl[o][c];
		if (*v != UNSEEN)
			continue;
		*v = 0;
		for (unsigned k = 0; k < 2; k++) {
			Look_t l = look(&ORB[o], B->tl_t + c * COL_S + 67u + 135u * k);
			uint8_t h = l.el > 0 ? (uint8_t)(l.el > 63 ? 10 : 1 + (int)(l.el / 7)) : 0;
			if (h > (*v & 0x0F))
				*v = (uint8_t)(h | (l.lit ? 0x80 : 0));
		}
		if (show)
			timeline(o, c, 1);
		return;
	}
}

static void passes_page(bool full, uint32_t t)
{
	unsigned sel = SAT[s_sat].obj;
	const Pass_t *p = &B->pass[sel];
	char b[48], *o;

	if (!s_clock) {
		row(3, "5: SET CLOCK", COLOR_WARN);
		return;
	}
	unsigned top = sel < B->tl_top ? sel : sel >= B->tl_top + TL_ROWS ? sel - TL_ROWS + 1u : B->tl_top;
	if (top != B->tl_top) {                            // more than fit: the chosen one comes into view
		B->tl_top = (uint8_t)top;
		s_page = s_redraw = true;
		return;
	}
	if (full)
		for (unsigned c = 0, last = 0; c < COLS; c++)
			if (hour_at(c)) {
				two(b, (unsigned)(to_local(B->tl_t + (c + 1u) * COL_S) / 3600u % 24u));
				if (TX_ + c >= last + 4u && TX_ + c <= 120u) {
					UI_PrintString(b, (uint8_t)(TX_ + c - 5), 13, COLOR_DIM, COLOR_BG, 1);
					last = TX_ + c + 12u;
				}
			}
	for (unsigned i = top; i < OBJECTS && i < top + TL_ROWS; i++) {
		bool up = is_up(&B->pass[i], t), lit = i == sel;
		if (full || (B->tl_sel != sel && (i == sel || i == B->tl_sel)) || up != B->tl_up[i]) {
			uint8_t was = B->tl_sel;
			B->tl_up[i] = up;
			B->tl_sel = (uint8_t)sel;
			ST7735S_FillRect(0, (uint8_t)(TY(i) - 1), 128, 12, lit ? PICKED : COLOR_BG);
			UI_PrintString(ONAME[i], 2, (uint8_t)(TY(i) + 1), up ? COLOR_RX : lit ? COLOR_TEXT : COLOR_DIM, lit ? PICKED : COLOR_BG, 1);
			timeline(i, 0, COLS);
			B->tl_sel = was;
		}
	}
	B->tl_sel = (uint8_t)sel;
	b[0] = 0;
	if (p->ok) {
		o = is_up(p, t) ? Put(b, "IN VIEW ") : hms(b, p->rise, true);
		o = PutInt(Put(o, " MAX "), p->el);
		int m = (int)(p->set - p->rise + 30u) / 60;
		Put(PutInt(Put(o, " "), m > 99 ? m / 60 : m), m > 99 ? "H" : "MIN");
	} else
		Put(b, p->set ? "NO PASS IN 48 HOURS" : "CALCULATING");
	line(1, 108, b, p->ok && !in_sun(p, p->peak) ? SHADE : SUN);
	if (s_leaving) {
		foot("9 AGAIN: DELETE", COLOR_WARN);
		return;
	}
	o = Put(b, SAT[s_sat].name);
	if (p->ok) {
		o = Put(Put(Put(o, " "), wind(p->az[0])), ">");
		Put(Put(Put(o, wind(p->az[1])), ">"), wind(p->az[2]));
	}
	foot(b, COLOR_INFO);
}

#define GY 26
static void column(unsigned i, bool now_)              // now_: where it is now
{
	int y = B->g[0][i] ? level_y(B->g[0][i]) : 0, old = B->g[1][i] ? level_y(B->g[1][i]) : 0;

	ST7735S_SetWindow((uint8_t)(4 + i), GY, 1, GH);
	for (int h = GH; h > 0; h--) {                     // green, brighter and then yellow upwards
		int r = h > 34 ? (h - 34) * 5 : 0, g = 110 + h * 2;
		ST7735S_PushPixel(h == old ? COLOR_WARN : h <= y ? RGB565(r, g, 70) : now_ ? RING : h % 26 == 1 ? GRID : COLOR_BG);
	}
	ST7735S_End();
}

static void graph_page(bool full, const Pass_t *p, uint32_t t, bool up)
{
	char b[48], *o;
	uint32_t a = up ? p->rise : B->g_rise, z = up ? p->set : B->g_set;

	if (full)
		for (unsigned i = 0; i < GW; i++)
			column(i, up && i == B->g_at + 1u);
	else if (up)
		for (unsigned i = B->g_at > 1 ? B->g_at - 2u : 0; i <= B->g_at + 1u && i < GW; i++)
			column(i, i == B->g_at + 1u);
	o = Put(PutInt(b, (int)s_level / 2 - 160), " DBM");
	if (up)
		PutInt(Put(o, "      EL "), (int)(s_look.el + 0.5f));
	line(1, 14, b, up ? COLOR_TEXT : COLOR_DIM);
	b[0] = 0;
	if (a && s_clock) {
		o = hms(b, a, false);
		while (o < b + 16)
			*o++ = ' ';
		hms(o, z, false);
	}
	line(2, 107, b, COLOR_DIM);
	if (up)
		span(Put(b, "SETS IN "), (int32_t)(p->set - t));
	else
		Put(b, a ? "DOTS: PREVIOUS PASS" : "RECORDS DURING PASS");
	foot(b, up ? COLOR_INFO : COLOR_DIM);
}

static int s_ky;

static void a_key(const char *k, const char *what)
{
	uint8_t y = (uint8_t)s_ky;
	int n = 0;

	while (k[n])
		n++;
	ST7735S_FillRect((uint8_t)(36 - 6 * n), (uint8_t)(y - 1), (uint8_t)(6 * n + 1), 9, COLOR_DIM);
	UI_PrintString(k, (uint8_t)(37 - 6 * n), y, COLOR_BG, COLOR_DIM, 1);
	UI_PrintString(what, 42, y, COLOR_TEXT, COLOR_BG, 1);
	s_ky += s_pg == P_TRACK ? 10 : 11;
}

static void a_color(uint16_t c, const char *what)
{
	ST7735S_FillRect(24, (uint8_t)s_ky, 13, 7, c);
	UI_PrintString(what, 42, (uint8_t)s_ky, COLOR_DIM, COLOR_BG, 1);
	s_ky += 11;
}

static void keys_page(bool up)                         // the keys of the page it is over; the tracking goes on behind it
{
	static const char TITLE[5][12] = { "TRACK KEYS", "PASSES KEYS", "GRAPH KEYS", "MARKS KEYS", "TLM KEYS" };
	static const char NEXT[5][13] = { "PASSES PAGE", "GRAPH PAGE", "MARKS PAGE", "AO-7 TLM", "TRACK PAGE" };
	bool usb = SAT[s_sat].usb, tunes = s_pg == P_TRACK || s_pg == P_GRAPH || s_tlm;

	blank(TITLE[s_pg], "");
	s_ky = 14;
	a_key("UP DN", s_pg == P_MARKS ? "NEWER, OLDER" : "SATELLITE");
	a_key("2", NEXT[s_pg == P_MARKS && !IS_AO7 ? P_TLM : s_pg]);
	if (tunes) {
		if (s_pg == P_TRACK && !up)
			a_key("MENU", s_hear ? "AUDIO OFF" : "AUDIO ON");
		a_key("*", "SAVE MARK");
		a_key("0", IS_TRANSIT ? "NEXT SIGNAL" : "RESET TUNING");
		a_key("4 6", "100 HZ");
		a_key("7 9", "1 KHZ");
		if (usb)
			a_key("8", "FILTER");
	}
	if (s_pg == P_TRACK) {
		a_key("1 3", "CLOCK 1 SEC");
		a_key("5", "SET CLOCK");
	} else if (s_pg == P_MARKS)
		a_key("0", "CLEAR (TWICE)");
	else if (s_pg == P_PASSES)
		a_key("9", "DELETE (TWICE)");
	if (s_pg != P_TRACK)
		a_key("EXIT", "TRACK PAGE");
	if (s_pg == P_TRACK)
		a_key("EXIT", up ? "CLOSE (TWICE)" : "CLOSE APP");
	s_ky += 5;
	if (s_pg == P_PASSES) {
		a_color(SUN, "IN SUNLIGHT");
		a_color(SHADE, "IN SHADOW");
		a_color(COLOR_RX, "NOW / IN VIEW");
		UI_PrintString("HEIGHT = ELEVATION", 4, (uint8_t)s_ky, COLOR_DIM, COLOR_BG, 1);
	} else if (s_pg == P_GRAPH) {
		a_color(COLOR_RX, "THIS PASS");
		a_color(COLOR_WARN, "PREVIOUS PASS");
	}
}

static void marks_page(void)
{
	char b[48], *o;

	for (int i = 0; i < 4; i++) {
		int k = (int)B->save.marks - 1 - s_scroll - i;
		b[0] = 0;
		if (k < 0) {
			row(2 * i, i || B->save.marks ? "" : "NO MARKS SAVED", COLOR_TEXT);
			row(2 * i + 1, i || B->save.marks ? "" : "* SAVES A MARK", COLOR_DIM);
			continue;
		}
		const Mark_t *m = &B->save.mark[k];
		Date_t d = date(to_local(m->t));
		o = Put(b, (m->sat < SATS ? SAT[m->sat].name : "REMOVED"));
		o = two(Put(two(Put(o, " "), d.m), "/"), d.d);
		hms(Put(o, " "), m->t, false);
		row(2 * i, b, COLOR_TEXT);
		o = PutInt(Put(b, " EL"), m->el);
		o = Put(PutInt(Put(o, " "), m->level / 2 - 160), "DBM T");
		khz(o, m->trim);
		row(2 * i + 1, b, COLOR_DIM);
	}
	row(9, s_leaving ? "0 AGAIN: CLEAR ALL" : "UP/DN  0 CLEAR", s_leaving ? COLOR_WARN : COLOR_DIM);
}

// It is drawn a line at a time: drawing takes time from the listening.
static void tlm_page(bool full, int left)
{
	char b[40], *o = b;
	unsigned i, at;

	(void)full;
	at = B->row = (uint8_t)((B->row + 1u) % 10u);
	b[0] = 0;
	if (at == 0) {
		o = mhz(b, s_heard);
		if (left >= 0)
			span(Put(PutInt(Put(o, " EL"), (int)(s_look.el + 0.5f)), " "), left);
		else
			Put(o, " NOT IN VIEW");
	} else if (at == 1) {
		if (tlm_span() < 7)
			Put(b, "NO KEYING DETECTED");
		else {
			o = Put(PutInt(b, 1200 / T.dot), "WPM +");
			o = Put(PutInt(o, tlm_span() / 2), "DB FRAMES ");
			PutInt(o, T.frames);
		}
	} else if (at == 2)
		Put(b, T.text);
	else if (at < 9) {
		o = PutInt(b, at - 2);
		o = Put(o, " ");
		for (i = 0; i < 4; i++)
			o = Put(Put(o, "  "), T.val[(at - 3) * 4 + i][0] ? T.val[(at - 3) * 4 + i] : "--");
	} else
		for (i = 0; i < SENSES && !b[0]; i++)
			sense(b, (gAppsUptimeMs / 3000u + i) % SENSES);
	row((int)at, b, at == 2 ? COLOR_RX : at < 2 ? COLOR_INFO : at < 9 ? COLOR_TEXT : COLOR_ACCENT);
}

// ---- Setting the clock
static int figure(KEY_Code_t k)
{
	static const uint8_t K[10] = { KEY_0, KEY_1, KEY_2, KEY_3, KEY_4, KEY_5, KEY_6, KEY_7, KEY_8, KEY_9 };

	for (int i = 0; i < 10; i++)
		if (K[i] == k)
			return i;
	return -1;
}

static bool typed(uint32_t *v)                         // the figures: MM DD YY, or seconds into the day
{
	int a = (s_dig[0] - '0') * 10 + s_dig[1] - '0', b = (s_dig[2] - '0') * 10 + s_dig[3] - '0';
	int c = (s_dig[4] - '0') * 10 + s_dig[5] - '0';

	if (s_nd != 6)
		return false;
	if (s_ask == 1) {
		if (a < 1 || a > 12 || b < 1 || b > 31 || c < 26 || c > 60)
			return false;
		*v = days_(c, a, b);
		return true;
	}
	*v = (uint32_t)((a * 60 + b) * 60 + c);
	return a < 24 && b < 60 && c < 60;
}

static uint32_t s_day;                                 // the date typed, while the time is

static void ask(uint8_t what)
{
	s_ask = what;
	s_nd = 0;
	memset(s_dig, 0, sizeof s_dig);
	s_page = s_redraw = true;
	if (what == 1 && B->save.t) {                      // the date it was: often still right
		Date_t d = date(to_local(s_clock ? now() : B->save.t));
		two(two(two(s_dig, d.m), d.d), d.y);
		s_nd = 6;
	}
}

static void ask_key(KEY_Code_t k)
{
	int f = figure(k);
	uint32_t v;

	if (s_ask == 3) {
		if (k == KEY_ACT_MENU) {
			s_clock = true;
			ask(0);
		} else if (k == KEY_5 || k == KEY_ACT_EXIT)
			ask(1);
		return;
	}
	if (f >= 0) {
		if (s_ask == 1 && s_nd == 6) {                 // over the date that was offered
			s_nd = 0;
			memset(s_dig, 0, sizeof s_dig);
		}
		if (s_nd < 6)
			s_dig[s_nd++] = (char)('0' + f);
	} else if (k == KEY_ACT_DOWN) {
		if (s_nd)
			s_dig[--s_nd] = 0;
	} else if (k == KEY_ACT_EXIT)
		ask(s_ask == 2 ? 1 : 0);
	else if (k == KEY_ACT_MENU) {
		if (!typed(&v)) {
			RADIO_Beep(400, 150);
			return;
		}
		if (s_ask == 1) {
			s_day = v;
			ask(2);
		} else {
			clock_set(to_utc(s_day * 86400u + v));
			forget();
			ask(0);
			s_opened = gAppsUptimeMs;
		}
	}
}

static void ask_page(bool full)
{
	char b[40], *o;
	int n = 0;
	uint32_t v;

	if (full)
		blank(s_ask == 1 ? "DATE" : s_ask == 2 ? "TIME" : "VERIFY CLOCK", "");
	if (s_ask == 3) {
		uint32_t t = now();
		Date_t d = date(to_local(t));
		hms(b, t, true);
		PrintBig(24, b, COLOR_TEXT);
		o = two(Put(two(b, d.m), "/"), d.d);
		two(Put(o, "/20"), d.y);
		row(4, b, COLOR_TEXT);
		row(6, "MENU: CORRECT", COLOR_INFO);
		row(7, "5: SET CLOCK", COLOR_INFO);
		row(9, "RESET BY POWER-OFF", COLOR_DIM);
		return;
	}
	for (int i = 0; i < 6; i++) {
		b[n++] = i < s_nd ? s_dig[i] : '-';
		if (i == 1 || i == 3)
			b[n++] = s_ask == 1 ? '/' : ':';
	}
	b[n] = 0;
	PrintBig(24, b, s_nd == 6 && !typed(&v) ? COLOR_WARN : COLOR_TEXT);
	row(4, s_ask == 1 ? "MONTH DAY YEAR" : "LOCAL TIME, 24 HOURS", COLOR_DIM);
	row(5, s_ask == 1 ? "MENU: NEXT" : "ENTER NEXT MINUTE,", COLOR_INFO);
	row(6, s_ask == 1 ? "" : "MENU AT :00 SECONDS", COLOR_INFO);
	row(8, "DN DELETE  EXIT BACK", COLOR_DIM);
}

// ---- The app
static void enter(void)
{
	B = (Big_t *)malloc(sizeof(Big_t));
	if (!B)
		return;
	memset(B, 0, sizeof *B);
	recall();
	tlm_clear();
	s_saved = gAppsUptimeMs;
	RADIO_ProbeBegin();
#if MON_ENABLE
	gMonApp = command;
#endif
	s_opened = gAppsUptimeMs;
	from_system();
	ask(s_clock ? 0 : B->save.t && gAppsUptimeMs >= B->save.up ? 3 : 1);
}

static void leave(void)
{
#if MON_ENABLE
	gMonApp = 0;
#endif
	if (!B)
		return;
	keep();
	free(B->in);
	RADIO_ProbeListen(0);
	usb_off();
	RADIO_ProbeEnd();
	free(B);
	B = 0;
}

static void other(int by)                              // another satellite
{
	s_sat = (uint8_t)((s_sat + SATS + (unsigned)by) % SATS);
	usb_off();                                         // another band perhaps: set up from the start
	s_heard = s_part = 0;
	s_said = s_beeps = 0;
	s_dirty = true;
	if (s_tlm && !IS_AO7)
		s_pg = P_TRACK;
	if (s_pg == P_TRACK)
		s_page = true;                                 // its name is the title
}

static AppsResult_t key(KEY_Code_t k)
{
	bool sure = s_leaving;

	if (!B)
		return k == KEY_ACT_EXIT ? APPS_EXIT : APPS_STAY;
	s_next = 0;
	s_redraw = true;
	s_leaving = false;
	if (s_ask) {
		ask_key(k);
		return APPS_STAY;
	}
	if (s_keys || k == KEY_EQUALS) {                   // the keys' page: any key closes it, and does no more
		s_keys = !s_keys;
		s_page = true;
		return APPS_STAY;
	}
	if (k == KEY_ACT_EXIT) {
		if (s_pg != P_TRACK) {
			s_pg = P_TRACK;
			s_page = true;
		} else if (!sure && s_clock && is_up(&B->pass[SAT[s_sat].obj], now()))
			s_leaving = true;
		else
			return APPS_EXIT;
	} else if (k == KEY_2) {
		s_pg = (uint8_t)((s_pg + 1u) % (IS_AO7 ? 5u : 4u));
		s_page = true;
		s_scroll = 0;
		if (s_tlm)
			tlm_clear();
	} else if (k == KEY_ACT_UP || k == KEY_ACT_DOWN) {
		if (s_pg == P_MARKS) {
			if (k == KEY_ACT_DOWN && s_scroll + 4 < B->save.marks)
				s_scroll++;
			else if (k == KEY_ACT_UP && s_scroll)
				s_scroll--;
		} else
			other(k == KEY_ACT_UP ? 1 : -1);
	} else if (k == KEY_0 && s_pg == P_MARKS) {
		if (sure) {
			B->save.marks = s_scroll = 0;
			s_dirty = true;
		} else
			s_leaving = true;
	} else if (k == KEY_9 && s_pg == P_PASSES) {       // off the list, with all its signals; one stays
		if (OBJECTS < 2u || (sure && !remove_sat(SAT[s_sat].obj)))
			RADIO_Beep(400, 150);
		else
			s_leaving = !sure;
	} else if (k == KEY_ACT_MENU)
		s_hear = !s_hear;
	else if (k == KEY_STAR)
		mark();
	else if (k == KEY_ACT_VM) {
		s_gain = (uint8_t)((s_gain + 1u) % 4u);
		if (s_usb)
			gain();
		note(NOTE_GAIN);
	} else if (k == KEY_5)
		ask(1);
	else if (k == KEY_8) {
		s_filter = (uint8_t)((s_filter + 1u) % 3u);
		if (s_usb)
			BK4819_WriteRegister(0x43, FILTER[s_filter]);
		note(NOTE_FILTER);
	} else if (k == KEY_0) {                           // the signal's next part; the others: the trim back to nothing
		if (IS_TRANSIT)
			s_part = (uint8_t)((s_part + 1u) % PARTS);
		else
			s_trim[s_sat] = 0;
		note(NOTE_PART);
	} else if (k == KEY_1 || k == KEY_3) {             // the clock, a second
		if (s_clock) {
			B->save.t += k == KEY_3 ? 1u : 0xFFFFFFFFu;
			B->save.node &= (uint8_t)~FROM_TIME;
			s_dirty = true;
			note(NOTE_CLOCK);
		}
	} else if (k == KEY_4 || k == KEY_6)               // 100 Hz, 1 kHz
		s_trim[s_sat] += k == KEY_6 ? 10 : -10;
	else if (k == KEY_7 || k == KEY_9)
		s_trim[s_sat] += k == KEY_9 ? 100 : -100;
	if (k == KEY_4 || k == KEY_6 || k == KEY_7 || k == KEY_9)
		note(NOTE_TRIM);
	return APPS_STAY;
}

static AppsResult_t tick(bool full)
{
	static uint32_t slow;
	const Pass_t *p;
	uint32_t t;
	bool up;

	if (!B) {
		if (full) {
			Clear("MINI SAT", "");
			Print(3, "NOT ENOUGH MEMORY", COLOR_WARN);
			Print(4, "CLOSE OTHER APPS", COLOR_DIM);
		}
		return APPS_STAY;
	}
	p = &B->pass[SAT[s_sat].obj];
	t = now();
	if (gAppsUptimeMs - B->save.up > 3600000u) {       // the app's time turns over after 49 days
		uint32_t s = (gAppsUptimeMs - B->save.up) / 1000u;
		B->save.t += s;
		B->save.up += s * 1000u;
	}
	if (s_page) {
		s_page = false;
		full = true;
	}
	if (s_ask) {
		if (full || s_redraw || gAppsUptimeMs >= s_next) {
			s_next = gAppsUptimeMs + 500u;
			s_redraw = false;
			ask_page(full);
		}
		return APPS_STAY;
	}
	if (s_clock) {
		passes();
		alerts(p, t);
		if (s_pg == P_TRACK)
			path_step(p);
		else if (s_pg == P_PASSES)
			timeline_step(!s_keys && !full);
	}
	up = s_clock && is_up(p, t);
	if (s_tlm) {
		uint32_t dt = gAppsUptimeMs - T.at;
		if (dt >= 10u) {
			T.at = gAppsUptimeMs;
			if (s_usb && (int32_t)(gAppsUptimeMs - T.hold) >= 0)
				tlm_sample(RADIO_ProbeLevel(), (uint16_t)(dt > 500u ? 500u : dt));
			else if (s_usb && T.nf == 5)
				keying(T.down, (uint16_t)dt);
		}
	}
	if (gAppsUptimeMs - slow >= 100u) {
		slow = gAppsUptimeMs;
		if (up) {
			graph(p, t);
			screen_light();
		}
		keep();
	}
	if (full) {
		if (s_keys)
			keys_page(up);
		else
			blank(s_pg == P_TRACK ? SAT[s_sat].name : s_pg == P_PASSES ? "PASSES" : s_pg == P_GRAPH ? "SIGNAL" :
				s_pg == P_MARKS ? "MARKS" : "AO-7 TLM", "=KEYS");
	}
	if (s_tlm && !s_keys && (full || (gAppsUptimeMs >= s_next - 480u && gAppsUptimeMs < s_next)))
		tlm_page(full, up ? (int)(p->set - t) : -1);
	if (gAppsUptimeMs < s_next && !(full && !s_tlm) && !s_redraw)
		return APPS_STAY;
	s_next = gAppsUptimeMs + 500u;
	s_redraw = false;
	if (s_clock && p->ok) {                            // waited for: where it will come up
		uint32_t w = up ? t : p->rise;
		Look_t a = look(&ORB[SAT[s_sat].obj], w);
		float v = look(&ORB[SAT[s_sat].obj], w + 1u).range - a.range;   // km/s, away from us
		s_shift = (int32_t)(-v / 299792.458f * (float)SAT[s_sat].down);
		s_look = a;
		if (!up)
			s_look.el = 0;
	} else {
		s_shift = 0;
		s_look.el = 0;
	}
	listen((uint32_t)((int32_t)SAT[s_sat].down + s_shift + s_trim[s_sat] + PART[s_part].off));
	led_off();
	quiet(s_clock && !up && !s_hear && !(p->ok && (int32_t)(p->rise - t) <= 10));
	s_level = RADIO_ProbeLevel();
	if (s_keys)
		;
	else if (s_pg == P_TRACK)
		track_page(full, p, t, up);
	else if (s_pg == P_PASSES)
		passes_page(full, t);
	else if (s_pg == P_GRAPH)
		graph_page(full, p, t, up);
	else if (s_pg == P_MARKS)
		marks_page();
	return APPS_STAY;
}

USER_APP_RX("MINI SAT", enter, key, tick, leave, "=  KEY HELP\nUP/DN  SATELLITE\n2  NEXT PAGE\n5  SET CLOCK\nMENU  AUDIO ON/OFF\n*  SAVE MARK\n0  NEXT SIGNAL, RESET\n4/6  TUNE 100 HZ\n7/9  TUNE 1 KHZ\n8  FILTER WIDTH\n1/3  CLOCK -/+ 1 S");
