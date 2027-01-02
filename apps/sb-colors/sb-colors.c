/* SB COLORS: color palettes for the whole radio, made from the colors of SB HOME's heat map.
 * For Open-UV5R-Mini (https://github.com/MegaTheLEGEND/Open-UV5R-Mini), 1.0.25 and newer.
 *
 * It uses the system's own theme (SYS_FEATURE_THEME, ui/theme.h): ten colors, kept by the system, so they stay when this app
 * is closed or deleted. The main screen, the menus and apps that follow the theme, such as SB HOME, change; other apps keep the
 * colors they were made with.
 *
 * Keys: UP/DN looks at a palette, MENU uses it, EXIT leaves. YOUR OLD COLORS are the ones from before this app was first opened. */
#include "app/userapp.h"

#define APP_VERSION "0.1"
#define KEY_OLD 0x31434253u              /* "SBC1" */

enum { P_GREEN, P_EMBER, P_FURNACE, P_STOCK, P_OLD, PALETTES };
static const char *const NAMES[PALETTES] = { "EMBER + GREEN", "EMBER", "FURNACE", "STANDARD", "YOUR OLD COLORS" };
/* background, bar, text, dim text, unlit, accent, tags, receive, transmit, warning */
static const uint16_t COLORS[P_OLD][THEME_COUNT] = {
	{ RGB565(0, 0, 0), RGB565(36, 14, 60), RGB565(255, 250, 225), RGB565(184, 146, 186), RGB565(64, 30, 84), RGB565(150, 48, 190), RGB565(214, 184, 255), RGB565(0, 220, 80), RGB565(255, 40, 56), RGB565(255, 190, 40) },
	{ RGB565(0, 0, 0), RGB565(36, 14, 60), RGB565(255, 250, 225), RGB565(184, 146, 186), RGB565(64, 30, 84), RGB565(150, 48, 190), RGB565(214, 184, 255), RGB565(255, 176, 24), RGB565(255, 40, 56), RGB565(255, 236, 130) },
	{ RGB565(8, 2, 14), RGB565(44, 16, 40), RGB565(255, 250, 225), RGB565(200, 150, 120), RGB565(72, 32, 44), RGB565(214, 84, 24), RGB565(226, 192, 255), RGB565(255, 224, 96), RGB565(236, 40, 170), RGB565(255, 170, 60) },
	{ THEME_DEFAULT_BG, THEME_DEFAULT_BAR, THEME_DEFAULT_TEXT, THEME_DEFAULT_DIM, THEME_DEFAULT_FAINT,
	  THEME_DEFAULT_ACCENT, THEME_DEFAULT_INFO, THEME_DEFAULT_RX, THEME_DEFAULT_TX, THEME_DEFAULT_WARN },
};

static const ThemeFeature_t *s_theme;
static uint16_t s_old[THEME_COUNT];
static uint8_t  s_at;
static bool     s_draw;
static const char *s_note;

static const uint16_t *colors(unsigned p) { return p == P_OLD ? s_old : COLORS[p]; }

static bool in_use(unsigned p)
{
	for (unsigned i = 0; i < THEME_COUNT; i++)
		if (s_theme->get(i) != colors(p)[i])
			return false;
	return true;
}

static void enter(void)
{
	const StorageFeature_t *f = (const StorageFeature_t *)SYS_Feature(SYS_FEATURE_STORE, 1);

	s_theme = (const ThemeFeature_t *)SYS_Feature(SYS_FEATURE_THEME, 1);
	s_at = 0;
	s_note = 0;
	s_draw = true;
	if (!s_theme)
		return;
	if (!f || f->load(KEY_OLD, s_old, sizeof s_old) != sizeof s_old) {
		for (unsigned i = 0; i < THEME_COUNT; i++)
			s_old[i] = s_theme->get(i);
		if (f)
			f->save(KEY_OLD, s_old, sizeof s_old);
	}
	for (unsigned p = 0; p < PALETTES; p++)
		if (in_use(p)) {
			s_at = (uint8_t)p;
			break;
		}
}

static AppsResult_t key(KEY_Code_t k)
{
	if (k == KEY_ACT_EXIT)
		return APPS_EXIT;
	if (!s_theme)
		return APPS_STAY;
	if (k == KEY_ACT_UP || k == KEY_ACT_DOWN) {
		s_at = (uint8_t)((s_at + (k == KEY_ACT_DOWN ? 1 : PALETTES - 1)) % PALETTES);
		s_note = 0;
	} else if (k == KEY_ACT_MENU)
		s_note = s_theme->set(colors(s_at), THEME_COUNT) ? 0 : "NOT SET, TRY AGAIN";
	else
		return APPS_STAY;
	s_draw = true;
	return APPS_STAY;
}

static void text(const char *t, int x, int y, uint16_t fg, uint16_t bg) { UI_PrintString(t, (uint8_t)x, (uint8_t)y, fg, bg, 1); }

/* the whole screen in the palette that is looked at */
static AppsResult_t tick(bool full)
{
	const uint16_t *c;

	if (!full && !s_draw)
		return APPS_STAY;
	s_draw = false;
	if (!s_theme) {
		Clear("SB COLORS", "");
		Print(2, "NEEDS SYSTEM 1.0.25", COLOR_TEXT);
		return APPS_STAY;
	}
	c = colors(s_at);
	ST7735S_FillRect(0, 11, 128, 117, c[THEME_BG]);
	ST7735S_FillRect(0, 0, 128, 11, c[THEME_BAR]);
	UI_TitleBar("SB COLORS", "");
	for (unsigned p = 0; p < PALETTES; p++) {
		uint16_t bg = p == s_at ? c[THEME_ACCENT] : c[THEME_BG];
		int y = 14 + 11 * (int)p;

		ST7735S_FillRect(0, (uint8_t)y, 128, 11, bg);
		text(NAMES[p], 2, y + 2, c[THEME_TEXT], bg);
		if (in_use(p))
			text("ON", 114, y + 2, p == s_at ? c[THEME_TEXT] : c[THEME_DIM], bg);
	}
	for (unsigned i = 0; i < THEME_COUNT; i++)
		ST7735S_FillRect((uint8_t)(4 + 12 * i), 74, 11, 9, c[i]);
	text("NO SIGNAL", 4, 88, c[THEME_DIM], c[THEME_BG]);
	text("RECEIVING", 68, 88, c[THEME_RX], c[THEME_BG]);
	text("FM W H", 4, 99, c[THEME_INFO], c[THEME_BG]);
	text("SENDING", 68, 99, c[THEME_TX], c[THEME_BG]);
	ST7735S_FillRect(0, 111, 128, 1, c[THEME_FAINT]);
	text(s_note ? s_note : in_use(s_at) ? "IN USE       EXIT" : "MENU USE IT  EXIT", 4, 117, c[THEME_WARN], c[THEME_BG]);
	return APPS_STAY;
}

static void leave(void) {}

USER_APP("SB COLORS", enter, key, tick, leave, "UP/DN   LOOK AT ONE\nMENU    USE IT\nEXIT    LEAVE\nTHE COLORS STAY WHEN\nTHIS APP IS DELETED");
