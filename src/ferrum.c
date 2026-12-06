// src/ferrum.c — Ferrum ASCII protocol front end
//
// Implements the Ferrum KM / Software API over the UART
// (https://docs.xferrum.dev/print.html):
//   km.<name>(<args>)\r\n  (or \n / \r), several per line joined by ';'
//   m(x, y)                alias for km.move
// Line framing, syntax and argument validation come from the shared
// ferrum-parser library (src/third_party/ferrum-parser); this file maps
// parsed commands onto act_* and owns the device-side state the spec
// defines: echo, callbacks, locks, scales, catch_xy history, timed button and
// key releases, API tweaks, ferrum.output and the Mouse Proxy commands.
//
// Physical input reaches this file from kmbox.c's merge path through
// ferrum_phys_mouse() / ferrum_phys_keyboard(), before any injection is
// merged: callbacks, catch_xy and Get Button/Key State see the user's true
// input, and locks / scales / forced releases edit it in place.
//
// Hot-path discipline: the per-report hooks early-out on flags (one branch
// each when a feature is off). No printf/sprintf/atoi — keeps newlib bloat
// out of the firmware image.

#include "ferrum.h"
#include "ferrum_parse.h"
#include "actions.h"
#include "humanize.h"
#include "kmbox.h"
#include "usb_serial.h"
#include "mouse_proxy.h"
#include "time_utils.h"
#include <string.h>

extern uint32_t millis(void);

#define BTN_MASK 0x1Fu   // the five buttons the spec defines

// --- transport ---------------------------------------------------------------
static ferrum_tx_fn s_tx;

static inline void emit(const char *s, uint16_t len)
{
	if (s_tx) s_tx((const uint8_t *)s, len);
}

static bool s_emit_ok = true;
// Command results go through here so the last-result rule can drop them.
static inline void reply(const char *s, uint16_t len)
{
	if (s_emit_ok) emit(s, len);
}

// --- line buffer / parser ---------------------------------------------------
static ferrum_line_t   s_line;
static ferrum_parser_t s_ps;

// --- echo (Software API "Command Echoing") -----------------------------------
// Off by default: clients open this UART directly (Legacy-API compatible).
static bool s_echo;

// --- callback enable flags ---------------------------------------------------
static bool s_cb_buttons, s_cb_axes, s_cb_keys, s_cb_ctrl_axes, s_cb_ctrl_buttons;

// --- physical input as last reported by the device ---------------------------
static uint8_t s_phys_btn;            // raw button byte of the last report
static uint8_t s_phys_mod;            // keyboard modifier byte
static uint8_t s_phys_keys[6];        // keyboard keycodes

// --- locks / scales (physical input only) ------------------------------------
static uint8_t  s_btn_lock;           // FERRUM_BTN_* bits locked
static uint8_t  s_axis_lock[3];       // per axis: bit0 '+' locked, bit1 '-' locked
static uint32_t s_scale[3][2];        // millionths, [axis][0 '+', 1 '-']
static uint32_t s_scale_q16[3][2];    // the same in Q16
static int64_t  s_scale_acc[3];       // Q16 sub-pixel remainder per axis
static bool     s_axis_filter;        // any axis lock or non-unit scale

// --- mouse buttons: Set Button State / Click timing -------------------------
enum { PH_IDLE = 0, PH_PRESS, PH_TIMED_PRESS, PH_RELEASE };
static struct { uint8_t phase; uint32_t until; } s_btn[5];
static uint8_t s_btn_press;           // bits held by software
static uint8_t s_btn_frel;            // bits force-released (physical hidden)
static bool    s_btn_timed;           // any timed phase pending

// --- keyboard: timed presses and forced releases -----------------------------
#define KEY_TIMED_MAX 32
static struct { uint8_t key, phase; uint32_t until; } s_keyt[KEY_TIMED_MAX];
static uint8_t s_keyt_n;
static uint8_t s_kfrel_mod;           // modifier bits force-released
static bool    s_kfrel_any;           // any key force-released

// --- catch_xy history: 1 ms buckets covering the last FERRUM_CATCH_MAX_MS ----
#define HIST_N 1024u                  // power of two > FERRUM_CATCH_MAX_MS
typedef struct { int32_t px, py, sx, sy; } hist_t;
static hist_t   s_hist[HIST_N];
static uint32_t s_hist_ms;            // millis() of the newest bucket

// --- API tweaks (RAM only: this board has no settings storage) ---------------
static uint32_t s_move_mult = FERRUM_DEC_ONE; // millionths
static uint32_t s_move_mult_q20;
static int64_t  s_move_acc_x, s_move_acc_y;   // Q20 remainders
static bool     s_rendering = true;   // Mouse Output Humanization
static uint8_t  s_human_level = 0xFF; // km.human level to restore (0xFF: none saved)
static bool     s_no_baseline;        // Allow Input Before First Device Report
static bool     s_no_btn_release;     // No Button Release

// --- ferrum.output ------------------------------------------------------------
#define OUT_FRAMES_MAX 32
static bool     s_output;
static uint8_t  s_out_seq;
static uint8_t  s_out_n;
static uint32_t s_out_ms;
static struct { uint32_t frame; int16_t x, y; int8_t w; uint8_t b; } s_out[OUT_FRAMES_MAX];

// =============================================================================
// Helpers
// =============================================================================

static void emit_bool(bool v)
{
	char b[FERRUM_FMT_MAX];
	reply(b, (uint16_t)ferrum_fmt_bool(b, v));
}

static int32_t clamp(int32_t v, int32_t lo, int32_t hi)
{
	return v < lo ? lo : v > hi ? hi : v;
}

// Uniform random duration in [lo, hi] ms (spec press/release timings).
static uint32_t rand_ms(uint32_t lo, uint32_t hi)
{
	return lo + humanize_random() % (hi - lo + 1u);
}

// Signed Q-format value to an integer, truncating toward zero.
static inline int32_t q_trunc(int64_t a, unsigned q)
{
	return a >= 0 ? (int32_t)(a >> q) : -(int32_t)((-a) >> q);
}

static void hist_advance(uint32_t now)
{
	uint32_t d = now - s_hist_ms;
	if (__builtin_expect(d == 0, 1)) return;
	if (d > HIST_N) d = HIST_N;
	while (d--) {
		s_hist_ms++;
		memset(&s_hist[s_hist_ms & (HIST_N - 1u)], 0, sizeof(hist_t));
	}
	s_hist_ms = now;
}

// Software input may be discarded until the device has sent a report
// ("Allow Input Before First Device Report", off by default).
static bool mouse_input_ok(void)
{
	return s_no_baseline || kmbox_mouse_seen();
}

static bool kb_input_ok(void)
{
	return s_no_baseline || kmbox_keyboard_seen();
}

// =============================================================================
// Mouse buttons (Set Button State / Click / Hardware Override)
// =============================================================================

static void btn_apply(void)
{
	uint8_t press = 0, frel = 0;
	bool timed = false;
	for (uint8_t i = 0; i < 5; i++) {
		uint8_t bit = (uint8_t)(1u << i);
		switch (s_btn[i].phase) {
		case PH_PRESS:       press |= bit; break;
		case PH_TIMED_PRESS: press |= bit; timed = true; break;
		case PH_RELEASE:     frel  |= bit; timed = true; break;
		default: break;
		}
	}
	s_btn_press = press;
	s_btn_frel  = frel;
	s_btn_timed = timed;
	g_buttons = (uint8_t)((g_buttons & ~BTN_MASK) | press);
	// Queue a report so the new state reaches the Output PC even while the
	// mouse is silent (synth path ORs in the filtered physical buttons).
	kmbox_inject_mouse(0, 0, g_buttons, 0);
}

static void btn_release(uint8_t i, uint32_t now)
{
	if (s_no_btn_release) {
		s_btn[i].phase = PH_IDLE;
	} else {
		s_btn[i].phase = PH_RELEASE;
		s_btn[i].until = now + rand_ms(125, 175);
	}
}

static void btn_tick(uint32_t now)
{
	bool changed = false;
	for (uint8_t i = 0; i < 5; i++) {
		if (s_btn[i].phase < PH_TIMED_PRESS || !time_reached(now, s_btn[i].until))
			continue;
		if (s_btn[i].phase == PH_TIMED_PRESS) {
			s_btn[i].phase = PH_RELEASE;
			s_btn[i].until = now + rand_ms(125, 175);
		} else {
			s_btn[i].phase = PH_IDLE;
		}
		changed = true;
	}
	if (changed) btn_apply();
}

// =============================================================================
// Keyboard (Set Key State / Press / Hardware Override)
// =============================================================================

static int keyt_find(uint8_t key)
{
	for (uint8_t i = 0; i < s_keyt_n; i++)
		if (s_keyt[i].key == key) return i;
	return -1;
}

static void keyt_remove(int i)
{
	s_keyt[i] = s_keyt[--s_keyt_n];
}

static void keyt_refresh(void)
{
	uint8_t mod = 0;
	bool any = false;
	for (uint8_t i = 0; i < s_keyt_n; i++) {
		if (s_keyt[i].phase != PH_RELEASE) continue;
		any = true;
		uint8_t k = s_keyt[i].key;
		if (k >= 0xE0 && k <= 0xE7) mod |= (uint8_t)(1u << (k - 0xE0));
	}
	s_kfrel_mod = mod;
	s_kfrel_any = any;
}

static void keyt_set(uint8_t key, uint8_t phase, uint32_t until)
{
	int i = keyt_find(key);
	if (i < 0) {
		if (s_keyt_n >= KEY_TIMED_MAX) {
			// Table full: never leave a key stuck down.
			if (phase == PH_TIMED_PRESS) act_kb_up(key);
			return;
		}
		i = s_keyt_n++;
	}
	s_keyt[i].key = key;
	s_keyt[i].phase = phase;
	s_keyt[i].until = until;
	keyt_refresh();
}

static void key_down(uint8_t key)
{
	int i = keyt_find(key);
	if (i >= 0) { keyt_remove(i); keyt_refresh(); }
	act_kb_down(key);
}

static void key_up(uint8_t key, uint32_t now)
{
	act_kb_up(key);
	int i = keyt_find(key);
	if (s_no_btn_release) {
		if (i >= 0) { keyt_remove(i); keyt_refresh(); }
	} else {
		keyt_set(key, PH_RELEASE, now + rand_ms(125, 175));
	}
}

static void key_press(uint8_t key, uint32_t now)
{
	act_kb_down(key);
	keyt_set(key, PH_TIMED_PRESS, now + rand_ms(75, 125));
}

static void key_tick(uint32_t now)
{
	bool changed = false;
	for (int i = 0; i < s_keyt_n; ) {
		if (!time_reached(now, s_keyt[i].until)) { i++; continue; }
		changed = true;
		if (s_keyt[i].phase == PH_TIMED_PRESS) {
			act_kb_up(s_keyt[i].key);
			s_keyt[i].phase = PH_RELEASE;
			s_keyt[i].until = now + rand_ms(125, 175);
			i++;
		} else {
			keyt_remove(i);
		}
	}
	if (changed) {
		keyt_refresh();
		// Re-send so a physically held key reappears even on a silent keyboard.
		kmbox_inject_keyboard(g_kb_modifier, g_kb_keys);
	}
}

static bool phys_key_down(uint8_t key)
{
	if (key >= 0xE0 && key <= 0xE7) return (s_phys_mod >> (key - 0xE0)) & 1u;
	if (key == 0) return false;
	for (int i = 0; i < 6; i++)
		if (s_phys_keys[i] == key) return true;
	return false;
}

static bool key_force_released(uint8_t key)
{
	int i = keyt_find(key);
	return i >= 0 && s_keyt[i].phase == PH_RELEASE;
}

// =============================================================================
// Locks and scales
// =============================================================================

static void axis_filter_refresh(void)
{
	bool any = false;
	for (int a = 0; a < 3; a++) {
		if (s_axis_lock[a]) any = true;
		if (s_scale_q16[a][0] != 65536u || s_scale_q16[a][1] != 65536u) any = true;
	}
	s_axis_filter = any;
}

// Lock / scale one physical axis value in place. Returns true if it changed.
static bool axis_filter(int axis, int32_t *v)
{
	int32_t val = *v;
	if (val == 0) return false;
	int dir = val > 0 ? 0 : 1;
	if (s_axis_lock[axis] & (1u << dir)) { *v = 0; return true; }  // lock wins
	uint32_t q = s_scale_q16[axis][dir];
	if (q == 65536u) return false;
	int64_t a = s_scale_acc[axis] + (int64_t)val * q;   // sub-pixel accumulation
	int32_t o = q_trunc(a, 16);
	s_scale_acc[axis] = a - (int64_t)o * 65536;
	*v = o;
	return o != val;
}

static void scale_set(int axis, int dir, uint32_t value)
{
	s_scale[axis][dir] = value;
	s_scale_q16[axis][dir] = (uint32_t)(((uint64_t)value << 16) / FERRUM_DEC_ONE);
	axis_filter_refresh();
}

// =============================================================================
// Callbacks
// =============================================================================

// "Keys(k1, k2, ...)\r\n>>> " with keycodes and held modifiers (224..231),
// ascending. ferrum_fmt_keys_cb only takes the 6 keycodes, so it is done here.
static void emit_keys_cb(void)
{
	uint8_t sorted[6];
	ferrum_sort_keys(s_phys_keys, sorted);
	char buf[FERRUM_FMT_MAX];
	uint16_t n = 0;
	memcpy(buf, "Keys(", 5); n = 5;
	bool first = true;
	for (int i = 0; i < 14; i++) {
		uint8_t k;
		if (i < 6) k = sorted[i];
		else k = (s_phys_mod >> (i - 6)) & 1u ? (uint8_t)(0xE0 + i - 6) : 0;
		if (k == 0) continue;
		if (!first) { buf[n++] = ','; buf[n++] = ' '; }
		n = (uint16_t)(n + ferrum_format_int(k, &buf[n]));
		first = false;
	}
	memcpy(&buf[n], ")\r\n" FERRUM_PROMPT, 3 + FERRUM_PROMPT_LEN);
	n = (uint16_t)(n + 3 + FERRUM_PROMPT_LEN);
	emit(buf, n);
}

// =============================================================================
// Dispatch — syntax and argument validation live in ferrum_parse.c
// =============================================================================

static void do_move(int32_t x, int32_t y)
{
	if (s_move_mult != FERRUM_DEC_ONE) {
		// Move Multiplier: fractional remainders carry to the next move.
		s_move_acc_x += (int64_t)x * s_move_mult_q20;
		s_move_acc_y += (int64_t)y * s_move_mult_q20;
		x = q_trunc(s_move_acc_x, 20);
		y = q_trunc(s_move_acc_y, 20);
		s_move_acc_x -= (int64_t)x * (1 << 20);
		s_move_acc_y -= (int64_t)y * (1 << 20);
		if (x == 0 && y == 0) return;
	}
	act_move((int16_t)clamp(x, INT16_MIN, INT16_MAX),
	         (int16_t)clamp(y, INT16_MIN, INT16_MAX));
}

static void do_lock(const ferrum_cmd_t *c)
{
	ferrum_lock_t w = c->u.lock.which;
	if (w <= FERRUM_LOCK_MS2) {
		uint8_t bit = (uint8_t)(1u << (w - FERRUM_LOCK_ML));
		if (c->query) emit_bool(s_btn_lock & bit);
		else if (c->u.lock.state) s_btn_lock |= bit;
		else s_btn_lock &= (uint8_t)~bit;
		return;
	}
	int axis = w - FERRUM_LOCK_MX;
	uint8_t bits = c->u.lock.dir == FERRUM_DIR_POS ? 1u :
	               c->u.lock.dir == FERRUM_DIR_NEG ? 2u : 3u;
	if (c->query) {
		emit_bool(s_axis_lock[axis] & bits);   // undirected: either direction
		return;
	}
	if (c->u.lock.state) s_axis_lock[axis] |= bits;
	else s_axis_lock[axis] &= (uint8_t)~bits;
	axis_filter_refresh();
}

static void do_scale(const ferrum_cmd_t *c)
{
	int axis = c->u.scale.axis;
	ferrum_dir_t dir = c->u.scale.dir;
	char b[FERRUM_FMT_MAX];
	if (c->query) {
		if (dir == FERRUM_DIR_BOTH)
			reply(b, (uint16_t)ferrum_fmt_scale_pair(b, s_scale[axis][0], s_scale[axis][1]));
		else
			reply(b, (uint16_t)ferrum_fmt_decimal(b, s_scale[axis][dir == FERRUM_DIR_POS ? 0 : 1]));
		return;
	}
	if (dir != FERRUM_DIR_NEG) scale_set(axis, 0, c->u.scale.value);
	if (dir != FERRUM_DIR_POS) scale_set(axis, 1, c->u.scale.value);
}

static void do_catch_xy(const ferrum_cmd_t *c)
{
	uint32_t now = millis();
	hist_advance(now);
	int32_t x = 0, y = 0;
	for (uint32_t i = 0; i < c->u.catch_xy.dur_ms; i++) {
		const hist_t *h = &s_hist[(now - i) & (HIST_N - 1u)];
		x += h->px; y += h->py;
		if (c->u.catch_xy.include_sw) { x += h->sx; y += h->sy; }
	}
	char b[FERRUM_FMT_MAX];
	reply(b, (uint16_t)ferrum_fmt_pair(b, x, y));
}

static void do_keys(const ferrum_cmd_t *c, uint32_t now)
{
	if (!kb_input_ok()) return;
	switch (c->kind) {
	case FERRUM_CMD_KB_DOWN:  key_down(c->u.key.key); break;
	case FERRUM_CMD_KB_UP:    key_up(c->u.key.key, now); break;
	case FERRUM_CMD_KB_PRESS: key_press(c->u.key.key, now); break;
	default:
		for (uint8_t i = 0; i < c->u.multi.count; i++) {
			uint8_t key = c->u.multi.keys[i];
			if (c->kind == FERRUM_CMD_KB_MULTIDOWN)    key_down(key);
			else if (c->kind == FERRUM_CMD_KB_MULTIUP) key_up(key, now);
			else                                       key_press(key, now);
		}
		break;
	}
}

static void do_tweak(const ferrum_cmd_t *c)
{
	uint32_t v = c->u.tweak.value;
	char b[FERRUM_FMT_MAX];
	switch (c->u.tweak.which) {
	case FERRUM_TWEAK_MOVE_MULTIPLIER:
		if (c->query) { reply(b, (uint16_t)ferrum_fmt_decimal(b, s_move_mult)); break; }
		s_move_mult = v;
		s_move_mult_q20 = (uint32_t)(((uint64_t)v << 20) / FERRUM_DEC_ONE);
		s_move_acc_x = s_move_acc_y = 0;
		break;
	case FERRUM_TWEAK_MOUSE_RENDERING:
		if (c->query) { emit_bool(s_rendering); break; }
		if (s_rendering == (v != 0)) break;
		s_rendering = v != 0;
		if (!s_rendering) {
			s_human_level = humanize_get_level();
			humanize_set_level(0);
		} else if (s_human_level != 0xFF) {
			humanize_set_level(s_human_level);
		}
		break;
	case FERRUM_TWEAK_NO_BASELINE_FRAME:
		if (c->query) emit_bool(s_no_baseline);
		else s_no_baseline = v != 0;
		break;
	case FERRUM_TWEAK_NO_BUTTON_RELEASE:
		if (c->query) emit_bool(s_no_btn_release);
		else s_no_btn_release = v != 0;
		break;
	}
}

static bool dev_present(ferrum_dev_t dev)
{
	switch (dev) {
	case FERRUM_DEV_MOUSE:    return kmbox_mouse_attached();
	case FERRUM_DEV_KEYBOARD: return kmbox_keyboard_attached();
	default:                  return false;   // no controller support
	}
}

static void do_serial(const ferrum_cmd_t *c)
{
	// No device of that type: no response, nothing changes.
	if (!dev_present(c->u.serial.dev)) return;
	switch (c->u.serial.op) {
	case FERRUM_SERIAL_QUERY: {
		char s[FERRUM_SERIAL_MAX];
		size_t n = usb_serial_get(s, sizeof(s));
		char b[FERRUM_FMT_MAX];
		reply(b, (uint16_t)ferrum_fmt_serial(b, s, n));
		break;
	}
	case FERRUM_SERIAL_SET:
		usb_serial_set(c->u.serial.str, c->u.serial.len);
		break;
	case FERRUM_SERIAL_RESET:
		usb_serial_reset();
		break;
	}
}

static void do_proxy_fetch(void);
static void do_proxy_modify(const ferrum_cmd_t *c);

static void dispatch(const ferrum_cmd_t *c)
{
	uint32_t now = millis();
	char b[FERRUM_FMT_MAX];
	switch (c->kind) {
	case FERRUM_CMD_VERSION:
		reply(b, (uint16_t)ferrum_fmt_version(b));
		break;
	case FERRUM_CMD_FERRUM_VERSION:
		reply(b, (uint16_t)ferrum_fmt_ferrum_version(b));
		break;

	// --- mouse -------------------------------------------------------------
	case FERRUM_CMD_MOVE:
		if (mouse_input_ok() && !mouse_proxy_active()) do_move(c->u.move.x, c->u.move.y);
		break;
	case FERRUM_CMD_BUTTON: {
		if (c->query) { emit_bool(s_phys_btn & c->u.button.mask); break; }  // physical state
		if (!mouse_input_ok() || mouse_proxy_active()) break;
		uint8_t i = (uint8_t)__builtin_ctz(c->u.button.mask);
		if (c->u.button.state) s_btn[i].phase = PH_PRESS;
		else btn_release(i, now);
		btn_apply();
		break;
	}
	case FERRUM_CMD_CLICK: {
		if (!mouse_input_ok() || mouse_proxy_active()) break;
		uint8_t i = c->u.click.button;
		s_btn[i].phase = PH_TIMED_PRESS;   // overrides any press / release in place
		s_btn[i].until = now + rand_ms(75, 125);
		btn_apply();
		break;
	}
	case FERRUM_CMD_WHEEL:
		if (mouse_input_ok() && !mouse_proxy_active())
			kmbox_inject_mouse(0, 0, g_buttons,
			                   (int8_t)clamp(c->u.wheel.amount, INT8_MIN, INT8_MAX));
		break;
	case FERRUM_CMD_LOCK:     do_lock(c); break;
	case FERRUM_CMD_SCALE:    do_scale(c); break;
	case FERRUM_CMD_CATCH_XY: do_catch_xy(c); break;

	// --- keyboard ----------------------------------------------------------
	case FERRUM_CMD_KB_DOWN:
	case FERRUM_CMD_KB_UP:
	case FERRUM_CMD_KB_PRESS:
	case FERRUM_CMD_KB_MULTIDOWN:
	case FERRUM_CMD_KB_MULTIUP:
	case FERRUM_CMD_KB_MULTIPRESS:
		do_keys(c, now);
		break;
	case FERRUM_CMD_KB_ISDOWN:
		emit_bool(c->u.key.valid && phys_key_down(c->u.key.key));
		break;
	case FERRUM_CMD_KB_MASK:
		if (c->query) emit_bool(act_kb_mask_get(c->u.mask.key) != 0);
		else          act_kb_mask(c->u.mask.key, c->u.mask.state);
		break;
	case FERRUM_CMD_INIT:
		// Spec "Clear Locks": clears every keyboard mask, nothing else.
		act_kb_mask_clear();
		break;

	// --- callbacks / echo --------------------------------------------------
	case FERRUM_CMD_CB_BUTTONS:
		if (c->query) emit_bool(s_cb_buttons); else s_cb_buttons = c->u.cb.enable;
		break;
	case FERRUM_CMD_CB_AXES:
		if (c->query) emit_bool(s_cb_axes); else s_cb_axes = c->u.cb.enable;
		break;
	case FERRUM_CMD_CB_KEYS:
		if (c->query) emit_bool(s_cb_keys); else s_cb_keys = c->u.cb.enable;
		break;
	case FERRUM_CMD_CB_CTRL_AXES:
		if (c->query) emit_bool(s_cb_ctrl_axes); else s_cb_ctrl_axes = c->u.cb.enable;
		break;
	case FERRUM_CMD_CB_CTRL_BUTTONS:
		if (c->query) emit_bool(s_cb_ctrl_buttons); else s_cb_ctrl_buttons = c->u.cb.enable;
		break;
	case FERRUM_CMD_ECHO:
		if (c->query) emit_bool(s_echo); else s_echo = c->u.cb.enable;
		break;

	// --- devices -----------------------------------------------------------
	case FERRUM_CMD_HAS_DEVICE:
		emit_bool(dev_present(c->u.has.dev));
		break;
	case FERRUM_CMD_DEVICE_ID: {
		// Spec defaults when no mouse is connected: VID 046d, PID c53f.
		uint16_t vid = 0x046d, pid = 0xc53f;
		if (kmbox_mouse_attached()) kmbox_device_ids(&vid, &pid);
		reply(b, (uint16_t)ferrum_fmt_device_id(b, c->u.device_id.pid,
		                                       c->u.device_id.pid ? pid : vid));
		break;
	}
	case FERRUM_CMD_CONTROLLER:
		// No gamepad support on this firmware: the state reads as idle and
		// overrides are discarded, as for any command sent to a device type
		// that isn't connected.
		if (c->query) {
			static const int32_t axes[FERRUM_CAXIS__COUNT];
			reply(b, (uint16_t)ferrum_fmt_controller(b, 0, axes));
		}
		break;

	// --- ferrum.* ----------------------------------------------------------
	case FERRUM_CMD_OUTPUT:
		if (c->query) { emit_bool(s_output); break; }
		s_output = c->u.cb.enable;
		s_out_n = 0;
		break;
	case FERRUM_CMD_TWEAK:           do_tweak(c); break;
	case FERRUM_CMD_SETTINGS_LOCKED: emit_bool(false); break;   // never locked here
	case FERRUM_CMD_SERIAL:          do_serial(c); break;

	// --- Mouse Proxy -------------------------------------------------------
	case FERRUM_CMD_PROXY_START:
		if (mouse_input_ok()) mouse_proxy_start(c->u.proxy_start.window);
		break;
	case FERRUM_CMD_PROXY_FETCH:  do_proxy_fetch(); break;
	case FERRUM_CMD_PROXY_MODIFY: do_proxy_modify(c); break;
	case FERRUM_CMD_PROXY_STOP:   mouse_proxy_stop(); break;

	// --- Hurra / legacy extensions ----------------------------------------
	case FERRUM_CMD_BAUD:  kmbox_set_baud(c->u.baud.baud); break;
	case FERRUM_CMD_HUMAN:
		if (s_rendering) humanize_set_level(c->u.human.level);
		else s_human_level = c->u.human.level;   // applied when rendering returns
		break;
	default:
		break;
	}
}

// =============================================================================
// Mouse Proxy commands
// =============================================================================

static void fetch_frame(void *ctx, bool first, int16_t x, int16_t y, int8_t w, uint8_t btn)
{
	(void)ctx;
	char b[FERRUM_FMT_MAX];
	reply(b, (uint16_t)ferrum_fmt_fetch_frame(b, first, x, y, w, btn));
}

static void do_proxy_fetch(void)
{
	char b[FERRUM_FMT_MAX];
	reply(b, (uint16_t)ferrum_fmt_fetch_begin(b));
	if (mouse_proxy_active())
		mouse_proxy_fetch(fetch_frame, NULL);
	reply(b, (uint16_t)ferrum_fmt_fetch_end(b));
}

static void do_proxy_modify(const ferrum_cmd_t *c)
{
	if (!mouse_proxy_active()) return;
	// The list must match the last fetch exactly in length; otherwise it is
	// ignored and the fetched frames stay waiting for a correct modify.
	if (!mouse_proxy_modify_begin(c->u.proxy_modify.count)) return;
	ferrum_frame_iter_t it;
	ferrum_frame_t f;
	ferrum_frames_begin(&it, c);
	uint16_t i = 0;
	while (ferrum_frames_next(&it, &f))
		mouse_proxy_modify_frame(i++, f.x, f.y, f.scroll, f.buttons);
	mouse_proxy_modify_end();
}

// =============================================================================
// Public API
// =============================================================================

void ferrum_init(void)
{
	ferrum_line_reset(&s_line);
	s_echo = false;
	s_emit_ok = true;
	s_cb_buttons = s_cb_axes = s_cb_keys = s_cb_ctrl_axes = s_cb_ctrl_buttons = false;
	s_phys_btn = 0; s_phys_mod = 0;
	memset(s_phys_keys, 0, sizeof(s_phys_keys));
	s_btn_lock = 0;
	memset(s_axis_lock, 0, sizeof(s_axis_lock));
	memset(s_scale_acc, 0, sizeof(s_scale_acc));
	for (int a = 0; a < 3; a++) { scale_set(a, 0, FERRUM_DEC_ONE); scale_set(a, 1, FERRUM_DEC_ONE); }
	memset(s_btn, 0, sizeof(s_btn));
	s_btn_press = s_btn_frel = 0; s_btn_timed = false;
	s_keyt_n = 0; keyt_refresh();
	memset(s_hist, 0, sizeof(s_hist));
	s_hist_ms = millis();
	s_move_mult = FERRUM_DEC_ONE; s_move_mult_q20 = 1u << 20;
	s_move_acc_x = s_move_acc_y = 0;
	s_rendering = true; s_human_level = 0xFF;
	s_no_baseline = false; s_no_btn_release = false;
	s_output = false; s_out_seq = 0; s_out_n = 0;
	mouse_proxy_stop();
}

void ferrum_reset(void)
{
	ferrum_line_reset(&s_line);
}

void ferrum_set_tx(ferrum_tx_fn tx)
{
	s_tx = tx;
}

static void output_flush(uint32_t now);

void ferrum_tick(void)
{
	// Poll-loop entry point: timed button / key phases and ferrum.output.
	// Each feature early-outs on a flag when idle.
	if (__builtin_expect(!s_btn_timed && !s_keyt_n && !s_out_n, 1)) return;
	uint32_t now = millis();
	if (s_btn_timed) btn_tick(now);
	if (s_keyt_n) key_tick(now);
	if (s_out_n && now != s_out_ms) output_flush(now);
}

// Run one complete line. Spec "Command Syntax": JUNK lines are discarded with
// no output; otherwise the line is echoed once (when echo is on), every
// command runs in order, only the result of the LAST command that produces a
// result is sent, then the prompt.
static void run_line(const char *line, uint16_t len)
{
	if (ferrum_parse_begin(&s_ps, line, len) != FERRUM_PARSE_OK) return;

	// Pre-scan: which command's result survives, and what echo state the
	// line ends in (km.echo takes effect immediately, so "km.echo(0)" is not
	// echoed and gets no prompt).
	ferrum_cmd_t cmd;
	ferrum_parse_status_t st;
	uint8_t idx = 0, last = 0xFF;
	bool echo = s_echo;
	while (ferrum_parse_next(&s_ps, &cmd, &st)) {
		if (st == FERRUM_PARSE_OK) {
			if (ferrum_cmd_has_result(&cmd)) last = idx;
			if (cmd.kind == FERRUM_CMD_ECHO && !cmd.query) echo = cmd.u.cb.enable;
		}
		idx++;
	}
	ferrum_parse_rewind(&s_ps);

	if (echo) { emit(line, len); emit("\r\n", 2); }
	idx = 0;
	while (ferrum_parse_next(&s_ps, &cmd, &st)) {
		s_emit_ok = (idx == last);
		if (st == FERRUM_PARSE_OK) dispatch(&cmd);
		idx++;
	}
	s_emit_ok = true;
	if (s_echo) emit(FERRUM_PROMPT, FERRUM_PROMPT_LEN);
}

void ferrum_feed_byte(uint8_t b)
{
	// Line framing, including the idle-gap reset that drops a partial line
	// left by a wrong-baud burst (FERRUM_IDLE_GAP_MS), lives in ferrum_parse.
	const char *line;
	uint16_t len;
	if (ferrum_line_feed(&s_line, b, millis(), &line, &len)) run_line(line, len);
}

// =============================================================================
// Physical input hooks (HID merge path, before injection is merged)
// =============================================================================

bool ferrum_phys_mouse(uint8_t *btn, int32_t *x, int32_t *y, int32_t *w,
                       bool xy_here, bool wheel_here)
{
	if (xy_here && (*x | *y)) {
		uint32_t now = millis();
		hist_advance(now);
		hist_t *h = &s_hist[now & (HIST_N - 1u)];
		h->px += *x; h->py += *y;
	}
	// Axis callback: physical input, before locks and scales, only when an
	// axis actually carries input.
	if (__builtin_expect(s_cb_axes, 0) && (*x | *y | *w)) {
		char buf[FERRUM_FMT_MAX];
		emit(buf, (uint16_t)ferrum_fmt_axes_cb(buf, *x, *y, *w));
	}
	bool changed = false;
	if (xy_here) {
		uint8_t nb = *btn & BTN_MASK, ob = s_phys_btn & BTN_MASK;
		if (__builtin_expect(nb != ob, 0)) {
			// Hardware Override: physically releasing a button the software
			// holds hands it back to the user.
			uint8_t take = (uint8_t)(ob & ~nb & s_btn_press);
			if (take) {
				for (uint8_t i = 0; i < 5; i++)
					if (take & (1u << i)) s_btn[i].phase = PH_IDLE;
				btn_apply();
			}
			if (s_cb_buttons) {
				char buf[FERRUM_FMT_MAX];
				emit(buf, (uint16_t)ferrum_fmt_buttons_cb(buf, nb));
			}
		}
		s_phys_btn = *btn;
		uint8_t kill = s_btn_lock | s_btn_frel;
		if (__builtin_expect(*btn & kill, 0)) { *btn &= (uint8_t)~kill; changed = true; }
		if (__builtin_expect(s_axis_filter, 0)) {
			changed |= axis_filter(0, x);
			changed |= axis_filter(1, y);
		}
	}
	if (wheel_here && __builtin_expect(s_axis_filter, 0))
		changed |= axis_filter(2, w);
	return changed;
}

uint8_t ferrum_synth_buttons(uint8_t injected)
{
	// A frame built without a device report still carries the buttons the
	// user is physically holding, minus locked / force-released ones.
	return (uint8_t)(injected | (s_phys_btn & BTN_MASK & ~(s_btn_lock | s_btn_frel)));
}

void ferrum_phys_keyboard(uint8_t *mod, uint8_t keys[6])
{
	if (__builtin_expect(*mod != s_phys_mod || memcmp(keys, s_phys_keys, 6) != 0, 0)) {
		// Hardware Override: physically releasing a key the software holds
		// hands it back to the user.
		uint8_t rel_mod = (uint8_t)(s_phys_mod & ~*mod);
		for (int i = 0; i < 8; i++) {
			uint8_t k = (uint8_t)(0xE0 + i);
			if ((rel_mod >> i) & 1u && act_kb_isdown(k) && !key_force_released(k)) act_kb_up(k);
		}
		for (int i = 0; i < 6; i++) {
			uint8_t k = s_phys_keys[i];
			if (!k) continue;
			bool still = false;
			for (int j = 0; j < 6; j++) if (keys[j] == k) still = true;
			if (!still && act_kb_isdown(k)) {
				int t = keyt_find(k);
				if (t >= 0) { keyt_remove(t); keyt_refresh(); }
				act_kb_up(k);
			}
		}
		s_phys_mod = *mod;
		memcpy(s_phys_keys, keys, 6);
		if (s_cb_keys) emit_keys_cb();
	}
	// Forced releases and modifier masks (keycode masks are applied by kmbox).
	uint8_t kill = s_kfrel_mod;
	if (act_phys_kb_mask_active())
		for (int i = 0; i < 8; i++)
			if (act_phys_key_masked((uint8_t)(0xE0 + i))) kill |= (uint8_t)(1u << i);
	*mod &= (uint8_t)~kill;
	if (s_kfrel_any)
		for (int i = 0; i < 6; i++)
			if (keys[i] && key_force_released(keys[i])) keys[i] = 0;
}

void ferrum_synth_keyboard(uint8_t *mod, uint8_t keys[6])
{
	// Physically held keys stay in frames built without a device report.
	uint8_t pm = s_phys_mod, pk[6];
	memcpy(pk, s_phys_keys, 6);
	uint8_t kill = s_kfrel_mod;
	if (act_phys_kb_mask_active())
		for (int i = 0; i < 8; i++)
			if (act_phys_key_masked((uint8_t)(0xE0 + i))) kill |= (uint8_t)(1u << i);
	*mod |= (uint8_t)(pm & ~kill);
	for (int i = 0; i < 6; i++) {
		uint8_t k = pk[i];
		if (!k || key_force_released(k) || act_phys_key_masked(k)) continue;
		bool have = false;
		int free_slot = -1;
		for (int j = 0; j < 6; j++) {
			if (keys[j] == k) have = true;
			if (!keys[j] && free_slot < 0) free_slot = j;
		}
		if (!have && free_slot >= 0) keys[free_slot] = k;
	}
}

// Software (injected) movement actually sent, for catch_xy(…, true).
void ferrum_notify_sw_motion(int16_t dx, int16_t dy)
{
	if (!(dx | dy)) return;
	uint32_t now = millis();
	hist_advance(now);
	hist_t *h = &s_hist[now & (HIST_N - 1u)];
	h->sx += dx; h->sy += dy;
}

// =============================================================================
// ferrum.output: frames sent to the Output PC, batched once per millisecond
// =============================================================================

bool ferrum_output_enabled(void)
{
	return s_output;
}

void ferrum_notify_output(uint32_t frame, int32_t x, int32_t y, int32_t w, uint8_t btn)
{
	if (__builtin_expect(!s_output, 1)) return;
	if (s_out_n == OUT_FRAMES_MAX) {
		// Host is not keeping up: drop the batch; the skipped sequence
		// number tells the client a line was lost.
		s_out_n = 0;
		s_out_seq++;
	}
	if (s_out_n == 0) s_out_ms = millis();
	s_out[s_out_n].frame = frame;
	s_out[s_out_n].x = (int16_t)clamp(x, INT16_MIN, INT16_MAX);
	s_out[s_out_n].y = (int16_t)clamp(y, INT16_MIN, INT16_MAX);
	s_out[s_out_n].w = (int8_t)clamp(w, INT8_MIN, INT8_MAX);
	s_out[s_out_n].b = btn & BTN_MASK;
	s_out_n++;
}

static void output_flush(uint32_t now)
{
	// Worst case: prefix + 32 x "(4294967295, -32768, -32768, -128, 31), " + tail.
	static char line[24 + OUT_FRAMES_MAX * 44 + 8];
	uint16_t n = (uint16_t)ferrum_fmt_output_begin(line, s_out_seq);
	for (uint8_t i = 0; i < s_out_n; i++)
		n = (uint16_t)(n + ferrum_fmt_output_frame(&line[n], i == 0, s_out[i].frame,
		                                           s_out[i].x, s_out[i].y,
		                                           s_out[i].w, s_out[i].b));
	n = (uint16_t)(n + ferrum_fmt_output_end(&line[n]));
	// Whole lines only: if the TX ring can't take it, drop it (the sequence
	// number still advances, which is how the client detects the loss).
	if (kmbox_tx_room() >= n) emit(line, n);
	s_out_seq++;
	s_out_n = 0;
	s_out_ms = now;
}
