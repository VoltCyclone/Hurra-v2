// Host test for the Ferrum front end (src/ferrum.c) against the Ferrum spec
// (https://docs.xferrum.dev/print.html). Builds ferrum.c with actions.c,
// humanize.c and the shared ferrum-parser, with the kmbox / USB layer mocked,
// and checks the exact bytes written to the serial port.

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "actions.h"
#include "humanize.h"

static int failures;
#define CHECK(cond) do { if (!(cond)) { \
	printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)

// ── mocked environment ──────────────────────────────────────────────────────
static uint32_t now_ms;
uint32_t millis(void) { return now_ms; }

static int16_t inj_dx, inj_dy; static uint8_t inj_buttons; static int8_t inj_wheel;
static int inj_mouse_calls;
void kmbox_inject_mouse(int16_t x, int16_t y, uint8_t b, int8_t w) {
	inj_dx += x; inj_dy += y; inj_buttons = b; inj_wheel += w; inj_mouse_calls++;
}
static uint8_t inj_mod, inj_keys[6];
void kmbox_inject_keyboard(uint8_t m, const uint8_t k[6]) { inj_mod = m; memcpy(inj_keys, k, 6); }
void kmbox_schedule_kb_release(uint8_t k, uint32_t d) { (void)k; (void)d; }
static uint32_t baud_set;
void kmbox_set_baud(uint32_t b) { baud_set = b; }

static char out[32768];
static size_t out_len;
static void capture(const uint8_t *b, uint16_t n) {
	if (out_len + n < sizeof(out)) { memcpy(out + out_len, b, n); out_len += n; }
	out[out_len] = 0;
}

#include "../src/ferrum.c"

// ── helpers ─────────────────────────────────────────────────────────────────
static void clear_out(void) { out_len = 0; out[0] = 0; }
static void send(const char *s) { while (*s) ferrum_feed_byte((uint8_t)*s++); }
// Send a line and compare the complete output with want.
static void expect(const char *line, const char *want) {
	clear_out();
	send(line);
	if (strcmp(out, want) != 0) {
		printf("FAIL: %s", line);
		printf("  want: \"");
		for (const char *p = want; *p; p++) printf(*p == '\r' ? "\\r" : *p == '\n' ? "\\n" : "%c", *p);
		printf("\"\n  got:  \"");
		for (size_t i = 0; i < out_len; i++) {
			char c = out[i];
			if (c == '\r') printf("\\r"); else if (c == '\n') printf("\\n");
			else if ((unsigned char)c < 32) printf("\\x%02x", (unsigned char)c);
			else printf("%c", c);
		}
		printf("\"\n");
		failures++;
	}
}

static void reset_all(void) {
	now_ms = 1000;
	act_init();
	ferrum_init();
	ferrum_set_tx(capture);
	inj_dx = inj_dy = 0; inj_buttons = 0; inj_wheel = 0; inj_mouse_calls = 0;
	clear_out();
}

// ── echo, multi-command lines, invalid lines ───────────────────────────────
static void test_echo_and_lines(void) {
	reset_all();
	// Default: echo off (direct UART, Legacy-API compatible).
	expect("km.version()\r\n", "kmbox: Ferrum\r\n");
	expect("km.echo()\n", "0\r\n");
	expect("km.left(1)\r\n", "");
	// Enabling echo: the line that enables it is echoed (state takes effect immediately).
	expect("km.echo(1)\r\n", "km.echo(1)\r\n>>> ");
	expect("km.echo()\n", "km.echo()\r\n1\r\n>>> ");
	expect("km.version()\n", "km.version()\r\nkmbox: Ferrum\r\n>>> ");
	expect("km.left(1)\r", "km.left(1)\r\n>>> ");
	// Spaces and quotes are ignored, but the raw line is echoed as sent.
	expect("km . echo ( )\n", "km . echo ( )\r\n1\r\n>>> ");
	// Multi-command line: echoed once, only the last result is sent.
	expect("km.version(); km.echo()\n", "km.version(); km.echo()\r\n1\r\n>>> ");
	expect("km.echo(); km.move(1, 2)\n", "km.echo(); km.move(1, 2)\r\n1\r\n>>> ");
	// JUNK: missing parens, unbalanced, trailing text, one bad segment.
	expect("km.left\n", "");
	expect("km.left((\n", "");
	expect("km.left() x\n", "");
	expect("km.version(); km.left\n", "");
	// Unsupported km.* command: echoed, no effect.
	expect("km.nosuch(1)\n", "km.nosuch(1)\r\n>>> ");
	// Bad arguments: echoed, no effect.
	expect("km.left(2)\n", "km.left(2)\r\n>>> ");
	expect("device.VID(1)\n", "device.VID(1)\r\n>>> ");
	// km.echo(0) takes effect immediately: its own line is not echoed.
	expect("km.echo(0)\n", "");
	expect("km.echo()\n", "0\r\n");
	expect("km.nosuch(1)\n", "");
	expect("km.left\n", "");
	expect("km.version(); km.echo()\n", "0\r\n");
	// "km.echo(0); km.version()" with echo on: nothing echoed, only the result.
	expect("km.echo(1)\n", "km.echo(1)\r\n>>> ");
	expect("km.echo(0); km.version()\n", "kmbox: Ferrum\r\n");
}

int main(void) {
	humanize_init(1000);
	test_echo_and_lines();
	if (failures) { printf("ferrum_test: %d FAILED\n", failures); return 1; }
	printf("ferrum_test: all passed\n");
	return 0;
}
