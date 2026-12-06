// src/ferrum.h — Ferrum ASCII protocol parser
//
// Wire format: km.<name>(<args>)\r\n   (or just \n; alias m(x,y) for km.move),
// several commands per line joined by ';'. Read commands reply value\r\n.
// Echo (km.echo) is off by default; callbacks always end in "\r\n>>> ".
#pragma once
#include <stdint.h>
#include <stdbool.h>

void ferrum_init(void);

// Feed one received byte from UART.  Internal line buffer accumulates
// until \r or \n, then parses and dispatches.  Replies (for read
// commands) and callback events are sent via the transport callback.
void ferrum_feed_byte(uint8_t b);

// Reset parser state — call after a UART error to discard a partial line.
void ferrum_reset(void);

// Poll-loop tick — call from kmbox_poll() at any rate. Drives timed button /
// key releases and the once-per-millisecond ferrum.output batch.
void ferrum_tick(void);

// Transport hook — ferrum.c calls this to send a reply or callback line.
// kmbox.c implements it and points it at uart_tx_frame.
typedef void (*ferrum_tx_fn)(const uint8_t *data, uint16_t len);
void ferrum_set_tx(ferrum_tx_fn tx);

// HID merge-path hooks (kmbox.c, via proto.h).
// Physical mouse input, before injection is merged. Fields not in this report
// are 0 (xy_here / wheel_here say which are). Runs callbacks and catch_xy
// history on the raw values, then applies locks, scales and forced releases
// in place. Returns true if any value changed (caller writes them back).
bool ferrum_phys_mouse(uint8_t *btn, int32_t *x, int32_t *y, int32_t *w,
                       bool xy_here, bool wheel_here);
// Button byte for a frame built without a device report.
uint8_t ferrum_synth_buttons(uint8_t injected);
// Physical keyboard report (modifier byte + 6 keycodes), edited in place.
void ferrum_phys_keyboard(uint8_t *mod, uint8_t keys[6]);
// Add physically held keys to a keyboard frame built without a device report.
void ferrum_synth_keyboard(uint8_t *mod, uint8_t keys[6]);
// Injected movement actually sent this frame (catch_xy include_sw).
void ferrum_notify_sw_motion(int16_t dx, int16_t dy);
// ferrum.output is on (gate for decoding sent frames).
bool ferrum_output_enabled(void);
// A mouse frame was handed to the Output PC (ferrum.output).
void ferrum_notify_output(uint32_t frame, int32_t x, int32_t y, int32_t w, uint8_t btn);
