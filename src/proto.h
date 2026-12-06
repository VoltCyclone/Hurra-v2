// src/proto.h — compile-time protocol selector.
//
// One of PROTOCOL_HURRA or PROTOCOL_FERRUM must be defined (via the
// Makefile's PROTOCOL variable). This header aliases proto_* to the
// selected parser's symbols so kmbox.c can call into the protocol
// without #ifdefs at every call site.
#pragma once
#include <stdint.h>
#include <stdbool.h>

#if defined(PROTOCOL_HURRA)
  #include "hurra.h"
  #define proto_init           hurra_init
  #define proto_feed_byte      hurra_feed_byte
  static inline void proto_feed(const uint8_t *b, uint16_t n) { hurra_feed(b, n); }
  #define proto_reset          hurra_reset
  #define proto_tick           hurra_tick
  #define proto_set_tx         hurra_set_tx
  typedef hurra_tx_fn proto_tx_fn;
  #define proto_notify_buttons hurra_notify_buttons
  #define proto_notify_axes    hurra_notify_axes
  #define proto_notify_keys    hurra_notify_keys
  #define proto_phys_enabled      hurra_phys_enabled
  #define proto_notify_phys_buttons hurra_notify_phys_buttons
  #define proto_notify_phys_axes    hurra_notify_phys_axes
  #define proto_notify_phys_keys    hurra_notify_phys_keys
  // Ferrum-only physical-input filters / output hooks: no-ops for Hurra, so
  // the compiler drops the calls.
  static inline bool proto_phys_mouse(uint8_t *b, int32_t *x, int32_t *y, int32_t *w,
                                      bool xy, bool wh)
  { (void)b; (void)x; (void)y; (void)w; (void)xy; (void)wh; return false; }
  static inline uint8_t proto_synth_buttons(uint8_t inj) { return inj; }
  static inline void proto_phys_keyboard(uint8_t *m, uint8_t *k) { (void)m; (void)k; }
  static inline void proto_synth_keyboard(uint8_t *m, uint8_t *k) { (void)m; (void)k; }
  static inline void proto_notify_sw_motion(int16_t dx, int16_t dy) { (void)dx; (void)dy; }
  static inline bool proto_output_enabled(void) { return false; }
  static inline void proto_notify_output(uint32_t f, int32_t x, int32_t y, int32_t w, uint8_t b)
  { (void)f; (void)x; (void)y; (void)w; (void)b; }
  static inline bool proto_proxy_active(void) { return false; }
  static inline void proto_proxy_record(int32_t x, int32_t y, int32_t w, uint8_t b, bool hb)
  { (void)x; (void)y; (void)w; (void)b; (void)hb; }
  static inline bool proto_proxy_take(int32_t *x, int32_t *y, int32_t *w, uint8_t *b)
  { (void)x; (void)y; (void)w; (void)b; return false; }
  #define PROTO_NAME "Hurra"
#elif defined(PROTOCOL_FERRUM)
  #include "ferrum.h"
  #define proto_init           ferrum_init
  #define proto_feed_byte      ferrum_feed_byte
  static inline void proto_feed(const uint8_t *b, uint16_t n) {
      for (uint16_t i = 0; i < n; i++) ferrum_feed_byte(b[i]);
  }
  #define proto_reset          ferrum_reset
  #define proto_tick           ferrum_tick
  #define proto_set_tx         ferrum_set_tx
  typedef ferrum_tx_fn proto_tx_fn;
  // Ferrum's callbacks report PHYSICAL input (spec: axes before scale/lock),
  // so they hang off proto_phys_mouse / proto_phys_keyboard below; the
  // post-merge hooks only feed the software side of catch_xy history.
  static inline void proto_notify_buttons(uint8_t b) { (void)b; }
  static inline void proto_notify_axes(int16_t dx, int16_t dy, int8_t w)
  { (void)w; ferrum_notify_sw_motion(dx, dy); }
  static inline void proto_notify_keys(const uint8_t keys[6]) { (void)keys; }
  // The physical path always runs: catch_xy history, Get Button/Key State and
  // the callbacks need every report, and locks / scales / forced releases edit
  // it. Hurra/KMBox-Net physical telemetry has no Ferrum wire: no-op stubs.
  static inline bool proto_phys_enabled(void) { return true; }
  static inline void proto_notify_phys_buttons(uint8_t b) { (void)b; }
  static inline void proto_notify_phys_axes(int16_t dx, int16_t dy, int8_t w) { (void)dx; (void)dy; (void)w; }
  static inline void proto_notify_phys_keys(uint8_t mod, const uint8_t keys[6]) { (void)mod; (void)keys; }
  #define proto_phys_mouse        ferrum_phys_mouse
  #define proto_synth_buttons     ferrum_synth_buttons
  #define proto_phys_keyboard     ferrum_phys_keyboard
  #define proto_synth_keyboard    ferrum_synth_keyboard
  #define proto_notify_sw_motion  ferrum_notify_sw_motion
  #define proto_notify_output     ferrum_notify_output
  #define proto_output_enabled    ferrum_output_enabled
  #include "mouse_proxy.h"
  #define proto_proxy_active      mouse_proxy_active
  #define proto_proxy_record      mouse_proxy_record
  #define proto_proxy_take        mouse_proxy_take
  #define PROTO_NAME "Ferrum"
#else
  #error "Define PROTOCOL_FERRUM or PROTOCOL_HURRA (set PROTOCOL in Makefile)"
#endif
