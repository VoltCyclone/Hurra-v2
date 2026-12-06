#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "desc_capture.h"

void kmbox_init(void);

// Split poll: fast runs unconditionally each iteration (timers, tx, LED
// timeout); heavy only when kmbox_rx_pending() reports UART bytes pending.
void kmbox_poll_fast(void);
void kmbox_poll_heavy(void);
bool kmbox_rx_pending(void);

// Returns false when the report must not be forwarded now (Ferrum Mouse
// Proxy holds it; kmbox_send_pending() sends the delayed frames).
bool kmbox_merge_report(uint8_t iface_protocol, uint8_t * restrict report, uint8_t len);

void kmbox_cache_endpoints(const captured_descriptors_t *desc);

void kmbox_send_pending(void);

void kmbox_inject_mouse(int16_t dx, int16_t dy, uint8_t buttons,
                        int8_t wheel);
void kmbox_inject_keyboard(uint8_t modifier, const uint8_t keys[6]);

void kmbox_schedule_kb_release(uint8_t key, uint32_t delay_ms);

uint32_t kmbox_frame_count(void);
uint32_t kmbox_error_count(void);
uint32_t kmbox_rx_byte_count(void);
uint32_t kmbox_tx_byte_count(void);
uint32_t kmbox_uart_overrun(void);  // OR: FIFO overrun
uint32_t kmbox_uart_framing(void);  // FE: baud mismatch / signal
uint32_t kmbox_uart_noise(void);    // NF: electrical noise
uint32_t kmbox_tx_overflow(void);   // bytes dropped when tx_ring was full
uint32_t kmbox_rx_drv_overrun(void);
uint32_t kmbox_rx_discarded(void); // lower bound if ambiguous is nonzero
uint32_t kmbox_rx_ambiguous(void);
uint16_t kmbox_tx_room(void);

// Attached device (single USB device on the host port).
bool kmbox_mouse_attached(void);      // device has a mouse interface
bool kmbox_keyboard_attached(void);   // device has a keyboard interface
bool kmbox_mouse_seen(void);          // mouse has sent a report since enumeration
bool kmbox_keyboard_seen(void);       // keyboard has sent a report since enumeration
bool kmbox_device_ids(uint16_t *vid, uint16_t *pid);  // false: nothing attached

// Call after a mouse report was queued to the Output PC (main loop forward
// path); the synth paths in kmbox.c call it themselves.
void kmbox_mouse_sent(const uint8_t *report, uint8_t len);
void     kmbox_set_baud(uint32_t baud);
uint32_t kmbox_current_baud(void);
