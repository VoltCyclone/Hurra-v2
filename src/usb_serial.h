// src/usb_serial.h — spoofed USB serial number presented to the Output PC.
//
// The device port replays the attached device's captured descriptors
// (desc_capture.c / usb_device.c). These calls replace the string the
// iSerialNumber index points to, and re-attach the device port so the
// Output PC re-enumerates and reads the new serial. RAM only: the spoof
// lasts until reset or power-off.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

// Current serial as ASCII (non-ASCII UTF-16 units become '?'). Returns the
// length; 0 if the device has no serial.
size_t usb_serial_get(char *out, size_t max);
// Spoof the serial (1..126 chars). Ignored if the device has no serial or the
// value is already the one presented. Re-attaches the device port.
void usb_serial_set(const char *s, uint8_t len);
// Return to the device's own serial. Ignored if no spoof is active.
void usb_serial_reset(void);
