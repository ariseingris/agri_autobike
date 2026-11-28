#pragma once

#include <stddef.h>
#include <stdint.h>

#include "pid_common.h"

// Mirror output & input on BOTH ESP32-S3 USB-C ports (Native USB CDC + UART0)
#if defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE && \
    defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#define DUAL_USB_UART_SERIAL 1
#else
#define DUAL_USB_UART_SERIAL 0
#endif

// Dual-USB Serial helpers (dualPrintln / dualPrintf also declared in pid_common.h)
void writeDualSerial(const char *buf, size_t len, bool mirrorToUart0 = true);
void teleplotPrintf(const char *fmt, ...);

// Encoder hardware & atomic snapshot API
void initEncoderHardware();
EncoderSnapshot takeEncoderSnapshotA();
EncoderSnapshot takeEncoderSnapshotB();
long readEncoderCountA();
long readEncoderCountB();
void zeroEncoders(bool zeroA = true, bool zeroB = true);

// Optional GPIO candidate pin scanner (excludes ESP32-S3 strapping pins)
extern const int kScanPins[];
extern const int kScanPinCount;
extern unsigned long scanToggleCount[];
extern bool pinScannerEnabled;
extern bool pinScannerInitialized;
void initCandidatePinScanner();
void pollCandidatePinScanner();

// Motor defaults, mode labels & polarity guard
void initMotorChannelDefaults();
const char *modeToString(ControlMode m);
const char *activeMotorsLabel();
void checkOpenLoopPolarity(MotorChannel &m);

// Minimal dispatchers to pid_a / pid_b (only functions called generically)
void resetAllPidAndStop(ControlMode nextMode = MODE_STOP);
