#pragma once

#include <stddef.h>
#include <stdint.h>

#include "pid_common.h"

#if defined(ARDUINO_USB_MODE) && ARDUINO_USB_MODE && \
    defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#define DUAL_USB_UART_SERIAL 1
#else
#define DUAL_USB_UART_SERIAL 0
#endif

// Dual-USB Serial output
void writeDualSerial(const char *buf, size_t len, bool mirrorToUart0 = true);
void teleplotPrintf(const char *fmt, ...);

// 4x Quadrature ISR Encoder & Atomic Snapshots
void initEncoderHardware();
void detachEncoderInterrupts();
EncoderSnapshot takeEncoderSnapshotA();
EncoderSnapshot takeEncoderSnapshotB();
long readEncoderCountA();
long readEncoderCountB();
void zeroEncoders(bool zeroA = true, bool zeroB = true);

// Optional GPIO pin scanner (excludes ESP32-S3 strapping pins)
extern const int kScanPins[];
extern const int kScanPinCount;
extern unsigned long scanToggleCount[];
extern bool pinScannerEnabled;
extern bool pinScannerInitialized;
void initCandidatePinScanner();
void pollCandidatePinScanner();

// Motor helpers
void initMotorChannelDefaults();
const char *modeToString(ControlMode m);
const char *activeMotorsLabel();
void stopAllMotors(ControlMode nextMode = MODE_STOP);
