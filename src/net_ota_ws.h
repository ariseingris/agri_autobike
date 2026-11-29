#pragma once

#include <stdint.h>

#include "fs_storage.h"

// ============================================================================
// Core 0 Wireless Infrastructure: SoftAP (192.168.4.1) + ArduinoOTA +
// WebSocket (:81/ws) + HTTP Web UI / Config / CSV (:80)
// ============================================================================

// Start Core 0 FreeRTOS task hosting SoftAP, ArduinoOTA, WebSocket & HTTP
void initNetOtaWs();

// Non-blocking push from Core 1 (20 Hz control loop) to Core 0 telemetry queue
void pushTelemetryFrameFromControlLoop();

// Execute any queued CLI commands received via WebSocket on Core 1
void pollNetCommands();

// Check WebSocket supervision failsafe on Core 1 (stops motors if client drops)
void checkWsFailsafe();

// Queue a short log line to broadcast to connected WebSocket clients (non-blocking)
void wsEnqueueLogLine(const char *msg);

// Print SoftAP / OTA / WebSocket / Failsafe status to Serial
void printNetStatus();
