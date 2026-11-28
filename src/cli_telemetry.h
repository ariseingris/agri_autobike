#pragma once

#include <Arduino.h>

// Telemetry & status output
void printHeartbeat(bool updateReportCounters = true);
void printStatus();
void printHelp();
void streamTeleplot();

// Interactive Serial CLI & physical BOOT button
void selectActiveMotors(bool enableA, bool enableB);
void handleCommandLine(String line);
void pollSerialInput();
void pollBootButton();
