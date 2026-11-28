#pragma once

// Minimal stub in hardware bring-up mode (NVS disabled so stale Flash values never interfere)
void saveConfigToNvs();
bool loadConfigFromNvs();
void clearNvsConfig();
