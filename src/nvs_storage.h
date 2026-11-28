#pragma once

// NVS Flash Persistence (survives DTR/RTS auto-reset when opening Teleplot)
void saveConfigToNvs();
bool loadConfigFromNvs();
void clearNvsConfig();
