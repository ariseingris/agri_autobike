#include "nvs_storage.h"

#include <Preferences.h>

#include "config.h"
#include "motor_hw.h"
#include "pid_a.h"
#include "pid_b.h"
#include "pid_common.h"

void saveConfigToNvs() {
  // Disabled during minimal Motor + Encoder bring-up so RAM settings stay predictable.
}

bool loadConfigFromNvs() {
  // Ignore any legacy NVS values during minimal hardware bring-up.
  return false;
}

void clearNvsConfig() {
  stopAllMotors(MODE_STOP);
  Preferences prefs;
  if (prefs.begin("pid_cfg", false)) {
    prefs.clear();
    prefs.end();
  }
  initMotorChannelDefaults();
  zeroEncoders(true, true);
  encoderPpr = ENCODER_PPR;
  encoderGearRatio = ENCODER_GEAR_RATIO;
  lpfAlpha = RPM_LPF_ALPHA;
  sampleTimeMs = DEFAULT_SAMPLE_TIME_MS;
  sampleTimeUs = RPM_SAMPLE_TIME_US;
  telemetryIntervalUs = TELEMETRY_INTERVAL_US;
  dualPrintln("# [OK] Cleared NVS Flash & restored config.h defaults (MODE_STOP).");
}
