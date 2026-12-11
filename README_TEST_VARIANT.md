# SUTRA ESP32-S3 + BMI270 high-motion test variant

This is a source-only test copy, NOT a verified build.

Based on `Sutra-1(2).zip`, preserving the ESP32-S3 + BMI270 hardware implementation, `src/main.cpp`, `platformio.ini`, sample-rate configuration, original LOW/MODERATE algorithm, RMSSD/P1/PDR and haptics.

Transferred from `Sutra-New-MCU(3).zip`:
- `lib/HighMotionProcessor/HighMotionProcessor.cpp` (complete file)
- `lib/HighMotionProcessor/HighMotionProcessor.h` (complete file)
- The additional BLE display fields `7Session`, `Source`, and `TriggerCount`, merged directly into the original `src/BleTelemetry.cpp`.

NOT transferred: MPU6500 driver, changed `src/main.cpp`, ESP32 DevKit board target, unrelated BLE file splitting, other platform abstractions.

CAUTION: `platformio.ini` retains the original `post:scripts/erase_on_upload.py` setting. It can erase baseline data at upload.

Build: `pio run -e seeed_xiao_esp32s3`
Review build/errors before flashing. Test baseline storage, P1, BLE and sensor sampling after flashing.
