#ifndef BI_DIRECTIONAL_DSHOT_H
#define BI_DIRECTIONAL_DSHOT_H

#include <Arduino.h>

class BiDirectionalDShot {
public:
  enum class Rate : uint16_t {
    Hz500 = 500,
    Hz1000 = 1000,
    Hz2000 = 2000,
    Hz4000 = 4000,
    Hz8000 = 8000
  };

  struct Telemetry {
    uint32_t periodMicroseconds;
    uint8_t temperatureCelsius;
    uint8_t voltageQuarterVolts;
    bool crcValid;
  };

  explicit BiDirectionalDShot(
      uint8_t pin = 8,
      bool inverted = true,
      Rate rate = Rate::Hz500,
      bool extendedTelemetry = false);

  bool begin();
  void end();
  bool setThrottle(uint16_t value, bool telemetryRequest = false);
  bool sendCommand(uint8_t command, bool telemetryRequest = false);
  bool readTelemetry(Telemetry& telemetry);

private:
  uint8_t _pin;
  bool _inverted;
  Rate _rate;
  bool _extendedTelemetry;
  bool _begun;
  uint32_t _lastPeriodMicroseconds;
  uint8_t _temperatureCelsius;
  uint8_t _voltageQuarterVolts;
};

#endif
