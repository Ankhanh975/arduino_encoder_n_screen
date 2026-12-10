#ifndef POWER_H
#define POWER_H

#include <math.h>
#include <stdint.h>

const float CONVERTER_EFF = 0.95f;  // 20 V -> 12 V converter efficiency

uint8_t estimateBatteryPercentage(uint16_t cellVoltageHundredths) {
  struct BatteryVoltagePoint {
    uint16_t voltageHundredths;
    uint8_t percentage;
  };

  static const BatteryVoltagePoint curve[] = {
    {300,   0},
    {330,   4},
    {350,  12},
    {360,  28},
    {370,  45},
    {380,  55},
    {390,  65},
    {400,  80},
    {410,  90},
    {420, 100}
  };

  const uint8_t pointCount = sizeof(curve) / sizeof(curve[0]);

  if (cellVoltageHundredths <= curve[0].voltageHundredths) {
    return 0;
  }

  for (uint8_t i = 1; i < pointCount; ++i) {
    if (cellVoltageHundredths <= curve[i].voltageHundredths) {
      const uint16_t voltageRange =
        curve[i].voltageHundredths - curve[i - 1].voltageHundredths;
      const uint16_t voltageAboveLowerPoint =
        cellVoltageHundredths - curve[i - 1].voltageHundredths;
      const uint8_t percentageRange =
        curve[i].percentage - curve[i - 1].percentage;

      return static_cast<uint8_t>(
        curve[i - 1].percentage +
        (
          static_cast<uint32_t>(voltageAboveLowerPoint) *
            percentageRange +
          voltageRange / 2
        ) / voltageRange
      );
    }
  }

  return 100;
}

// Electrical power (W) from rpm for the 50 mm EDF.
//
// Measured range (~8k-23.3k rpm): log-log quadratic fit
//   ln(P) = 2.2168 + 2.0507*x + 0.3167*x^2,   x = ln(rpm/10000)
//   -> local exponent n = 2.0507 + 0.6333*x  (rises with rpm)
//   RMSE ~0.57 W on the data.
//
// Above 35330 rpm the exponent would exceed 2.85, so it is capped there
// and continues as a pure power law anchored at 202.2 W.
// Below 8000 rpm it continues as a power law with the local exponent
// at 8000 rpm (1.91), anchored at 5.90 W (keeps P -> 0 as rpm -> 0).
//
// Only ~8k-23k rpm is measured; below and above are estimates.
uint16_t powerFromRpm(uint32_t rpm) {
  const float R_LOW  = 8000.0f;   // lower anchor
  const float P_LOW  = 5.900f;
  const float N_LOW  = 1.909f;
  const float R_CAP  = 35330.0f;  // exponent reaches 2.85 here
  const float P_CAP  = 202.2f;
  const float N_CAP  = 2.85f;

  if (rpm == 0) return 0;

  const float rpmValue = static_cast<float>(rpm);
  float power;
  if (rpm < R_LOW) {
    power = P_LOW * powf(rpmValue / R_LOW, N_LOW);
  } else if (rpm > R_CAP) {
    power = P_CAP * powf(rpmValue / R_CAP, N_CAP);
  } else {
    const float x = logf(rpmValue / 10000.0f);
    power = expf(2.2168f + x * (2.0507f + 0.3167f * x));
  }

  power *= CONVERTER_EFF;
  if (power >= 65535.0f) return 65535;
  return static_cast<uint16_t>(power + 0.5f);
}

#endif
