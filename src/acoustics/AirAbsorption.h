// VibeReverb - atmospheric absorption of sound (ISO 9613-1:1993, section 6).
//
// Pure-tone attenuation coefficient as a function of frequency, temperature,
// relative humidity and pressure. Used for the image-source paths and for the
// air term (4 m V) of the reverberation-time formulas.
#pragma once

#include <cmath>

namespace vr::acoustics {

/** Speed of sound in air (m/s) at a temperature in degrees Celsius. */
inline double SpeedOfSound(double temperatureC)
{
  return 331.3 * std::sqrt(1. + temperatureC / 273.15);
}

/**
 * Attenuation coefficient alpha in dB per metre (ISO 9613-1, equation 5).
 * f in Hz, temperature in degrees Celsius, humidity in % (relative), pressure in kPa.
 */
inline double AirAttenuationDbPerMetre(double f, double temperatureC, double humidityPct, double pressureKPa = 101.325)
{
  constexpr double kRefPressure = 101.325; // kPa
  constexpr double kRefTemp = 293.15;      // K (20 degrees C)
  constexpr double kTriplePoint = 273.16;  // K

  const double T = temperatureC + 273.15;
  const double pa = pressureKPa / kRefPressure;

  // Molar concentration of water vapour h (%), from the relative humidity
  // (ISO 9613-1, Annex B: saturation vapour pressure).
  const double C = -6.8346 * std::pow(kTriplePoint / T, 1.261) + 4.6151;
  const double psat = std::pow(10., C); // relative to the reference pressure
  const double h = humidityPct * psat / pa;

  // Relaxation frequencies of oxygen and nitrogen (equations 3 and 4).
  const double frO = pa * (24. + 4.04e4 * h * (0.02 + h) / (0.391 + h));
  const double frN = pa * std::pow(T / kRefTemp, -0.5) * (9. + 280. * h * std::exp(-4.170 * (std::pow(T / kRefTemp, -1. / 3.) - 1.)));

  const double f2 = f * f;
  const double classical = 1.84e-11 / pa * std::sqrt(T / kRefTemp);
  const double vib = std::pow(T / kRefTemp, -2.5)
    * (0.01275 * std::exp(-2239.1 / T) / (frO + f2 / frO) + 0.1068 * std::exp(-3352. / T) / (frN + f2 / frN));
  return 8.686 * f2 * (classical + vib);
}

/** Energy attenuation constant m (1/m) used in the Sabine and Eyring formulas. */
inline double AirEnergyAttenuation(double f, double temperatureC, double humidityPct)
{
  // alpha [dB/m] = 10 log10(e) * m
  return AirAttenuationDbPerMetre(f, temperatureC, humidityPct) / 4.342944819;
}

} // namespace vr::acoustics
