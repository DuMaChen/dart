#ifndef FORCE_SENSOR_CONFIG_H
#define FORCE_SENSOR_CONFIG_H

/* Used ONLY to display input voltage; replace with measured REFP0-REFN0. */
#define FORCE_REFERENCE_MV 5000.0f

/* Calibration uses raw counts at the SAME gain and reference configuration.
 * Average stable samples at no load and at a known calibration mass.
 * Enable only after replacing all three values with actual measurements.
 * Do not use the sensor's 50 kg capacity as the calibration mass unless
 * that mass was actually applied during the calibration measurement.
 */
#define FORCE_CALIBRATION_ENABLED 0
#define FORCE_ZERO_RAW 0.0f
#define FORCE_CAL_RAW 0.0f
#define FORCE_CAL_MASS_KG 0.0f

#endif
