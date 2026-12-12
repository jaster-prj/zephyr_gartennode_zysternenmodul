/*
 * Copyright (c) 2026 Tobias Jaster
 *
 * SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
 */
#include "cistern_model.h"

#include <math.h>

void cistern_model_config_defaults(CisternModelConfig *config)
{
	if (config == 0) {
		return;
	}

	*config = (CisternModelConfig) {
		.minimum_level_mm = 0.0,
		.maximum_level_mm = 2500.0,
		.pressure_sensor_height_mm = 20.0,
		.pressure_measurement_range_mm = 3000.0,
		.pressure_zero_voltage_v = 0.0,
		.pressure_span_voltage_v = 3.3,
		.ultrasonic_sensor_height_mm = 2600.0,
		.ultrasonic_min_distance_mm = 0.0,
		.ultrasonic_max_distance_mm = 4000.0,
		.adc_reference_voltage_mv = 3300.0,
		.adc_max_raw = 4095.0,
	};
}

int cistern_model_evaluate(const CisternModelConfig *config,
			   double water_level_mm,
			   CisternModelOutput *output)
{
	double level;
	double pressure_fraction;
	double voltage;
	double distance;

	if (config == 0 || output == 0 || !isfinite(water_level_mm) ||
	    !isfinite(config->minimum_level_mm) ||
	    !isfinite(config->maximum_level_mm) ||
	    !isfinite(config->pressure_sensor_height_mm) ||
	    !isfinite(config->pressure_measurement_range_mm) ||
	    !isfinite(config->pressure_zero_voltage_v) ||
	    !isfinite(config->pressure_span_voltage_v) ||
	    !isfinite(config->ultrasonic_sensor_height_mm) ||
	    !isfinite(config->ultrasonic_min_distance_mm) ||
	    !isfinite(config->ultrasonic_max_distance_mm) ||
	    !isfinite(config->adc_reference_voltage_mv) ||
	    !isfinite(config->adc_max_raw) ||
	    config->minimum_level_mm > config->maximum_level_mm ||
	    config->pressure_measurement_range_mm <= 0.0 ||
	    config->adc_reference_voltage_mv <= 0.0 ||
	    config->adc_max_raw < 0.0 ||
	    config->ultrasonic_min_distance_mm >
		    config->ultrasonic_max_distance_mm) {
		return -1;
	}

	level = fmin(config->maximum_level_mm,
		     fmax(config->minimum_level_mm, water_level_mm));
	pressure_fraction = (level - config->pressure_sensor_height_mm) /
			    config->pressure_measurement_range_mm;
	pressure_fraction = fmin(1.0, fmax(0.0, pressure_fraction));
	voltage = config->pressure_zero_voltage_v +
		  pressure_fraction * (config->pressure_span_voltage_v -
				       config->pressure_zero_voltage_v);
	voltage = fmin(config->adc_reference_voltage_mv / 1000.0,
		       fmax(0.0, voltage));

	distance = config->ultrasonic_sensor_height_mm - level;
	distance = fmin(config->ultrasonic_max_distance_mm,
			fmax(config->ultrasonic_min_distance_mm, distance));

	output->level_mm = level;
	output->pressure_voltage_v = voltage;
	output->pressure_voltage_mv = (int32_t)llround(voltage * 1000.0);
	output->pressure_adc_raw = (uint32_t)llround(
		output->pressure_voltage_mv * config->adc_max_raw /
		config->adc_reference_voltage_mv);
	output->ultrasonic_distance_mm = (int32_t)llround(distance);
	return 0;
}
