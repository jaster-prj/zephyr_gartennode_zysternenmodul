/*
 * Copyright (c) 2026 Tobias Jaster
 *
 * SPDX-License-Identifier: Apache-2.0 OR GPL-2.0-or-later
 */
#ifndef GARTENNODE_CISTERN_MODEL_H
#define GARTENNODE_CISTERN_MODEL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	double minimum_level_mm;
	double maximum_level_mm;
	double pressure_sensor_height_mm;
	double pressure_measurement_range_mm;
	double pressure_zero_voltage_v;
	double pressure_span_voltage_v;
	double ultrasonic_sensor_height_mm;
	double ultrasonic_min_distance_mm;
	double ultrasonic_max_distance_mm;
	double adc_reference_voltage_mv;
	double adc_max_raw;
} CisternModelConfig;

typedef struct {
	double level_mm;
	double pressure_voltage_v;
	int32_t pressure_voltage_mv;
	uint32_t pressure_adc_raw;
	int32_t ultrasonic_distance_mm;
} CisternModelOutput;

void cistern_model_config_defaults(CisternModelConfig *config);
int cistern_model_evaluate(const CisternModelConfig *config,
			   double water_level_mm,
			   CisternModelOutput *output);

#ifdef __cplusplus
}
#endif

#endif
