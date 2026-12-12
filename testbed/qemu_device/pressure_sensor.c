/*
 * Cistern pressure transducer behavior for GartenNode QEMU.
 * The sensor drives ADC1 channel 8; the MCU ADC remains a separate device.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>

#include "qemu/error-report.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "qobject/qdict.h"
#include "qobject/qjson.h"
#include "qobject/qnum.h"
#include "qobject/qobject.h"
#include "qom/object.h"
#include "qom/object_interfaces.h"
#include "cistern_model.h"

#define TYPE_GARTENNODE_PRESSURE_SENSOR "gartennode-pressure-sensor"
OBJECT_DECLARE_SIMPLE_TYPE(PressureSensor, GARTENNODE_PRESSURE_SENSOR)

static void pressure_qobject_unref(QObject *obj)
{
    qobject_unref(obj);
}
G_DEFINE_AUTOPTR_CLEANUP_FUNC(QObject, pressure_qobject_unref)

struct PressureSensor {
    Object parent_obj;
    double water_level_mm;
    CisternModelConfig model_config;
    CisternModelOutput model_output;
    char *node_configuration;
};

static void pressure_sensor_update(PressureSensor *s)
{
    Object *ultrasonic;
    Object *adc = object_resolve_path("/machine/soc/adc1", NULL);

    if (cistern_model_evaluate(&s->model_config, s->water_level_mm,
                               &s->model_output) != 0) {
        error_report("Invalid configuration for cistern environment model");
        return;
    }
    if (!adc) {
        error_report("Pressure sensor could not resolve QEMU ADC1");
        return;
    }
    object_property_set_uint(adc, "input-mv-8",
                             s->model_output.pressure_voltage_mv,
                             &error_abort);
    ultrasonic = object_resolve_path("/machine/soc/hcsr04", NULL);
    if (ultrasonic) {
        object_property_set_uint(ultrasonic, "distance-mm",
                                 s->model_output.ultrasonic_distance_mm,
                                 &error_abort);
    }
}

static void pressure_get_number(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    PressureSensor *s = GARTENNODE_PRESSURE_SENSOR(obj);
    double *value = (double *)((char *)s + (uintptr_t)opaque);

    visit_type_number(v, name, value, errp);
}

static void pressure_set_number(Object *obj, Visitor *v, const char *name,
                                void *opaque, Error **errp)
{
    PressureSensor *s = GARTENNODE_PRESSURE_SENSOR(obj);
    double value;
    double *target = (double *)((char *)s + (uintptr_t)opaque);

    if (!visit_type_number(v, name, &value, errp)) {
        return;
    }
    if (!isfinite(value)) {
        error_setg(errp, "%s is outside its supported range", name);
        return;
    }
    *target = value;
    pressure_sensor_update(s);
}

static void pressure_get_adc(Object *obj, Visitor *v, const char *name,
                             void *opaque, Error **errp)
{
    int64_t value =
        GARTENNODE_PRESSURE_SENSOR(obj)->model_output.pressure_voltage_mv;

    visit_type_int64(v, name, &value, errp);
}

static bool pressure_config_number(QDict *config, const char *key,
                                   double *target, Error **errp)
{
    QObject *value = qdict_get(config, key);

    if (!value) {
        return true;
    }
    if (qobject_type(value) != QTYPE_QNUM) {
        error_setg(errp, "node_configuration.%s must be numeric", key);
        return false;
    }
    *target = qnum_get_double(qobject_to(QNum, value));
    if (!isfinite(*target)) {
        error_setg(errp, "node_configuration.%s must be finite", key);
        return false;
    }
    return true;
}

static void pressure_set_node_configuration(Object *obj, Visitor *v,
                                           const char *name, void *opaque,
                                           Error **errp)
{
    PressureSensor *s = GARTENNODE_PRESSURE_SENSOR(obj);
    g_autofree char *json = NULL;
    g_autoptr(QObject) parsed = NULL;
    CisternModelConfig model_config = s->model_config;
    QDict *dict;

    if (!visit_type_str(v, name, &json, errp)) {
        return;
    }
    parsed = qobject_from_json(json, errp);
    if (!parsed) {
        return;
    }
    if (qobject_type(parsed) != QTYPE_QDICT) {
        error_setg(errp, "node_configuration must be a JSON object");
        return;
    }
    dict = qobject_to(QDict, parsed);
    if (!pressure_config_number(dict, "pressure_sensor_height_mm",
                                &model_config.pressure_sensor_height_mm, errp) ||
        !pressure_config_number(dict, "pressure_measurement_range_mm",
                                &model_config.pressure_measurement_range_mm, errp) ||
        !pressure_config_number(dict, "pressure_zero_voltage_v",
                                &model_config.pressure_zero_voltage_v, errp) ||
        !pressure_config_number(dict, "pressure_span_voltage_v",
                                &model_config.pressure_span_voltage_v, errp) ||
        !pressure_config_number(dict, "ultrasonic_sensor_height_mm",
                                &model_config.ultrasonic_sensor_height_mm, errp)) {
        return;
    }
    if (model_config.pressure_sensor_height_mm < 0 ||
        model_config.pressure_sensor_height_mm > 2500 ||
        model_config.pressure_measurement_range_mm < 1 ||
        model_config.pressure_measurement_range_mm > 5000 ||
        model_config.pressure_zero_voltage_v < 0 ||
        model_config.pressure_zero_voltage_v > 3.3 ||
        model_config.pressure_span_voltage_v < 0 ||
        model_config.pressure_span_voltage_v > 10 ||
        model_config.ultrasonic_sensor_height_mm < 0 ||
        model_config.ultrasonic_sensor_height_mm > 5000) {
        error_setg(errp, "node_configuration pressure sensor settings are out of range");
        return;
    }
    s->model_config = model_config;
    g_free(s->node_configuration);
    s->node_configuration = g_strdup(json);
    pressure_sensor_update(s);
}

static void pressure_get_node_configuration(Object *obj, Visitor *v,
                                            const char *name, void *opaque,
                                            Error **errp)
{
    char *value = g_strdup(
        GARTENNODE_PRESSURE_SENSOR(obj)->node_configuration ?: "{}");

    visit_type_str(v, name, &value, errp);
    g_free(value);
}

static void pressure_sensor_complete(UserCreatable *uc, Error **errp)
{
    pressure_sensor_update(GARTENNODE_PRESSURE_SENSOR(uc));
}

static void pressure_sensor_finalize(Object *obj)
{
    g_free(GARTENNODE_PRESSURE_SENSOR(obj)->node_configuration);
}

static void pressure_sensor_init(Object *obj)
{
    PressureSensor *s = GARTENNODE_PRESSURE_SENSOR(obj);

    cistern_model_config_defaults(&s->model_config);
    s->node_configuration = g_strdup("{}");
    object_property_add(obj, "water-level-mm", "number",
                        pressure_get_number, pressure_set_number, NULL,
                        (void *)(uintptr_t)offsetof(PressureSensor,
                                                    water_level_mm));
    object_property_add(obj, "pressure-adc-mv", "int64",
                        pressure_get_adc, NULL, NULL, NULL);
    object_property_add(obj, "node-configuration", "str",
                        pressure_get_node_configuration,
                        pressure_set_node_configuration, NULL, NULL);
}

static void pressure_sensor_class_init(ObjectClass *oc, const void *data)
{
    USER_CREATABLE_CLASS(oc)->complete = pressure_sensor_complete;
}

static const TypeInfo pressure_sensor_type = {
    .name = TYPE_GARTENNODE_PRESSURE_SENSOR,
    .parent = TYPE_OBJECT,
    .instance_size = sizeof(PressureSensor),
    .instance_init = pressure_sensor_init,
    .instance_finalize = pressure_sensor_finalize,
    .class_init = pressure_sensor_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { TYPE_USER_CREATABLE },
        { }
    }
};

static void pressure_sensor_register_types(void)
{
    type_register_static(&pressure_sensor_type);
}
type_init(pressure_sensor_register_types)
