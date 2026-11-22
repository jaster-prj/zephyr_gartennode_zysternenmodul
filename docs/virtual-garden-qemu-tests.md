# Zysternenmodule virtual-garden interfaces and QEMU firmware tests

The QEMU machine is shared across GartenNode variants. Sensor profiles and
production-firmware tests belong with the firmware/module source; the QEMU
repository retains tests of the machine model and UDP-CAN codec.

## Current virtual-garden interface

The Zysternenmodule is CANopen node 12 (`0x0C`). The virtual-garden deployment
uses two independent MQTT brokers and a UDP-CAN gateway:

- `canopenrest` sends CANopen SDO requests through the UDP gateway (host port
  46100). This is the interactive/configuration path for CO_OD objects,
  including enable flags and calibration.
- `can2mqtt` observes configured CAN IDs and publishes raw CAN data bytes on
  the HA MQTT broker at `/can/msg/<hex-id>`. Home Assistant consumes these
  topics for telemetry; it does not use the dashboard broker for CAN.
- The browser dashboard uses the separate `dashboard-mqtt` broker. Its
  companion forwards virtual sensor inputs to the module and publishes actor
  feedback. The dashboard renders inputs and actor state; HA reads CANopen
  telemetry.

### Dashboard inputs and dashboard-visible outputs

Inputs below are published to
`garden/{garden}/modules/{module}/input/...` (the dashboard control flow
forwards validated values to these companion topics):

| Input suffix | Payload / role |
| --- | --- |
| `pressure` | Raw pressure-sensor input used to drive ADC1 channel 8 |
| `distance` | Integer millimeters, 0–4000; drives the HC-SR04 model |
| `temperature/temp_0` | Celsius for the first DS18B20 |
| `temperature/temp_1` | Celsius for the second DS18B20 |

Temperature values are constrained to the DS18B20 range, −55 to 125 °C.
The Zysternenmodule profile maps both devices to 1-Wire PA6. The ultrasonic
model uses trigger PA4 and echo PA5.

The QEMU environment bridge reads configured GPIO outputs and publishes
`garden/{garden}/modules/{module}/state/actor/{actor}` (`On`/`Off` for a pump,
`Open`/`Closed` for a valve). Current Zysternenmodule GPIO assignments are
PA0 pressure enable, PA1 ultrasonic enable, and PA2 temperature enable. These
are sensor-enable outputs, not dashboard pump/valve actors; the module profile
does not currently declare any pump or valve actor.

### Home Assistant CAN telemetry

The can2mqtt routes and HA decoder currently use:

| CAN ID | MQTT topic | Node 12 payload |
| --- | --- | --- |
| `0x18C` | `/can/msg/18C` | TPDO1: pressure ADC count (`0x2104`) and calibrated pressure distance mm (`0x2109`), two little-endian uint32 values |
| `0x28C` | `/can/msg/28C` | TPDO2: ultrasonic measurement (`0x2112`) and calibrated distance mm (`0x2114`), two little-endian uint32 values |
| `0x38C` | `/can/msg/38C` | TPDO3: two little-endian REAL32 temperatures (`0x2119:1`, `0x2119:2`) |
| `0x70C` | `/can/msg/70C` | CANopen heartbeat state byte |

This route table is observational (direction 0). SDO control is via
canopenrest, not MQTT. HA exposes sensor enable switches for pressure
(`0x2102`), ultrasonic (`0x2110`), and temperature (`0x2115`), and measurement
entities decoded from the TPDOs. Pressure range/ZERO/SPAN/offset are separate
CO_OD settings and must not be confused with dashboard-side sensor simulation.

## Production firmware tests

The production tests boot the supplied Zephyr ELF on the built QEMU machine and
exercise the firmware only through CANopen SDO over UDP-CAN and QMP-driven
physical inputs. They cover SDO upload/download and invalid-object abort,
CO_OD persistence across QEMU restart, pressure zero/full-scale and calibrated
values, ultrasonic echo and no-echo behavior, and two distinct DS18B20 readings
including −55 °C and 125 °C. Sensor-input and EEPROM-calibration behavior are
separate testcases:

- `test_pressure_input_enable_updates_measurement_sdo_and_tpdo` toggles the
  pressure enable SDO, changes ADC input, and checks measurement/distance via
  SDO and TPDO1, including ADC zero and full-scale boundaries.
- `test_pressure_eeprom_calibration_recalculates_distance` holds ADC input
  fixed while changing range, ZERO, SPAN, and offset; it checks raw counts stay
  fixed and calculated Pressure Distance changes via SDO and TPDO1. Invalid
  ZERO/SPAN is also checked.
- `test_ultrasonic_input_enable_updates_measurement_sdo_and_tpdo` toggles the
  ultrasonic enable SDO, changes virtual target distance, and checks
  measurement via SDO/TPDO2 plus the no-echo case.
- `test_ultrasonic_eeprom_offset_recalculates_distance` holds the target fixed
  while changing offset and checks SDO/TPDO2 distance changes while measurement
  remains within sensor-timing tolerance; it also checks the zero floor.
- `test_temperature_input_enable_updates_sdo_measurements` reads both DS18B20
  SDO values, toggles temperature enable, checks the input is held while
  disabled and updated when re-enabled, and covers −55 °C / 125 °C.

Build QEMU in the adjacent `zephyr_gartennode_qemu` repository, build the
firmware in Docker as usual, then run only the production-firmware tests:

```sh
QEMU_SYSTEM_ARM=../zephyr_gartennode_qemu/build/qemu-system-arm \
GARTENNODE_FIRMWARE="$PWD/build/gartennode-qemu/zephyr/zephyr.elf" \
GARTENNODE_NODE_ID=12 \
python3 -m unittest discover -s testbed/qemu_tests -p 'test_production*.py' -v
```

Bridge logic and its unit tests are maintained under `testbed/qemu_support/`;
they are not part of this firmware-validation command. QEMU peripheral and
UDP-CAN protocol tests remain in the QEMU repository and should be run when
changing the emulator, not as the firmware acceptance suite.
