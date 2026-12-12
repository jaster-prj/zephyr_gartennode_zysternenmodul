import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "testbed/qemu_support"))
from environment_bridge import QemuEnvironmentAdapter, load_profile, module_root


class QemuEnvironmentAdapterTests(unittest.TestCase):
    def setUp(self):
        self.client = Mock()
        self.qmp = Mock()
        self.bridge = QemuEnvironmentAdapter(
            self.client, self.qmp, module_root("garden-a", "node_1"),
            load_profile("zysternenmodule"),
        )

    def test_mqtt_connection_subscribes_profile_inputs(self):
        self.bridge._on_connect(self.client, None, None, 0)
        self.client.subscribe.assert_called_once_with([
            ("garden/garden-a/modules/node_1/input/air_temperature", 1),
            ("garden/garden-a/modules/node_1/input/level_mm", 1),
            ("garden/garden-a/modules/node_1/input/node_configuration", 1),
            ("garden/garden-a/modules/node_1/input/water_temperature", 1),
        ])

    def test_water_level_updates_pressure_and_ultrasonic_models(self):
        message = Mock(topic="garden/garden-a/modules/node_1/input/level_mm", payload=b"800")
        self.bridge._on_message(None, None, message)
        self.assertEqual(self.bridge.process_inputs(), 1)
        self.assertEqual(self.qmp.set_property.call_args_list[0].args, (
            "/objects/cistern_pressure", "water-level-mm", 800.0
        ))
        self.assertEqual(self.qmp.set_property.call_count, 1)

    def test_water_level_clamps_model_inputs_without_rejecting_environment_value(self):
        message = Mock(topic="garden/garden-a/modules/node_1/input/level_mm", payload=b"-10")
        self.bridge._on_message(None, None, message)
        self.assertEqual(self.bridge.process_inputs(), 1)
        self.assertEqual(self.qmp.set_property.call_args_list[0].args, (
            "/objects/cistern_pressure", "water-level-mm", -10.0
        ))
        self.assertEqual(self.qmp.set_property.call_count, 1)

    def test_node_configuration_targets_pressure_sensor_model(self):
        message = Mock(
            topic="garden/garden-a/modules/node_1/input/node_configuration",
            payload=b'{"pressure_measurement_range_mm": 5000, "ultrasonic_sensor_height_mm": 3000}',
        )
        self.bridge._on_message(None, None, message)
        self.assertEqual(self.bridge.process_inputs(), 1)
        self.qmp.set_property.assert_called_once_with(
            "/objects/cistern_pressure",
            "node-configuration",
            '{"pressure_measurement_range_mm": 5000, "ultrasonic_sensor_height_mm": 3000}',
        )
        self.assertEqual(
            self.bridge.profile["node_configuration"]["ultrasonic_sensor_height_mm"],
            3000,
        )

    def test_configures_multiple_ds18b20_rom_ids_and_initial_temperatures(self):
        bridge = QemuEnvironmentAdapter(
            Mock(), self.qmp, module_root("garden-a", "cistern"),
            load_profile("zysternenmodule"),
        )
        bridge.configure_devices()
        self.qmp.execute.assert_called_once_with(
            "object-add",
            {
                "qom-type": "gartennode-pressure-sensor",
                "id": "cistern_pressure",
            },
        )
        self.assertEqual(self.qmp.set_property.call_count, 6)
        self.qmp.set_property.assert_any_call(
            "/objects/cistern_pressure", "water-level-mm", 800.0
        )
        self.qmp.set_property.assert_any_call(
            "/machine/soc/w1", "rom-id-0", 0x2801000000000029
        )
        self.qmp.set_property.assert_any_call(
            "/machine/soc/w1", "rom-id-1", 0x2802000000000070
        )
        self.qmp.set_property.assert_any_call(
            "/machine/soc/w1", "temperature-milli-c-0", 23750
        )

    def test_temperature_topic_updates_addressed_sensor_value(self):
        bridge = QemuEnvironmentAdapter(
            self.client, self.qmp, module_root("garden-a", "cistern"),
            load_profile("zysternenmodule"),
        )
        message = Mock(
            topic="garden/garden-a/modules/cistern/input/air_temperature",
            payload=b"-3.25",
        )
        bridge._on_message(None, None, message)
        self.assertEqual(bridge.process_inputs(), 1)
        self.qmp.set_property.assert_called_once_with(
            "/machine/soc/w1", "temperature-milli-c-1", -3250
        )

    def test_invalid_water_level_is_ignored(self):
        for payload in (b"invalid", b"", b"NaN", b"inf"):
            self.qmp.reset_mock()
            self.bridge._on_message(
                None, None,
                Mock(topic="garden/garden-a/modules/node_1/input/level_mm",
                     payload=payload),
            )
            self.assertEqual(self.bridge.process_inputs(), 0)
            self.qmp.set_property.assert_not_called()

    def test_gpio_snapshot_reads_mode_and_output_with_qmp(self):
        self.qmp.get_property.side_effect = [4, 2]
        self.assertEqual(self.bridge._gpio_snapshot(self.qmp, "PA1"), (1, 1))
        self.assertEqual(self.qmp.get_property.call_args_list[0].args,
                         ("/machine/soc/gpioa", "mode-state"))
        self.assertEqual(self.qmp.get_property.call_args_list[1].args,
                         ("/machine/soc/gpioa", "output-state"))

    def test_non_actor_outputs_do_not_publish_actor_state(self):
        self.qmp.get_property.side_effect = lambda path, name: (
            4 if name == "mode-state" else 2
        )
        self.bridge.poll_outputs()
        self.client.publish.assert_not_called()

    def test_zysternen_profile_defines_its_sensor_channels_and_devices(self):
        profile = load_profile("zysternenmodule")
        self.assertEqual(profile["adc"]["level_mm"]["channel"], 8)
        self.assertEqual(profile["ultrasonic"]["model"], "hc-sr04")
        self.assertEqual(len(profile["onewire"]["sensors"]), 2)

    def test_zysternen_profile_subscribes_only_its_sensor_inputs(self):
        client = Mock()
        bridge = QemuEnvironmentAdapter(client, Mock(), module_root("garden-a", "cistern"),
                                   load_profile("zysternenmodule"))
        bridge._on_connect(client, None, None, 0)
        client.subscribe.assert_called_once_with([
            ("garden/garden-a/modules/cistern/input/air_temperature", 1),
            ("garden/garden-a/modules/cistern/input/level_mm", 1),
            ("garden/garden-a/modules/cistern/input/node_configuration", 1),
            ("garden/garden-a/modules/cistern/input/water_temperature", 1),
        ])
        self.assertNotIn("poolmodule", str(bridge.profile))

    def test_invalid_module_identity_is_rejected(self):
        with self.assertRaises(ValueError):
            module_root("garden/a", "node")


if __name__ == "__main__":
    unittest.main()
