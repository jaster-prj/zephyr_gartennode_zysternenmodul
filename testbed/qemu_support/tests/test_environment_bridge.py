import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "testbed/qemu_support"))
from environment_bridge import EnvironmentBridge, load_profile, module_root


class EnvironmentBridgeTests(unittest.TestCase):
    def setUp(self):
        self.client = Mock()
        self.qmp = Mock()
        self.bridge = EnvironmentBridge(
            self.client, self.qmp, module_root("garden-a", "node_1"),
            load_profile("zysternenmodule"),
        )

    def test_mqtt_connection_subscribes_profile_inputs(self):
        self.bridge._on_connect(self.client, None, None, 0)
        self.client.subscribe.assert_called_once_with([
            ("garden/garden-a/modules/node_1/input/air_temperature", 1),
            ("garden/garden-a/modules/node_1/input/distance", 1),
            ("garden/garden-a/modules/node_1/input/pressure", 1),
            ("garden/garden-a/modules/node_1/input/water_temperature", 1),
        ])

    def test_mqtt_pressure_payload_sets_adc_voltage_via_qmp(self):
        message = Mock(topic="garden/garden-a/modules/node_1/input/pressure", payload=b"1800")
        self.bridge._on_message(None, None, message)
        self.assertEqual(self.bridge.process_inputs(), 1)
        self.qmp.set_property.assert_called_once_with(
            "/machine/soc/adc1", "input-mv-8", 1800
        )

    def test_configures_multiple_ds18b20_rom_ids_and_initial_temperatures(self):
        bridge = EnvironmentBridge(
            Mock(), self.qmp, module_root("garden-a", "cistern"),
            load_profile("zysternenmodule"),
        )
        bridge.configure_devices()
        self.assertEqual(self.qmp.set_property.call_count, 4)
        self.qmp.set_property.assert_any_call(
            "/machine/soc/w1", "rom-id-0", 0x2801000000000029
        )
        self.qmp.set_property.assert_any_call(
            "/machine/soc/w1", "rom-id-1", 0x2802000000000070
        )

    def test_temperature_topic_updates_addressed_sensor_value(self):
        bridge = EnvironmentBridge(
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

    def test_distance_topic_sets_hcsr04_distance_in_millimeters(self):
        bridge = EnvironmentBridge(
            self.client, self.qmp, module_root("garden-a", "cistern"),
            load_profile("zysternenmodule"),
        )
        message = Mock(
            topic="garden/garden-a/modules/cistern/input/distance",
            payload=b"1234",
        )
        bridge._on_message(None, None, message)
        self.assertEqual(bridge.process_inputs(), 1)
        self.qmp.set_property.assert_called_once_with(
            "/machine/soc/hcsr04", "distance-mm", 1234
        )

    def test_invalid_distance_is_ignored(self):
        for payload in (b"12.4", b"-1", b"4001", b""):
            self.qmp.reset_mock()
            self.bridge._on_message(
                None, None,
                Mock(topic="garden/garden-a/modules/node_1/input/distance",
                     payload=payload),
            )
            self.assertEqual(self.bridge.process_inputs(), 0)
            self.qmp.set_property.assert_not_called()

    def test_invalid_pressure_does_not_change_adc_input(self):
        message = Mock(topic="garden/garden-a/modules/node_1/input/pressure", payload=b"-1")
        self.bridge._on_message(None, None, message)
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
        self.assertEqual(profile["adc"]["pressure"]["channel"], 8)
        self.assertEqual(profile["ultrasonic"]["model"], "hc-sr04")
        self.assertEqual(len(profile["onewire"]["sensors"]), 2)

    def test_zysternen_profile_subscribes_only_its_sensor_inputs(self):
        client = Mock()
        bridge = EnvironmentBridge(client, Mock(), module_root("garden-a", "cistern"),
                                   load_profile("zysternenmodule"))
        bridge._on_connect(client, None, None, 0)
        client.subscribe.assert_called_once_with([
            ("garden/garden-a/modules/cistern/input/air_temperature", 1),
            ("garden/garden-a/modules/cistern/input/distance", 1),
            ("garden/garden-a/modules/cistern/input/pressure", 1),
            ("garden/garden-a/modules/cistern/input/water_temperature", 1),
        ])
        self.assertNotIn("poolmodule", str(bridge.profile))

    def test_invalid_module_identity_is_rejected(self):
        with self.assertRaises(ValueError):
            module_root("garden/a", "node")


if __name__ == "__main__":
    unittest.main()
