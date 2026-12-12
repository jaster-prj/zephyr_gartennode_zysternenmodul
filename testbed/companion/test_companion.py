import socket
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from companion import NativeSimAdapter, INPUT_KEYS


class CompanionTests(unittest.TestCase):
    def setUp(self):
        self.client = Mock()
        self.udp = Mock()
        self.address = ("127.0.0.1", 46005)
        self.companion = NativeSimAdapter(
            self.client, self.udp, self.address, "garden-test", "cistern-test"
        )
        self.prefix = "garden/garden-test/modules/cistern-test/input/"

    def message(self, key, payload):
        return SimpleNamespace(topic=self.prefix + key, payload=payload)

    def test_subscribes_again_after_reconnect(self):
        for _ in range(2):
            self.client.on_connect(self.client, None, None, SimpleNamespace(value=0))
        self.assertEqual(self.client.subscribe.call_count, 2)
        self.client.subscribe.assert_called_with(self.prefix + "+", qos=1)

    def test_failed_connection_does_not_subscribe(self):
        self.client.on_connect(self.client, None, None, 1)
        self.client.subscribe.assert_not_called()

    def test_preserves_wire_format_for_all_inputs(self):
        for key in INPUT_KEYS:
            self.udp.reset_mock()
            self.client.on_message(None, None, self.message(key, b"18.25"))
            packets = [call.args[0] for call in self.udp.sendto.call_args_list]
            if key in INPUT_KEYS:
                self.assertIn(f"{key}=18.250000".encode(), packets)
            else:
                self.assertNotIn(f"{key}=18.250000".encode(), packets)

    def test_rejects_malformed_and_nonfinite_values(self):
        for payload in [b"", b"invalid", b"\xff", b"NaN", b"inf", b"-inf", b"1e999"]:
            self.client.on_message(None, None, self.message("level_mm", payload))
        self.udp.sendto.assert_not_called()

    def test_only_three_environmental_keys_are_supported(self):
        self.assertEqual(
            INPUT_KEYS,
            frozenset({"level_mm", "water_temperature", "air_temperature"}),
        )
        for key in (
            "pressure_sensor_height",
            "pressure_measurement_range_mm",
            "pressure_zero_voltage",
            "pressure_span_voltage",
            "ultrasonic_height",
            "water_temperature_rom_id",
            "air_temperature_rom_id",
            "pressure",
            "distance",
        ):
            self.client.on_message(None, None, self.message(key, b"18.25"))
        self.udp.sendto.assert_not_called()

    def test_rejects_other_modules_unknown_keys_and_nested_topics(self):
        for topic in [
            "garden/other/modules/cistern-test/input/level_mm",
            "garden/garden-test/modules/other/input/level_mm",
            self.prefix + "unsupported", self.prefix + "nested/level_mm",
        ]:
            self.client.on_message(None, None, SimpleNamespace(topic=topic, payload=b"800"))
        self.udp.sendto.assert_not_called()

    def test_forwards_original_level_for_the_shared_c_model(self):
        self.client.on_message(None, None, self.message("level_mm", b"-10"))
        packets = [call.args[0] for call in self.udp.sendto.call_args_list]
        self.assertEqual(packets, [b"level_mm=-10.000000"])

    def test_udp_roundtrip(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(1)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                companion = NativeSimAdapter(self.client, sender, receiver.getsockname())
                companion.on_message(
                    None, None,
                    SimpleNamespace(
                        topic="garden/garden-1/modules/cistern-1/input/level_mm", payload=b"825"
                    ),
                )
                self.assertEqual(receiver.recvfrom(96)[0], b"level_mm=825.000000")


if __name__ == "__main__":
    unittest.main()
