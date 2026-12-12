"""Forward MQTT environment inputs to the cistern's native-sim UDP endpoint."""

import logging
import math
import os
import socket
import threading
import time
from typing import Any

LOG = logging.getLogger("cistern-test-companion")
INPUT_KEYS = frozenset({
    "level_mm", "water_temperature", "air_temperature",
})
DEFAULTS = {"level_mm": 800.0}


class NativeSimAdapter:
    """Convert dashboard pressure calibration into native-sim ADC counts."""

    def __init__(
        self,
        client: Any,
        udp_socket: socket.socket,
        simulator_address: tuple[str, int],
        garden_id: str = "garden-1",
        module_id: str = "cistern-1",
    ) -> None:
        self.client = client
        self.udp_socket = udp_socket
        self.simulator_address = simulator_address
        self.input_prefix = f"garden/{garden_id}/modules/{module_id}/input/"
        self.inputs = dict(DEFAULTS)
        self.last_outputs: dict[str, str] = {}
        self.lock = threading.Lock()
        client.on_connect = self.on_connect
        client.on_message = self.on_message

    def on_connect(self, client, _userdata, _flags, reason_code, _properties=None):
        if int(getattr(reason_code, "value", reason_code)) == 0:
            # Re-subscription also replays retained environment values.
            client.subscribe(f"{self.input_prefix}+", qos=1)
            LOG.info("Subscribed to cistern inputs: %s+", self.input_prefix)

    def on_message(self, _client, _userdata, message):
        if not message.topic.startswith(self.input_prefix):
            return
        key = message.topic[len(self.input_prefix):]
        if key not in INPUT_KEYS:
            return
        try:
            value = float(message.payload)
        except (ValueError, TypeError, OverflowError):
            return
        if not math.isfinite(value):
            return
        with self.lock:
            if key in INPUT_KEYS:
                self.inputs[key] = value
        self.tick()

    def tick(self) -> None:
        """Recalculate all cached environment outputs without duplicate frames."""
        try:
            with self.lock:
                packets = [
                    f"{key}={value:.6f}" for key, value in self.inputs.items()
                ]
                for packet in packets:
                    self._send_if_changed(packet)
        except OSError:
            LOG.exception("Could not forward cistern environment model output")

    def _send(self, packet: str) -> None:
        self.udp_socket.sendto(packet.encode("ascii"), self.simulator_address)

    def _send_if_changed(self, packet: str) -> None:
        if self.last_outputs.get(packet.split("=", 1)[0]) == packet:
            return
        self._send(packet)
        self.last_outputs[packet.split("=", 1)[0]] = packet


def run_from_environment() -> None:
    import paho.mqtt.client as mqtt

    garden = os.getenv("GARDEN_ID", "garden-1")
    module = os.getenv("MODULE_ID", "cistern-1")
    host = os.getenv("MQTT_HOST", "mqtt")
    port = int(os.getenv("MQTT_PORT", "1883"))
    simulator = os.getenv("SIMULATOR_HOST", os.getenv("UDP_HOST", "127.0.0.1"))
    simulator_port = int(os.getenv("SIMULATOR_IPC_PORT", os.getenv("UDP_PORT", "46005")))
    client_id = os.getenv("MQTT_CLIENT_ID", "virtual-garden-cistern-input")
    client = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2, client_id=client_id, clean_session=True
    )
    client.reconnect_delay_set(min_delay=1, max_delay=30)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp_socket:
        NativeSimAdapter(
            client, udp_socket, (simulator, simulator_port), garden, module
        )
        stop = threading.Event()
        adapter = NativeSimAdapter(
            client, udp_socket, (simulator, simulator_port), garden, module
        )
        try:
            client.connect(host, port, 60)
            client.loop_start()
            worker = threading.Thread(
                target=_model_tick_loop,
                args=(adapter, stop),
                daemon=True,
            )
            worker.start()
            while not stop.wait(1):
                pass
        except KeyboardInterrupt:
            pass
        finally:
            stop.set()
            client.loop_stop()
            client.disconnect()


def _model_tick_loop(adapter: NativeSimAdapter, stop: threading.Event) -> None:
    while not stop.wait(0.01):
        adapter.tick()


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    run_from_environment()
