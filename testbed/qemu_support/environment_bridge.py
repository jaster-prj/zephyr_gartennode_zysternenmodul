#!/usr/bin/env python3
"""Bridge module-scoped MQTT sensors and actors to QEMU over a local QMP socket."""

from __future__ import annotations

import json
import logging
import os
import queue
import re
import socket
import threading
from pathlib import Path
from typing import Any

LOG = logging.getLogger("gartennode-environment-bridge")


def module_root(garden_id: str, module_id: str) -> str:
    for value, name in ((garden_id, "GARDEN_ID"), (module_id, "MODULE_ID")):
        if not value or any(c not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-" for c in value):
            raise ValueError(f"{name} must contain only letters, digits, '_' or '-'")
    return f"garden/{garden_id}/modules/{module_id}"


def load_profile(name: str) -> dict[str, Any]:
    if not name or not name.replace("-", "").replace("_", "").isalnum():
        raise ValueError("profile name must contain only letters, digits, '_' or '-'")
    path = Path(__file__).resolve().parent / "profiles" / f"{name}.json"
    profile = json.loads(path.read_text(encoding="utf-8"))
    if profile.get("name") != name or not isinstance(profile.get("gpio_outputs"), dict):
        raise ValueError(f"invalid GartenNode module profile: {path}")
    return profile


def _dallas_crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        for _ in range(8):
            mix = (crc ^ byte) & 1
            crc >>= 1
            if mix:
                crc ^= 0x8C
            byte >>= 1
    return crc


class QMPClient:
    """Small synchronous QMP client; used only by the bridge's main thread."""

    def __init__(self, path: str):
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.socket.settimeout(3)
        self.socket.connect(path)
        self.reader = self.socket.makefile("r", encoding="utf-8")
        self._read_object()  # greeting
        self.execute("qmp_capabilities")

    def _read_object(self) -> dict[str, Any]:
        while True:
            value = json.loads(self.reader.readline())
            if "event" not in value:
                return value

    def execute(self, command: str, arguments: dict[str, Any] | None = None) -> Any:
        request: dict[str, Any] = {"execute": command}
        if arguments is not None:
            request["arguments"] = arguments
        self.socket.sendall((json.dumps(request) + "\r\n").encode())
        response = self._read_object()
        if "error" in response:
            raise RuntimeError(f"QMP {command}: {response['error']}")
        return response.get("return")

    def set_property(self, path: str, name: str, value: Any) -> None:
        self.execute("qom-set", {"path": path, "property": name, "value": value})

    def get_property(self, path: str, name: str) -> Any:
        return self.execute("qom-get", {"path": path, "property": name})

    def close(self) -> None:
        self.reader.close()
        self.socket.close()


class EnvironmentBridge:
    """MQTT callbacks enqueue sensor updates; the main loop performs QMP I/O."""

    def __init__(self, client: Any, qmp: Any, root: str,
                 profile: dict[str, Any] | None = None):
        self.client = client
        self.qmp = qmp
        self.root = root
        self.profile = profile or {}
        self.input_prefix = f"{root}/input/"
        self.input_topics = {
            f"{self.input_prefix}{name}"
            for name in self.profile.get("mqtt_inputs", ["ph", "orp", "pressure"])
        }
        self.pending: queue.SimpleQueue[tuple[str, bytes]] = queue.SimpleQueue()
        self.lock = threading.Lock()
        self.gpio_values: dict[str, tuple[int, int]] = {}
        self.temperature_sensors = {
            str(sensor["role"]): (
                int(sensor.get("qemu_index", index)), sensor
            )
            for index, sensor in enumerate(
                self.profile.get("onewire", {}).get("sensors", [])
            )
        }
        client.on_connect = self._on_connect
        client.on_message = self._on_message

    def configure_devices(self) -> None:
        """Load the module's DS18B20 ROMs and startup temperatures into QEMU."""
        for index, sensor in enumerate(
            self.profile.get("onewire", {}).get("sensors", [])
        ):
            rom = str(sensor["rom"]).removeprefix("0x")
            if not re.fullmatch(r"[0-9a-fA-F]{16}", rom):
                raise ValueError(f"invalid 64-bit DS18B20 ROM ID: {rom!r}")
            rom_value = int(rom, 16)
            if rom_value >> 56 != 0x28:
                raise ValueError(f"ROM ID {rom!r} is not a DS18B20 family-0x28 device")
            if _dallas_crc8(bytes.fromhex(rom)) != 0:
                raise ValueError(f"ROM ID {rom!r} has an invalid Dallas CRC")
            qemu_index = int(sensor.get("qemu_index", index))
            self.qmp.set_property("/machine/soc/w1", f"rom-id-{qemu_index}", rom_value)
            initial_mc = round(float(sensor.get("initial_c", 20.0)) * 1000)
            self.qmp.set_property(
                "/machine/soc/w1",
                f"temperature-milli-c-{qemu_index}",
                initial_mc,
            )

    def _on_connect(self, client: Any, userdata: Any, flags: Any,
                    reason_code: Any, properties: Any = None) -> None:
        del userdata, flags, properties
        if int(getattr(reason_code, "value", reason_code)) != 0:
            LOG.warning("MQTT connection failed: %s", reason_code)
            return
        topics = [(topic, 1) for topic in sorted(self.input_topics)]
        topics = sorted(set(topics + [
            (f"{self.input_prefix}{role}_temperature", 1)
            for role in self.temperature_sensors
        ]))
        client.subscribe(topics)

    def _on_message(self, client: Any, userdata: Any, message: Any) -> None:
        del client, userdata
        if message.topic in self.input_topics:
            self.pending.put((message.topic, bytes(message.payload)))

    def _set_adc(self, topic: str, payload: bytes) -> bool:
        key = topic.removeprefix(self.input_prefix)
        spec = self.profile.get("adc", {}).get(key)
        if spec is None:
            return False
        try:
            value = float(payload.decode("ascii").strip())
            if key == "ph" and not 0 <= value <= 14:
                raise ValueError("pH must be in [0, 14]")
            if key == "pressure" and value < 0:
                raise ValueError("pressure must be non-negative")
            if key == "ph":
                mv = round(spec.get("offset_mv", 0) + value * spec.get("gain_mv_per_unit", 1))
            elif key == "orp":
                mv = round(spec.get("offset_mv", 0) + value * spec.get("gain_milli", 1000) / 1000)
            else:
                # Profile may define a physical transfer; otherwise pressure is
                # treated as a direct millivolt value until calibrated.
                mv = round(spec.get("offset_mv", 0) + value * spec.get("gain_mv_per_unit", 1))
            mv = max(0, min(3300, mv))
        except (UnicodeDecodeError, ValueError, OverflowError) as exc:
            LOG.warning("Ignoring invalid %s value %r: %s", key, payload, exc)
            return False
        controller = spec.get("controller", "adc1")
        channel = int(spec["channel"])
        self.qmp.set_property(f"/machine/soc/{controller}", f"input-mv-{channel}", mv)
        return True

    def process_inputs(self) -> int:
        count = 0
        while True:
            try:
                topic, payload = self.pending.get_nowait()
            except queue.Empty:
                return count
            if topic in self.input_topics and topic.endswith("_temperature"):
                role = topic.removeprefix(self.input_prefix).removesuffix("_temperature")
                sensor_info = self.temperature_sensors.get(role)
                if sensor_info is None:
                    LOG.warning("Ignoring unmapped 1-Wire temperature role %s", role)
                    continue
                index, _sensor = sensor_info
                try:
                    temperature_c = float(payload.decode("ascii").strip())
                    if not -55 <= temperature_c <= 125:
                        raise ValueError("DS18B20 temperature must be in -55..125 C")
                    temperature_mc = round(temperature_c * 1000)
                    self.qmp.set_property(
                        "/machine/soc/w1",
                        f"temperature-milli-c-{index}",
                        temperature_mc,
                    )
                    count += 1
                except (UnicodeDecodeError, ValueError, RuntimeError, OSError) as exc:
                    LOG.warning("Ignoring invalid temperature %r on %s: %s",
                                payload, topic, exc)
                continue
            ultrasonic = self.profile.get("ultrasonic")
            if ultrasonic and topic == f"{self.input_prefix}{ultrasonic['mqtt_input']}":
                try:
                    text = payload.decode("ascii").strip()
                    if not re.fullmatch(r"\d+", text):
                        raise ValueError("distance must be an integer number of millimeters")
                    distance_mm = int(text)
                    minimum = int(ultrasonic.get("min_mm", 0))
                    maximum = int(ultrasonic.get("max_mm", 4000))
                    if not minimum <= distance_mm <= maximum:
                        raise ValueError(
                            f"distance must be in {minimum}..{maximum} mm"
                        )
                    self.qmp.set_property(
                        "/machine/soc/hcsr04", "distance-mm", distance_mm
                    )
                    count += 1
                except (UnicodeDecodeError, ValueError, RuntimeError, OSError) as exc:
                    LOG.warning("Ignoring invalid distance %r on %s: %s",
                                payload, topic, exc)
                continue
            try:
                count += bool(self._set_adc(topic, payload))
            except (OSError, RuntimeError, KeyError, ValueError):
                LOG.exception("Could not apply MQTT sensor input %s", topic)

    @staticmethod
    def _gpio_snapshot(qmp: Any, pin: str) -> tuple[int, int]:
        match = re.fullmatch(r"P([A-K])(\d{1,2})", pin)
        if not match:
            raise ValueError(f"invalid GPIO pin {pin}")
        port, number = match.groups()
        bit = int(number)
        base = f"/machine/soc/gpio{port.lower()}"
        mode = (int(qmp.get_property(base, "mode-state")) >> (bit * 2)) & 3
        output = (int(qmp.get_property(base, "output-state")) >> bit) & 1
        return mode, output

    def poll_outputs(self) -> None:
        for pin, actor in self.profile.get("gpio_outputs", {}).items():
            actor_type = self.profile.get("actor_types", {}).get(actor)
            if actor_type not in ("pump", "valve"):
                continue
            try:
                current = self._gpio_snapshot(self.qmp, pin)
            except (OSError, RuntimeError, ValueError) as exc:
                LOG.warning("Could not read GPIO %s through QMP: %s", pin, exc)
                continue
            with self.lock:
                if self.gpio_values.get(pin) == current:
                    continue
                self.gpio_values[pin] = current
            mode, output = current
            # Firmware actor pins are configured as outputs when mode == 1.
            if mode != 1:
                continue
            payload = ("On" if output else "Off") if actor_type == "pump" else (
                "Open" if output else "Closed"
            )
            self.client.publish(
                f"{self.root}/state/actor/{actor}", payload, qos=1, retain=False
            )

    def serve(self, stop: Any, poll_interval: float = 0.1) -> None:
        while not stop.is_set():
            self.process_inputs()
            self.poll_outputs()
            stop.wait(poll_interval)


def run_from_environment() -> None:
    import paho.mqtt.client as mqtt

    root = module_root(os.environ["GARDEN_ID"], os.environ["MODULE_ID"])
    profile_name = os.environ["GARTENNODE_PROFILE"]
    profile = load_profile(profile_name)
    broker = os.environ.get("MQTT_HOST", "mosquitto")
    broker_port = int(os.environ.get("MQTT_PORT", "1883"))
    qmp_path = os.environ.get("QEMU_QMP_SOCKET", "/run/qemu/gartennode.qmp")
    client = mqtt.Client(
        mqtt.CallbackAPIVersion.VERSION2,
        client_id=os.environ.get(
            "MQTT_CLIENT_ID", f"gartennode-{os.environ['MODULE_ID']}-qemu"
        ),
        clean_session=True,
    )
    client.reconnect_delay_set(min_delay=1, max_delay=30)
    stop = threading.Event()
    qmp = QMPClient(qmp_path)
    bridge = EnvironmentBridge(client, qmp, root, profile)
    try:
        bridge.configure_devices()
        client.connect(broker, broker_port, keepalive=30)
        client.loop_start()
        LOG.info("MQTT/QMP bridge for %s connected to %s", root, qmp_path)
        bridge.serve(stop)
    finally:
        stop.set()
        client.loop_stop()
        client.disconnect()
        qmp.close()


if __name__ == "__main__":
    logging.basicConfig(level=os.environ.get("LOG_LEVEL", "INFO"))
    run_from_environment()
