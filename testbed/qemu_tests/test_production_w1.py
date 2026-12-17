"""Optional production-firmware test for multi-device DS18B20/QMP inputs."""

import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
QEMU_REPO = ROOT.parent / "zephyr_gartennode_qemu"
sys.path.insert(0, str(ROOT / "testbed/qemu_support"))
from environment_bridge import QMPClient, load_profile
from udp_can_protocol import CanFrame, decode, encode

QEMU = Path(os.environ.get("QEMU_SYSTEM_ARM", QEMU_REPO / "build/qemu-system-arm"))
FIRMWARE = os.environ.get("GARTENNODE_FIRMWARE")
BOOT_VECTOR_OFFSET = os.environ.get("GARTENNODE_BOOT_VECTOR_OFFSET", "0x10400")
NODE_ID = int(os.environ.get("GARTENNODE_NODE_ID", "12"), 0)


class ProductionW1Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not FIRMWARE or not Path(FIRMWARE).is_file() or not QEMU.is_file():
            raise unittest.SkipTest("set GARTENNODE_FIRMWARE to enable this test")

    def test_temperature_input_enable_updates_sdo_measurements(self):
        profile = load_profile("zysternenmodule")
        with tempfile.TemporaryDirectory(prefix="gn-w1-", dir="/tmp") as temp:
            flash = Path(temp) / "w25q128.img"
            flash.write_bytes(b"\xff" * (16 * 1024 * 1024))
            qmp_path = str(Path(temp) / "qmp.sock")
            can_peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            can_peer.bind(("127.0.0.1", 0))
            probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            probe.bind(("127.0.0.1", 0))
            local_port = probe.getsockname()[1]
            probe.close()
            qemu = subprocess.Popen(
                [
                    str(QEMU),
                    "-M",
                    f"gartennode,canbus=bus0,boot-vector-offset={BOOT_VECTOR_OFFSET},"
                    "w1-gpio-pin=6",
                    "-object",
                    "can-bus,id=bus0",
                    "-object",
                    f"can-host-udp,id=udp0,canbus=bus0,host=127.0.0.1,"
                    f"port={can_peer.getsockname()[1]},local-port={local_port}",
                    "-drive",
                    f"if=pflash,index=0,format=raw,file={flash}",
                    "-kernel",
                    FIRMWARE,
                    "-nographic",
                    "-qmp",
                    f"unix:{qmp_path},server=on,wait=off",
                    "-S",
                    "-icount",
                    "shift=0,sleep=off",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            qmp = None
            try:
                deadline = time.monotonic() + 5
                while not Path(qmp_path).exists() and time.monotonic() < deadline:
                    if qemu.poll() is not None:
                        self.fail(f"QEMU exited: {qemu.stdout.read().decode(errors='replace')}")
                    time.sleep(0.01)
                self.assertTrue(Path(qmp_path).exists(), "QMP socket did not appear")
                qmp = QMPClient(qmp_path)
                for index, sensor in enumerate(profile["onewire"]["sensors"]):
                    qmp.set_property(
                        "/machine/soc/w1", f"rom-id-{index}", int(sensor["rom"], 16)
                    )
                    qmp.set_property(
                        "/machine/soc/w1",
                        f"temperature-milli-c-{index}",
                        round(sensor["initial_c"] * 1000),
                    )
                qmp.set_property(
                    "/machine/soc/hcsr04", "distance-mm", 1710
                )
                qmp.execute("cont")
                time.sleep(5)
                self._wait_for_bootup(can_peer)
                self._sdo_download(can_peer, local_port, 0x2115, 0, 1, 1)
                for index, sensor in enumerate(profile["onewire"]["sensors"]):
                    value = self._sdo_upload_float(
                        can_peer, local_port, 0x2119, index + 1
                    )
                    self.assertAlmostEqual(value, sensor["initial_c"], delta=0.06)

                # Disable via the sensor-enable CO_OD object. A changed QMP
                # input must not reach the measurement until the sensor is
                # enabled again.
                self._sdo_download(can_peer, local_port, 0x2115, 0, 0, 1)
                # Let any in-flight conversion drain before recording the
                # value that must remain stable while the sensor is disabled.
                time.sleep(0.35)
                initial = self._sdo_upload_float(can_peer, local_port, 0x2119, 1)
                qmp.set_property(
                    "/machine/soc/w1", "temperature-milli-c-0", 30250
                )
                time.sleep(0.35)
                self.assertAlmostEqual(
                    self._sdo_upload_float(can_peer, local_port, 0x2119, 1),
                    initial,
                    delta=0.06,
                )
                self._sdo_download(can_peer, local_port, 0x2115, 0, 1, 1)
                deadline = time.monotonic() + 5
                while time.monotonic() < deadline:
                    value = self._sdo_upload_float(
                        can_peer, local_port, 0x2119, 1
                    )
                    if abs(value - 30.25) < 0.06:
                        break
                self.assertAlmostEqual(value, 30.25, delta=0.06)

                boundary_temperatures = (-55.0, 125.0)
                for index, temperature in enumerate(boundary_temperatures):
                    qmp.set_property(
                        "/machine/soc/w1",
                        f"temperature-milli-c-{index}",
                        int(temperature * 1000),
                    )
                for index, expected in enumerate(boundary_temperatures):
                    deadline = time.monotonic() + 5
                    while time.monotonic() < deadline:
                        value = self._sdo_upload_float(
                            can_peer, local_port, 0x2119, index + 1
                        )
                        if abs(value - expected) < 0.06:
                            break
                    self.assertAlmostEqual(value, expected, delta=0.06)
                qmp.close()
                qemu.terminate()
                output, _ = qemu.communicate(timeout=3)
                log = output.decode(errors="replace")
                self.assertNotIn("HC_SR04: Echo signal was not received", log)
                self.assertIn("Starting DS18B20 discovery", log)
                self.assertIn("Found DS18B20 sensor", log)
            except Exception as exc:
                if qmp is not None:
                    qmp.close()
                    qmp = None
                if qemu.poll() is None:
                    qemu.terminate()
                output, _ = qemu.communicate(timeout=3)
                self.fail(f"{exc}\nQEMU output:\n{output.decode(errors='replace')}")
            finally:
                if qmp is not None:
                    qmp.close()
                if qemu.poll() is None:
                    qemu.terminate()
                    try:
                        qemu.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        qemu.kill()
                        qemu.wait()
                if qemu.stdout is not None:
                    qemu.stdout.close()
                can_peer.close()

    def _sdo_upload_float(
        self, peer, local_port, index, subindex, *, allow_zero=False, timeout=10
    ):
        request = bytes((0x40,)) + index.to_bytes(2, "little") + bytes((subindex,))
        packet = encode(CanFrame(0x600 + NODE_ID, 8, 0, request.ljust(8, b"\0")))
        deadline = time.monotonic() + timeout
        received = []
        while time.monotonic() < deadline:
            peer.sendto(packet, ("127.0.0.1", local_port))
            peer.settimeout(0.2)
            try:
                frame = decode(peer.recvfrom(128)[0])
            except socket.timeout:
                continue
            received.append((hex(frame.can_id), frame.dlc, frame.data.hex()))
            if frame.can_id != 0x580 + NODE_ID or frame.dlc != 8:
                continue
            if frame.data[1:4] != index.to_bytes(2, "little") + bytes((subindex,)):
                continue
            if frame.data[0] == 0x80:
                abort = int.from_bytes(frame.data[4:8], "little")
                self.fail(f"SDO abort 0x{abort:08x} at {index:04x}:{subindex:02x}")
            self.assertEqual(frame.data[0], 0x43)
            value = struct.unpack("<f", frame.data[4:8])[0]
            if allow_zero or value != 0.0:
                return value
        self.fail(f"SDO timeout at {index:04x}:{subindex:02x}; received={received[-10:]}")

    def test_missing_temperature_sensor_does_not_block_and_is_rediscovered(self):
        """A missing DS18B20 must not block CANopen and should be retried."""
        profile = load_profile("zysternenmodule")
        sensor = profile["onewire"]["sensors"][0]
        with tempfile.TemporaryDirectory(prefix="gn-w1-missing-", dir="/tmp") as temp:
            flash = Path(temp) / "w25q128.img"
            flash.write_bytes(b"\xff" * (16 * 1024 * 1024))
            qmp_path = str(Path(temp) / "qmp.sock")
            can_peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            can_peer.bind(("127.0.0.1", 0))
            probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            probe.bind(("127.0.0.1", 0))
            local_port = probe.getsockname()[1]
            probe.close()
            qemu = subprocess.Popen(
                [
                    str(QEMU),
                    "-M",
                    f"gartennode,canbus=bus0,boot-vector-offset={BOOT_VECTOR_OFFSET},"
                    "w1-gpio-pin=6",
                    "-object",
                    "can-bus,id=bus0",
                    "-object",
                    f"can-host-udp,id=udp0,canbus=bus0,host=127.0.0.1,"
                    f"port={can_peer.getsockname()[1]},local-port={local_port}",
                    "-drive",
                    f"if=pflash,index=0,format=raw,file={flash}",
                    "-kernel",
                    FIRMWARE,
                    "-nographic",
                    "-qmp",
                    f"unix:{qmp_path},server=on,wait=off",
                    "-S",
                    "-icount",
                    "shift=0,sleep=off",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
            )
            qmp = None
            try:
                deadline = time.monotonic() + 5
                while not Path(qmp_path).exists() and time.monotonic() < deadline:
                    if qemu.poll() is not None:
                        self.fail(
                            f"QEMU exited: {qemu.stdout.read().decode(errors='replace')}"
                        )
                    time.sleep(0.01)
                self.assertTrue(Path(qmp_path).exists(), "QMP socket did not appear")
                qmp = QMPClient(qmp_path)
                # Leave the QEMU 1-Wire bus empty through boot and a retry.
                qmp.execute("cont")
                self._wait_for_bootup(can_peer)
                self._sdo_download(can_peer, local_port, 0x2115, 0, 1, 1)
                self.assertEqual(
                    self._sdo_upload_float(
                        can_peer, local_port, 0x2119, 1, allow_zero=True
                    ),
                    0.0,
                )
                time.sleep(5.5)
                # CANopen remains responsive and measurements remain unchanged
                # while temperature discovery sees no devices.
                self.assertEqual(
                    self._sdo_upload_float(
                        can_peer, local_port, 0x2119, 1, allow_zero=True
                    ),
                    0.0,
                )
                # Add one DS18B20 after the absent-device retry. The worker must
                # discover it without rebooting or blocking the CANopen loop.
                qmp.set_property(
                    "/machine/soc/w1", "rom-id-0", int(sensor["rom"], 16)
                )
                qmp.set_property(
                    "/machine/soc/w1",
                    "temperature-milli-c-0",
                    round(sensor["initial_c"] * 1000),
                )
                value = self._sdo_upload_float(
                    can_peer, local_port, 0x2119, 1, timeout=15
                )
                self.assertAlmostEqual(value, sensor["initial_c"], delta=0.06)
                qemu.terminate()
                output, _ = qemu.communicate(timeout=3)
                log = output.decode(errors="replace")
                self.assertNotIn("messages dropped", log)
                self.assertIn("Starting DS18B20 discovery", log)
                self.assertIn("Found DS18B20 sensor", log)
            except Exception as exc:
                if qmp is not None:
                    qmp.close()
                    qmp = None
                if qemu.poll() is None:
                    qemu.terminate()
                output, _ = qemu.communicate(timeout=3)
                self.fail(f"{exc}\nQEMU output:\n{output.decode(errors='replace')}")
            finally:
                if qmp is not None:
                    qmp.close()
                if qemu.poll() is None:
                    qemu.terminate()
                    try:
                        qemu.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        qemu.kill()
                        qemu.wait()
                if qemu.stdout is not None:
                    qemu.stdout.close()
                can_peer.close()

    def _sdo_download(self, peer, local_port, index, subindex, value, size):
        command = {1: 0x2F, 2: 0x2B, 4: 0x23}[size]
        request = bytes((command,)) + index.to_bytes(2, "little") + bytes((subindex,))
        request += value.to_bytes(size, "little")
        packet = encode(CanFrame(0x600 + NODE_ID, 8, 0, request.ljust(8, b"\0")))
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            peer.sendto(packet, ("127.0.0.1", local_port))
            peer.settimeout(0.2)
            try:
                frame = decode(peer.recvfrom(128)[0])
            except socket.timeout:
                continue
            if frame.can_id != 0x580 + NODE_ID or frame.dlc != 8:
                continue
            if frame.data[1:4] != index.to_bytes(2, "little") + bytes((subindex,)):
                continue
            if frame.data[0] == 0x80:
                abort = int.from_bytes(frame.data[4:8], "little")
                self.fail(f"SDO download abort 0x{abort:08x} at {index:04x}:{subindex:02x}")
            self.assertEqual(frame.data[0], 0x60)
            return
        self.fail(f"SDO download timeout at {index:04x}:{subindex:02x}")

    def _wait_for_bootup(self, peer):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            peer.settimeout(0.2)
            try:
                frame = decode(peer.recvfrom(128)[0])
            except socket.timeout:
                continue
            if frame.can_id == 0x700 + NODE_ID and frame.data == b"\0":
                return
        self.fail("CANopen boot-up frame was not observed")


if __name__ == "__main__":
    unittest.main()
