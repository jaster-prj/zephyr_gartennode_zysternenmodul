"""Optional production-image CANopen-over-UDP smoke test.

Set GARTENNODE_FIRMWARE to a GartenNode Zephyr ELF to enable this test.
"""

import os
from contextlib import contextmanager
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
QEMU_REPO = ROOT.parent / "zephyr_gartennode_qemu"
sys.path.insert(0, str(ROOT / "testbed/qemu_support"))
from udp_can_protocol import CanFrame, decode, encode  # noqa: E402
from environment_bridge import QMPClient  # noqa: E402

QEMU = Path(os.environ.get("QEMU_SYSTEM_ARM", QEMU_REPO / "build/qemu-system-arm"))
FIRMWARE = os.environ.get("GARTENNODE_FIRMWARE")
NODE_ID = int(os.environ.get("GARTENNODE_NODE_ID", "12"), 0)
BOOT_VECTOR_OFFSET = os.environ.get("GARTENNODE_BOOT_VECTOR_OFFSET", "0x10400")


class ProductionCanopenUdpTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not FIRMWARE:
            raise unittest.SkipTest("GARTENNODE_FIRMWARE is not set")
        if not Path(FIRMWARE).is_file():
            raise unittest.SkipTest(f"firmware not found: {FIRMWARE}")
        if not QEMU.is_file():
            raise unittest.SkipTest(f"QEMU binary not found: {QEMU}")

    @contextmanager
    def _running_firmware(self, level_mm=800):
        """Start a clean production ECU with QMP-driven sensor stimuli."""
        with tempfile.TemporaryDirectory(prefix="gn-e2e-", dir="/tmp") as temp:
            flash_path = Path(temp) / "w25q128.img"
            qmp_path = Path(temp) / "qmp.sock"
            flash_path.write_bytes(b"\xff" * (16 * 1024 * 1024))

            peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            peer.bind(("127.0.0.1", 0))
            peer.settimeout(0.1)
            probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            probe.bind(("127.0.0.1", 0))
            local_port = probe.getsockname()[1]
            probe.close()

            qemu = subprocess.Popen(
                [
                    str(QEMU), "-M",
                    f"gartennode,canbus=bus0,boot-vector-offset={BOOT_VECTOR_OFFSET},"
                    "w1-gpio-pin=6",
                    "-object", "can-bus,id=bus0",
                    "-object",
                    "can-host-udp,id=udp0,canbus=bus0,host=127.0.0.1,"
                    f"port={peer.getsockname()[1]},local-port={local_port}",
                    "-drive", f"if=pflash,index=0,format=raw,file={flash_path}",
                    "-kernel", FIRMWARE, "-display", "none", "-serial", "none",
                    "-monitor", "none",
                    "-qmp", f"unix:{qmp_path},server=on,wait=off",
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
            )
            qmp = None
            try:
                deadline = time.monotonic() + 5
                while not qmp_path.exists() and time.monotonic() < deadline:
                    if qemu.poll() is not None:
                        self.fail(f"QEMU exited: {qemu.stderr.read().decode()}")
                    time.sleep(0.01)
                self.assertTrue(qmp_path.exists(), "QMP socket did not appear")
                qmp = QMPClient(str(qmp_path))
                qmp.execute(
                    "object-add",
                    {
                        "qom-type": "gartennode-pressure-sensor",
                        "id": "cistern_pressure",
                    },
                )
                qmp.set_property(
                    "/objects/cistern_pressure",
                    "node-configuration",
                    '{"pressure_sensor_height_mm":20,'
                    '"pressure_measurement_range_mm":3000,'
                    '"pressure_zero_voltage_v":0,'
                    '"pressure_span_voltage_v":3.3}',
                )
                qmp.set_property(
                    "/objects/cistern_pressure", "water-level-mm", level_mm
                )
                self._wait_for_bootup(peer, 5)
                yield peer, local_port, qmp
            finally:
                if qmp is not None:
                    qmp.close()
                qemu.terminate()
                try:
                    qemu.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    qemu.kill()
                    qemu.wait()
                qemu.stderr.close()
                peer.close()

    def test_firmware_sdo_abort_and_eeprom_persistence(self):
        with tempfile.TemporaryDirectory(
            prefix="gn-canopen-", dir="/tmp"
        ) as temp:
            flash_path = Path(temp) / "w25q128.img"
            qmp_path = Path(temp) / "qmp.sock"
            with flash_path.open("wb") as flash:
                flash.write(b"\xff" * (16 * 1024 * 1024))

            peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            peer.bind(("127.0.0.1", 0))
            peer.settimeout(0.1)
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
                    "can-host-udp,id=udp0,canbus=bus0,host=127.0.0.1,"
                    f"port={peer.getsockname()[1]},local-port={local_port}",
                    "-drive",
                    f"if=pflash,index=0,format=raw,file={flash_path}",
                    "-kernel",
                    FIRMWARE,
                    "-display",
                    "none",
                    "-serial",
                    "none",
                    "-monitor",
                    "none",
                    "-qmp",
                    f"unix:{qmp_path},server=on,wait=off",
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
            )
            qmp = None
            try:
                qmp_deadline = time.monotonic() + 5
                while not qmp_path.exists() and time.monotonic() < qmp_deadline:
                    time.sleep(0.01)
                self.assertTrue(qmp_path.exists(), "QMP socket did not appear")
                qmp = QMPClient(str(qmp_path))
                qmp.set_property("/machine/soc/adc1", "input-mv-8", 1500)
                qmp.set_property("/machine/soc/hcsr04", "distance-mm", 1710)

                boot_deadline = time.monotonic() + 5
                saw_bootup = False
                while time.monotonic() < boot_deadline:
                    if qemu.poll() is not None:
                        self.fail(f"QEMU exited: {qemu.stderr.read().decode()}")
                    try:
                        frame = decode(peer.recvfrom(128)[0])
                    except socket.timeout:
                        continue
                    if frame.can_id == 0x700 + NODE_ID and frame.data == b"\0":
                        saw_bootup = True
                        break
                self.assertTrue(saw_bootup, "CANopen boot-up frame was not observed")

                self.assertEqual(self._sdo_upload(peer, local_port, 0x1000, 0, 4), 0)
                self.assertEqual(self._sdo_abort(peer, local_port, 0xFFFF, 0), 0x06020000)

                # Exercise a writable CO_OD calibration value and verify it
                # through a subsequent SDO upload.
                before = self._sdo_upload(peer, local_port, 0x2108, 0, 4)
                written = (before + 17) & 0xFFFFFFFF
                self._sdo_download(peer, local_port, 0x2108, 0, written, 4)
                self.assertEqual(self._sdo_upload(peer, local_port, 0x2108, 0, 4), written)

                # CO_OD EEPROM changes are committed to the SPI NOR-backed
                # settings partition by the application loop.
                time.sleep(1)
                qemu_args = qemu.args
                qmp.close()
                qmp = None
                qemu.terminate()
                qemu.wait(timeout=3)
                qemu.stderr.close()
                peer.setblocking(False)
                while True:
                    try:
                        peer.recvfrom(128)
                    except BlockingIOError:
                        break
                peer.setblocking(True)
                peer.settimeout(0.1)
                qmp_path.unlink(missing_ok=True)

                qemu = subprocess.Popen(
                    qemu_args,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.PIPE,
                )
                qmp_deadline = time.monotonic() + 5
                while not qmp_path.exists() and time.monotonic() < qmp_deadline:
                    time.sleep(0.01)
                self.assertTrue(qmp_path.exists(), "QMP socket did not reappear")
                qmp = QMPClient(str(qmp_path))
                self._wait_for_bootup(peer, 5)
                self.assertEqual(self._sdo_upload(peer, local_port, 0x2108, 0, 4), written)
            finally:
                if qmp is not None:
                    qmp.close()
                qemu.terminate()
                try:
                    qemu.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    qemu.kill()
                    qemu.wait()
                qemu.stderr.close()
                peer.close()

    def test_operational_without_tpdos_with_all_sensors_enabled(self):
        """Exercise all sensor workers in Operational state with TPDOs disabled."""
        with self._running_firmware() as (peer, local_port, _qmp):
            for index in (0x2102, 0x2110, 0x2115):
                self.assertEqual(self._sdo_upload(peer, local_port, index, 0, 1), 0)
            # Disable TPDO1..4 by setting bit 31 of each COB-ID while
            # Pre-operational, then verify the node can enter Operational.
            for tpdo, cob_id in enumerate((0x18C, 0x28C, 0x38C, 0x48C)):
                self._sdo_download(
                    peer, local_port, 0x1800 + tpdo, 1, 0x80000000 | cob_id, 4
                )
                self.assertEqual(
                    self._sdo_upload(peer, local_port, 0x1800 + tpdo, 1, 4),
                    0x80000000 | cob_id,
                )
            for index in (0x2102, 0x2110, 0x2115):
                self._sdo_download(peer, local_port, index, 0, 1, 1)
            self._start_operational(peer, local_port)

            # Keep polling CANopen SDO while allowing sensor threads to run;
            # a reboot or worker crash will stop heartbeats/SDO responses.
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                self._sdo_upload(peer, local_port, 0x2104, 0, 4)
                self._sdo_upload(peer, local_port, 0x2112, 0, 4)
                self._sdo_upload(peer, local_port, 0x2119, 1, 4)
            self._wait_for_heartbeat_state(peer, 0x05, 2)

    def test_pressure_input_enable_updates_measurement_sdo_and_tpdo(self):
        """Check pressure sensor enable and ADC input through SDO and TPDO1."""
        with self._running_firmware() as (peer, local_port, qmp):
            self._start_operational(peer, local_port)
            self.assertEqual(
                qmp.get_property("/machine/soc/hcsr04", "distance-mm"),
                1800,
            )
            self._sdo_download(peer, local_port, 0x2102, 0, 1, 1)

            raw, distance = self._wait_for_pressure_result(peer, local_port)
            self._assert_pressure_tpdo(peer, raw, distance)

            # Disabled acquisition keeps the last measurement despite an
            # input change; re-enabling resumes measurement updates.
            self._sdo_download(peer, local_port, 0x2102, 0, 0, 1)
            qmp.set_property("/machine/soc/adc1", "input-mv-8", 2000)
            time.sleep(0.35)
            self.assertEqual(
                self._sdo_upload(peer, local_port, 0x2104, 0, 4), raw
            )
            self._sdo_download(peer, local_port, 0x2102, 0, 1, 1)

            raw_high, pressure_high = self._wait_for_pressure_result(
                peer, local_port, previous_raw=raw
            )
            self.assertGreater(raw_high, raw)
            self.assertNotEqual(pressure_high, distance)
            self._assert_pressure_tpdo(peer, raw_high, pressure_high)

            # ADC endpoints: zero is unavailable; full scale saturates to the
            # module's default measurement range.
            qmp.set_property("/machine/soc/adc1", "input-mv-8", 0)
            self._wait_for_sdo_equal(peer, local_port, 0x2104, 0)
            self._wait_for_sdo_equal(peer, local_port, 0x2109, 0xFFFFFFFF)
            qmp.set_property("/machine/soc/adc1", "input-mv-8", 3300)
            raw_full, distance_full = self._wait_for_pressure_result(
                peer, local_port, previous_raw=0
            )
            self.assertGreaterEqual(raw_full, 4090)
            self.assertEqual(
                distance_full,
                self._pressure_distance(raw_full, 3000, 0, 3300, 0),
            )
            self._assert_pressure_tpdo(peer, raw_full, distance_full)

    def test_pressure_eeprom_calibration_recalculates_distance(self):
        """Change EEPROM pressure calibration while keeping ADC input fixed."""
        with self._running_firmware() as (peer, local_port, _qmp):
            self._start_operational(peer, local_port)
            for index, value in (
                (0x2105, 5000), (0x2106, 500), (0x2107, 2500),
                (0x2108, 100),
            ):
                self._sdo_download(peer, local_port, index, 0, value, 4)
            self._sdo_download(peer, local_port, 0x2102, 0, 1, 1)

            raw, _ = self._wait_for_pressure_result(peer, local_port)
            pressure = self._pressure_distance(raw, 5000, 500, 2500, 100)
            self._assert_pressure_tpdo(peer, raw, pressure)
            calibrations = (
                (0x2106, 700, 5000, 700, 2500, 100),
                (0x2107, 3000, 5000, 700, 3000, 100),
                (0x2108, 700, 5000, 700, 3000, 700),
            )
            for index, value, range_mm, zero_mv, span_mv, offset_mm in calibrations:
                self._sdo_download(peer, local_port, index, 0, value, 4)
                expected = self._pressure_distance(
                    raw, range_mm, zero_mv, span_mv, offset_mm
                )
                next_raw, next_pressure = self._wait_for_pressure_result(
                    peer, local_port, expected_raw=raw,
                    expected_distance=expected,
                )
                self.assertEqual(next_raw, raw)
                self.assertEqual(next_pressure, expected)
                self.assertNotEqual(next_pressure, pressure)
                self._assert_pressure_tpdo(peer, raw, expected)
                pressure = next_pressure

            # ZERO == SPAN is invalid and returns the unavailable sentinel.
            self._sdo_download(peer, local_port, 0x2107, 0, 700, 4)
            self._wait_for_sdo_equal(peer, local_port, 0x2109, 0xFFFFFFFF)

    def test_ultrasonic_input_enable_updates_measurement_sdo_and_tpdo(self):
        """Check ultrasonic enable and target input through SDO and TPDO2."""
        with self._running_firmware() as (peer, local_port, qmp):
            self._start_operational(peer, local_port)
            self._sdo_download(peer, local_port, 0x2110, 0, 1, 1)
            measurement, distance = self._wait_for_ultrasonic_result(
                peer, local_port, expected_offset=0
            )
            self.assertGreater(measurement, 0)
            self.assertEqual(distance, 0)
            self._assert_ultrasonic_tpdo(peer, measurement, distance, 0)

            # Let any in-flight conversion drain after disabling, then use its
            # final reading as the baseline for the disabled interval.
            self._sdo_download(peer, local_port, 0x2110, 0, 0, 1)
            time.sleep(0.35)
            frozen_measurement = self._sdo_upload(
                peer, local_port, 0x2112, 0, 4
            )
            qmp.set_property("/machine/soc/hcsr04", "distance-mm", 1200)
            time.sleep(0.35)
            self.assertEqual(
                self._sdo_upload(peer, local_port, 0x2112, 0, 4),
                frozen_measurement,
            )
            self._sdo_download(peer, local_port, 0x2110, 0, 1, 1)
            near_measurement, near_distance = self._wait_for_ultrasonic_result(
                peer, local_port, expected_measurement=1200, expected_offset=0,
            )
            self.assertGreater(abs(near_measurement - frozen_measurement), 200)
            self.assertEqual(near_distance, 0)

            tpdo_measurement, tpdo_distance = self._wait_ultrasonic_tpdo(
                peer, 0, previous_measurement=frozen_measurement
            )
            self.assertGreater(abs(tpdo_measurement - frozen_measurement), 200)
            self.assertEqual(tpdo_distance, 0)

            # A no-echo failure leaves the last successful measurement intact.
            qmp.set_property("/machine/soc/hcsr04", "distance-mm", 0)
            time.sleep(1)
            self.assertFalse(qmp.get_property("/machine/soc/hcsr04", "echo-high"))
            no_echo_measurement = self._sdo_upload(peer, local_port, 0x2112, 0, 4)
            no_echo_distance = self._sdo_upload(peer, local_port, 0x2114, 0, 4)
            time.sleep(1)
            self.assertEqual(
                self._sdo_upload(peer, local_port, 0x2112, 0, 4),
                no_echo_measurement,
            )
            self.assertEqual(
                self._sdo_upload(peer, local_port, 0x2114, 0, 4),
                no_echo_distance,
            )

    def test_node_starts_preoperational_until_nmt_start(self):
        """Do not transmit PDOs at startup before an NMT start command."""
        with self._running_firmware() as (peer, local_port, _qmp):
            self._wait_for_heartbeat_state(peer, 0x7F, 2)

            deadline = time.monotonic() + 0.3
            while time.monotonic() < deadline:
                peer.settimeout(min(0.1, deadline - time.monotonic()))
                try:
                    frame = decode(peer.recvfrom(128)[0])
                except socket.timeout:
                    continue
                self.assertNotIn(
                    frame.can_id, (0x180 + NODE_ID, 0x280 + NODE_ID, 0x380 + NODE_ID),
                    "TPDO was sent while the node was Pre-operational",
                )

            self._start_operational(peer, local_port)

    def test_ultrasonic_eeprom_offset_recalculates_distance(self):
        """Change ultrasonic EEPROM offset with a fixed target distance."""
        with self._running_firmware(level_mm=1400) as (
            peer, local_port, _qmp
        ):
            self._start_operational(peer, local_port)
            self._sdo_download(peer, local_port, 0x2110, 0, 1, 1)
            measurement, distance = self._wait_for_ultrasonic_result(
                peer, local_port, expected_offset=0
            )
            self.assertGreater(measurement, 0)
            self.assertEqual(distance, 0)
            self._assert_ultrasonic_tpdo(peer, measurement, distance, 0)

            # The virtual target remains fixed. EEPROM offset alone must change
            # derived distance without materially changing sensor measurement.
            self._sdo_download(peer, local_port, 0x2113, 0, 2500, 4)
            offset_measurement, offset_distance = self._wait_for_ultrasonic_result(
                peer, local_port, expected_offset=2500
            )
            self.assertLessEqual(abs(offset_measurement - measurement), 650)
            self.assertEqual(
                offset_distance, max(0, 2500 - offset_measurement)
            )
            self.assertGreater(offset_distance, distance)
            tpdo_measurement, tpdo_distance = self._wait_ultrasonic_tpdo(
                peer, 2500, near_measurement=measurement
            )
            self.assertEqual(tpdo_distance, max(0, 2500 - tpdo_measurement))

            # Offset below measurement is clamped to zero.
            self._sdo_download(peer, local_port, 0x2113, 0, 100, 4)
            floor_measurement, floor_distance = self._wait_for_ultrasonic_result(
                peer, local_port, expected_measurement=measurement,
                expected_distance=0, expected_offset=100,
            )
            self.assertLessEqual(abs(floor_measurement - measurement), 300)
            self.assertEqual(floor_distance, 0)
            tpdo_measurement, tpdo_distance = self._wait_ultrasonic_tpdo(
                peer, 100, near_measurement=measurement
            )
            self.assertEqual(tpdo_distance, 0)

    @staticmethod
    def _pressure_distance(raw, range_mm, zero_mv, span_mv, offset_mm):
        if raw == 0 or span_mv <= zero_mv or range_mm == 0:
            return 0xFFFFFFFF
        voltage_mv = raw * 3300 // 4096
        measured_mv = max(0, voltage_mv - zero_mv)
        measured_mv = min(measured_mv, span_mv - zero_mv)
        return offset_mm + measured_mv * range_mm // (span_mv - zero_mv)

    def _wait_for_sdo_equal(self, peer, local_port, index, expected, timeout=4):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            value = self._sdo_upload(peer, local_port, index, 0, 4)
            if value == expected:
                return value
        self.fail(f"SDO 0x{index:04x} did not reach {expected}; last value={value}")

    def _wait_for_pressure_result(self, peer, local_port, previous_raw=None,
                                  expected_raw=None, expected_distance=None,
                                  timeout=4):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            raw = self._sdo_upload(peer, local_port, 0x2104, 0, 4)
            distance = self._sdo_upload(peer, local_port, 0x2109, 0, 4)
            if expected_raw is not None and raw != expected_raw:
                continue
            if expected_distance is not None and distance != expected_distance:
                continue
            if previous_raw is not None and raw == previous_raw:
                continue
            if raw > 0 and distance != 0xFFFFFFFF:
                return raw, distance
        self.fail(f"pressure result did not converge: raw={raw}, distance={distance}")

    def _wait_for_ultrasonic_result(self, peer, local_port,
                                    previous_measurement=None,
                                    expected_measurement=None,
                                    expected_distance=None, expected_offset=None,
                                    timeout=4):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            measurement = self._sdo_upload(peer, local_port, 0x2112, 0, 4)
            distance = self._sdo_upload(peer, local_port, 0x2114, 0, 4)
            if expected_measurement is not None and abs(
                measurement - expected_measurement
            ) > 300:
                continue
            if expected_distance is not None and distance != expected_distance:
                continue
            if expected_offset is not None and distance != max(0, expected_offset - measurement):
                continue
            if previous_measurement is not None and measurement == previous_measurement:
                continue
            if measurement > 0:
                return measurement, distance
        self.fail(f"ultrasonic result did not converge: measurement={measurement}, distance={distance}")

    def _assert_pressure_tpdo(self, peer, raw, distance, timeout=3):
        self._assert_tpdo_payload(peer, 0x180 + NODE_ID, raw, distance, timeout)

    def _assert_ultrasonic_tpdo(self, peer, measurement, distance, offset_mm):
        self.assertEqual(distance, max(0, offset_mm - measurement))
        tpdo_measurement, tpdo_distance = self._wait_ultrasonic_tpdo(
            peer, offset_mm, near_measurement=measurement
        )
        self.assertLessEqual(abs(tpdo_measurement - measurement), 300)
        self.assertEqual(tpdo_distance, max(0, offset_mm - tpdo_measurement))

    def _wait_ultrasonic_tpdo(self, peer, offset_mm, near_measurement=None,
                              previous_measurement=None, timeout=4):
        deadline = time.monotonic() + timeout
        can_id = 0x280 + NODE_ID
        observed = []
        while time.monotonic() < deadline:
            peer.settimeout(min(0.2, max(0.01, deadline - time.monotonic())))
            try:
                frame = decode(peer.recvfrom(128)[0])
            except socket.timeout:
                continue
            if frame.can_id != can_id or frame.dlc != 8:
                continue
            measurement = int.from_bytes(frame.data[:4], "little")
            distance = int.from_bytes(frame.data[4:], "little")
            observed.append((measurement, distance))
            if distance != max(0, offset_mm - measurement):
                continue
            if near_measurement is not None and abs(measurement - near_measurement) > 300:
                continue
            if previous_measurement is not None and abs(measurement - previous_measurement) <= 200:
                continue
            return measurement, distance
        self.fail(
            f"TPDO 0x{can_id:03x} did not reflect offset {offset_mm} "
            f"and sensor transition in {timeout}s; observed={observed[-8:]}"
        )

    def _assert_tpdo_payload(self, peer, can_id, first, second, timeout):
        deadline = time.monotonic() + timeout
        expected = first.to_bytes(4, "little") + second.to_bytes(4, "little")
        observed = []
        while time.monotonic() < deadline:
            peer.settimeout(min(0.2, max(0.01, deadline - time.monotonic())))
            try:
                frame = decode(peer.recvfrom(128)[0])
            except socket.timeout:
                continue
            if frame.can_id in (0x18C, 0x28C, 0x38C, 0x70C):
                observed.append((hex(frame.can_id), frame.data.hex()))
            if frame.can_id == can_id and frame.dlc == 8 and frame.data == expected:
                return
        self.fail(
            f"TPDO 0x{can_id:03x} did not carry "
            f"{first}/{second} within {timeout}s; observed={observed[-8:]}"
        )

    def _sdo_exchange(self, peer, local_port, index, subindex, request, expected_command):
        peer.settimeout(0.1)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            peer.sendto(
                encode(CanFrame(0x600 + NODE_ID, 8, 0, request.ljust(8, b"\0"))),
                ("127.0.0.1", local_port),
            )
            attempt_deadline = min(deadline, time.monotonic() + 0.3)
            while time.monotonic() < attempt_deadline:
                try:
                    frame = decode(peer.recvfrom(128)[0])
                except socket.timeout:
                    continue
                if frame.can_id != 0x580 + NODE_ID or frame.dlc != 8:
                    continue
                if frame.data[1:3] != index.to_bytes(2, "little") \
                        or frame.data[3] != subindex:
                    continue
                if frame.data[0] == 0x80 and expected_command == 0x80:
                    return frame.data
                if frame.data[0] == 0x80:
                    abort = int.from_bytes(frame.data[4:8], "little")
                    self.fail(f"SDO abort 0x{abort:08x} at {index:04x}:{subindex:02x}")
                if expected_command == 0x40 and frame.data[0] & 0xE0 != 0x40:
                    continue
                if expected_command != 0x40 and frame.data[0] != expected_command:
                    continue
                return frame.data
        self.fail(f"SDO timeout at {index:04x}:{subindex:02x}")

    def _sdo_upload(self, peer, local_port, index, subindex, size):
        response = self._sdo_exchange(
            peer, local_port, index, subindex,
            bytes((0x40,)) + index.to_bytes(2, "little") + bytes((subindex,)),
            0x40,
        )
        self.assertEqual(response[0] & 0xE0, 0x40)
        self.assertTrue(response[0] & 0x02)
        indicated_size = 4 - ((response[0] >> 2) & 0x03) if response[0] & 1 else 4
        self.assertEqual(indicated_size, size)
        return int.from_bytes(response[4:4 + size], "little")

    def _sdo_download(self, peer, local_port, index, subindex, value, size):
        command = {1: 0x2F, 2: 0x2B, 4: 0x23}[size]
        request = bytes((command,)) + index.to_bytes(2, "little") + bytes((subindex,))
        request += value.to_bytes(size, "little")
        response = self._sdo_exchange(
            peer, local_port, index, subindex, request, expected_command=0x60
        )
        self.assertEqual(response[0], 0x60)

    def _sdo_abort(self, peer, local_port, index, subindex):
        response = self._sdo_exchange(
            peer,
            local_port,
            index,
            subindex,
            bytes((0x40,)) + index.to_bytes(2, "little") + bytes((subindex,)),
            expected_command=0x80,
        )
        return int.from_bytes(response[4:8], "little")

    def _wait_for_bootup(self, peer, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            peer.settimeout(min(0.2, deadline - time.monotonic()))
            try:
                frame = decode(peer.recvfrom(128)[0])
            except socket.timeout:
                continue
            if frame.can_id == 0x700 + NODE_ID and frame.data == b"\0":
                return
        self.fail("CANopen boot-up frame was not observed after reset")

    def _wait_for_heartbeat_state(self, peer, state, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            peer.settimeout(min(0.2, deadline - time.monotonic()))
            try:
                frame = decode(peer.recvfrom(128)[0])
            except socket.timeout:
                continue
            if frame.can_id == 0x700 + NODE_ID and frame.data == bytes((state,)):
                return
        self.fail(f"CANopen heartbeat state 0x{state:02x} was not observed")

    def _start_operational(self, peer, local_port):
        nmt_start = CanFrame(0, 2, 0, bytes((0x01, NODE_ID)))
        peer.sendto(encode(nmt_start), ("127.0.0.1", local_port))
        self._wait_for_heartbeat_state(peer, 0x05, 2)


if __name__ == "__main__":
    unittest.main()
