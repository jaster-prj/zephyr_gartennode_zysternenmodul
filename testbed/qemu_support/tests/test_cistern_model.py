import ctypes
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
MODEL_DIR = ROOT / "testbed/cistern_model"


class CisternModelConfig(ctypes.Structure):
    _fields_ = [
        ("minimum_level_mm", ctypes.c_double),
        ("maximum_level_mm", ctypes.c_double),
        ("pressure_sensor_height_mm", ctypes.c_double),
        ("pressure_measurement_range_mm", ctypes.c_double),
        ("pressure_zero_voltage_v", ctypes.c_double),
        ("pressure_span_voltage_v", ctypes.c_double),
        ("ultrasonic_sensor_height_mm", ctypes.c_double),
        ("ultrasonic_min_distance_mm", ctypes.c_double),
        ("ultrasonic_max_distance_mm", ctypes.c_double),
        ("adc_reference_voltage_mv", ctypes.c_double),
        ("adc_max_raw", ctypes.c_double),
    ]


class CisternModelOutput(ctypes.Structure):
    _fields_ = [
        ("level_mm", ctypes.c_double),
        ("pressure_voltage_v", ctypes.c_double),
        ("pressure_voltage_mv", ctypes.c_int32),
        ("pressure_adc_raw", ctypes.c_uint32),
        ("ultrasonic_distance_mm", ctypes.c_int32),
    ]


class CisternModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp_dir = tempfile.TemporaryDirectory(prefix="cistern-model-")
        library = Path(cls.temp_dir.name) / "libcistern_model.so"
        subprocess.run(
            [
                "cc", "-std=c99", "-Wall", "-Wextra", "-Werror",
                "-shared", "-fPIC",
                str(MODEL_DIR / "cistern_model.c"),
                "-lm", "-o", str(library),
            ],
            check=True,
        )
        cls.model = ctypes.CDLL(str(library))
        cls.model.cistern_model_config_defaults.argtypes = [
            ctypes.POINTER(CisternModelConfig)
        ]
        cls.model.cistern_model_evaluate.argtypes = [
            ctypes.POINTER(CisternModelConfig),
            ctypes.c_double,
            ctypes.POINTER(CisternModelOutput),
        ]
        cls.model.cistern_model_evaluate.restype = ctypes.c_int

    @classmethod
    def tearDownClass(cls):
        cls.temp_dir.cleanup()

    def evaluate(self, level):
        config = CisternModelConfig()
        output = CisternModelOutput()
        self.model.cistern_model_config_defaults(ctypes.byref(config))
        self.assertEqual(
            self.model.cistern_model_evaluate(
                ctypes.byref(config), level, ctypes.byref(output)
            ),
            0,
        )
        return output

    def test_default_level_drives_pressure_and_ultrasonic_outputs(self):
        output = self.evaluate(800)
        self.assertEqual(output.level_mm, 800)
        self.assertEqual(output.pressure_voltage_mv, 858)
        self.assertEqual(output.pressure_adc_raw, 1065)
        self.assertEqual(output.ultrasonic_distance_mm, 1800)

    def test_water_level_clamps_for_both_sensor_models(self):
        empty = self.evaluate(-10)
        self.assertEqual(empty.level_mm, 0)
        self.assertEqual(empty.pressure_adc_raw, 0)
        self.assertEqual(empty.ultrasonic_distance_mm, 2600)

        full = self.evaluate(5000)
        self.assertEqual(full.level_mm, 2500)
        self.assertEqual(full.pressure_adc_raw, 3385)
        self.assertEqual(full.ultrasonic_distance_mm, 100)

    def test_ultrasonic_mount_height_is_configurable(self):
        config = CisternModelConfig()
        output = CisternModelOutput()
        self.model.cistern_model_config_defaults(ctypes.byref(config))
        config.ultrasonic_sensor_height_mm = 3000
        self.assertEqual(
            self.model.cistern_model_evaluate(
                ctypes.byref(config), 800, ctypes.byref(output)
            ),
            0,
        )
        self.assertEqual(output.ultrasonic_distance_mm, 2200)


if __name__ == "__main__":
    unittest.main()
