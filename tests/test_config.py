"""Exercise the external STCC4 schemas, independent of ESPHome's built-in driver."""

import unittest

import esphome.config_validation as cv
from esphome.core import CORE

from components.stcc4.sensor import CONFIG_SCHEMA as sensor
from components.stcc4.text_sensor import CONFIG_SCHEMA as diagnostics


class ConfigTest(unittest.TestCase):
    def tearDown(self):
        CORE.reset()

    def test_defaults_and_alternate_address(self):
        config = sensor({})
        self.assertEqual(config["address"], 0x64)
        self.assertEqual(config["measurement_mode"], "continuous")
        self.assertEqual(config["update_interval"].total_milliseconds, 60_000)
        self.assertTrue(config["self_test_on_boot"])
        self.assertNotIn("crc_error_count", config)
        alternate = sensor({"address": 0x65, "self_test_on_boot": False})
        self.assertFalse(alternate["self_test_on_boot"])
        with self.assertRaises(cv.Invalid):
            sensor({"address": 0x66})

    def test_general_call_reset_is_opt_in_and_continuous_only(self):
        key = "allow_general_call_reset"
        self.assertFalse(sensor({})[key])
        self.assertTrue(sensor({key: True})[key])
        with self.assertRaises(cv.Invalid):
            sensor({key: "maybe"})
        with self.assertRaises(cv.Invalid):
            sensor({key: True, "measurement_mode": "single_shot", "update_interval": "never"})

    def test_polling_intervals(self):
        for mode, valid, invalid in (
            ("continuous", ["1s", "60s", "never"], ["999ms"]),
            ("single_shot", ["5s", "600s", "never"], ["4999ms", "601s"]),
        ):
            for interval in valid:
                sensor({"measurement_mode": mode, "update_interval": interval})
            for interval in invalid:
                with (
                    self.subTest(mode=mode, interval=interval),
                    self.assertRaises(cv.Invalid),
                ):
                    sensor({"measurement_mode": mode, "update_interval": interval})

    def test_static_pressure_units(self):
        key = "ambient_pressure_compensation"
        for pressure in (993, "993", 0.993, "0.993 bar", "993 mbar"):
            self.assertAlmostEqual(sensor({key: pressure})[key], 993)
        for pressure in (400, 993.56, 1100):
            self.assertEqual(sensor({key: pressure})[key], pressure)
        for pressure in (True, float("nan"), 399, 1101, "993 bar", "399 mbar"):
            with self.subTest(pressure=pressure), self.assertRaises(cv.Invalid):
                sensor({key: pressure})

    def test_compensation_sources(self):
        sources = {"temperature_source": "room_temp", "humidity_source": "room_rh"}
        for key, source in sources.items():
            with self.assertRaises(cv.Invalid):
                sensor({key: source})
        sources["ambient_pressure_compensation_source"] = "room_pressure"
        sensor(sources)
        with self.assertRaises(cv.Invalid):
            sensor({**sources, "ambient_pressure_compensation": 993})

    def test_crc_error_count(self):
        config = sensor({"crc_error_count": {"name": "STCC4 CRC Errors"}})
        counter = config["crc_error_count"]
        self.assertEqual(counter["entity_category"], "diagnostic")
        self.assertEqual(counter["accuracy_decimals"], 0)
        self.assertEqual(counter["state_class"], "total_increasing")

    def test_diagnostics_can_be_selected_individually(self):
        with self.assertRaises(cv.Invalid):
            diagnostics({"id": "stcc4_main"})
        for key in ("sensor_status", "last_error", "self_test_result"):
            config = diagnostics({"id": "stcc4_main", key: {"name": key}})
            self.assertEqual(config[key]["entity_category"], "diagnostic")
