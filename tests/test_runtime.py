"""Build the driver against the installed ESPHome C++ sources and run it on the host."""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path

import esphome


class RuntimeTest(unittest.TestCase):
    def test_stcc4(self):
        root = Path(__file__).resolve().parents[1]
        esp = Path(esphome.__file__).parent
        with tempfile.TemporaryDirectory() as tmp:
            # Replace ESPHome's IDE-only defines.h with a minimal host configuration.
            defines = Path(tmp) / "esphome/core/defines.h"
            defines.parent.mkdir(parents=True)
            defines.write_text(
                '#pragma once\n#include "esphome/core/macros.h"\n'
                "#define USE_HOST\n#define ESPHOME_THREAD_MULTI_ATOMICS\n"
                "#define USE_SENSOR\n#define USE_TEXT_SENSOR\n"
            )
            exe = Path(tmp) / "stcc4_test"
            subprocess.run(
                [
                    os.environ.get("CXX", "c++"),
                    "-std=c++20",
                    f"-I{tmp}",
                    f"-I{esp.parent}",
                    "-Icomponents/stcc4",
                    "tests/runtime.cpp",
                    "components/stcc4/stcc4.cpp",
                    esp / "core/helpers.cpp",
                    esp / "components/sensor/sensor.cpp",
                    esp / "components/text_sensor/text_sensor.cpp",
                    esp / "components/sensirion_common/i2c_sensirion.cpp",
                    "-o",
                    exe,
                ],
                cwd=root,
                check=True,
            )
            subprocess.run([exe], check=True)


if __name__ == "__main__":
    unittest.main()
