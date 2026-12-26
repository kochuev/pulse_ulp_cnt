"""Run the production ULP and wakeup code against simulated ESP-IDF peripherals."""
from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class FirmwareTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        include = Path(tmp.name)
        # The simulator supplies only the hardware APIs used by these two files.
        for name in (
            "driver/rtc_io.h esp_attr.h esp_log.h esp_rom_sys.h esp_sleep.h esp_system.h esp_timer.h "
            "freertos/FreeRTOS.h freertos/task.h nvs_flash.h ulp_riscv.h ulp_main.h "
            "ulp_riscv_gpio.h ulp_riscv_utils.h soc/rtc_cntl_reg.h sdkconfig.h"
        ).split():
            header = include / name
            header.parent.mkdir(exist_ok=True)
            header.touch()
        cls.binary = include / "meter"
        subprocess.run([
            "cc", "-std=gnu11", "-Wall", "-Werror", "-O2", "-I", str(include),
            str(ROOT / "tests" / "meter.c"), "-o", str(cls.binary),
        ], check=True)

    def test_meter(self):
        for scenario in ("bounce", "threshold", "trap", "stall", "retries", "storage", "commit",
                         "uptime", "button", "backoff"):
            with self.subTest(scenario=scenario):
                subprocess.run([self.binary, scenario], check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
