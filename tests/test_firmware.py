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
        # Each simulator supplies the SDK interfaces used by the production code.
        for name in (
            "esp_err.h esp_check.h esp_event.h esp_wifi.h freertos/event_groups.h mqtt_client.h "
            "driver/rtc_io.h esp_attr.h esp_log.h esp_rom_sys.h esp_sleep.h esp_system.h esp_timer.h "
            "freertos/FreeRTOS.h freertos/task.h nvs_flash.h ulp_riscv.h ulp_main.h "
            "ulp_riscv_gpio.h ulp_riscv_utils.h soc/rtc_cntl_reg.h sdkconfig.h"
        ).split():
            header = include / name
            header.parent.mkdir(exist_ok=True)
            header.touch()
        cls.bin_dir = include
        for target in ("meter", "wifi"):
            subprocess.run([
                "cc", "-std=gnu11", "-Wall", "-Werror", "-O2", "-I", str(include),
                str(ROOT / "tests" / f"{target}.c"), "-o", str(include / target),
            ], check=True)

    def test_meter(self):
        for scenario in ("bounce", "threshold", "trap", "stall", "retries", "storage", "commit",
                         "uptime", "button", "backoff"):
            with self.subTest(scenario=scenario):
                subprocess.run([self.bin_dir / "meter", scenario], check=True, timeout=5)

    def test_wifi(self):
        for scenario in ("retry", "cached", "timeout", "stop", "restart", "mqtt_stop"):
            with self.subTest(scenario=scenario):
                subprocess.run([self.bin_dir / "wifi", scenario], check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
