"""Run the production ULP, wakeup and reporting code against simulated ESP-IDF peripherals."""
import json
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
            "esp_app_desc.h esp_err.h esp_check.h esp_event.h esp_wifi.h freertos/event_groups.h mqtt_client.h "
            "rtc_wdt.h soc/reset_reasons.h "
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
                         "uptime", "button", "backoff", "regression", "invalid", "corrupt_count",
                         "brief_progress", "software_reset", "watchdog", "restart_checkpoint",
                         "corrupt_saved", "corrupt_raw", "selector", "selector_bad_count", "report_fault",
                         "count_vote", "no_majority", "fault_cooldown", "fault_override",
                         "check_bit", "check_multiple", "check_and_count",
                         "reload_reset", "bad_backup", "watchdog_restart", "probe_reset", "retry_boundary"):
            with self.subTest(scenario=scenario):
                subprocess.run([self.bin_dir / "meter", scenario], check=True, timeout=5)

    def test_wifi(self):
        for scenario in ("retry", "cached", "stale", "outage", "timeout", "stop", "restart", "mqtt_stop",
                         "restart_mqtt", "restart_cleanup", "restart_startup", "restart_after", "hook_failure"):
            with self.subTest(scenario=scenario):
                subprocess.run([self.bin_dir / "wifi", scenario], check=True, timeout=5)

    def test_recovery_diagnostics(self):
        output = subprocess.check_output([self.bin_dir / "wifi", "diagnostics"], text=True, timeout=5)
        discovery, state = map(json.loads, output.splitlines())
        for key, value in {"regressions": 1, "invalid_states": 2, "awake_watchdogs": 3,
                           "last_recovery": "COUNTER_REGRESSION", "firmware": "test-version"}.items():
            sensor = discovery["cmps"][key]
            self.assertEqual(sensor["value_template"], "{{ value_json." + key + " }}")
            self.assertEqual(state[key], value)


if __name__ == "__main__":
    unittest.main()
