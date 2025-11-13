# SPDX-FileCopyrightText: 2022-2025 Espressif Systems (Shanghai) CO LTD
# SPDX-License-Identifier: CC0-1.0
import logging
import time
import pytest
from pytest_embedded import Dut
from pytest_embedded_idf.utils import idf_parametrize

# Pulse Counter Tests
@pytest.mark.generic
@idf_parametrize('target', ['esp32', 'esp32s2', 'esp32s3'], indirect=['target'])
def test_pulse_counter_init(dut: Dut) -> None:
    dut.expect_exact('Pulse counter initialized to 0', timeout=5)

@pytest.mark.generic
@idf_parametrize('target', ['esp32', 'esp32s2', 'esp32s3'], indirect=['target'])
def test_pulse_counter_increment(dut: Dut) -> None:
    for i in range(1, 6):
        dut.serial.proc.setDTR(True)
        time.sleep(0.1)
        dut.serial.proc.setDTR(False)
        time.sleep(0.1)
        dut.expect(r'Pulse count:\s+%d' % i, timeout=5)

@pytest.mark.generic
@idf_parametrize('target', ['esp32', 'esp32s2', 'esp32s3'], indirect=['target'])
def test_pulse_counter_reset(dut: Dut) -> None:
    dut.expect_exact('Pulse counter reset', timeout=5)
    dut.expect(r'Pulse count:\s+0', timeout=5)

# Battery Monitoring Tests
@pytest.mark.generic
@idf_parametrize('target', ['esp32', 'esp32s2', 'esp32s3'], indirect=['target'])
def test_battery_voltage_readout(dut: Dut) -> None:
    voltage = float(dut.expect(r'Battery voltage:\s+([\d.]+)V', timeout=5).group(1))
    assert voltage > 0.0, 'Battery voltage should be positive'

@pytest.mark.generic
@idf_parametrize('target', ['esp32', 'esp32s2', 'esp32s3'], indirect=['target'])
def test_battery_low_threshold(dut: Dut) -> None:
    dut.expect_exact('Battery low warning', timeout=5)

# ULP FSM Tests
@pytest.mark.generic
@idf_parametrize('target', ['esp32', 'esp32s2', 'esp32s3'], indirect=['target'])
def test_ulp_fsm_wakeup(dut: Dut) -> None:
    dut.serial.proc.setDTR(True)
    time.sleep(0.2)
    dut.serial.proc.setDTR(False)
    time.sleep(0.2)
    dut.expect_exact('ULP wakeup', timeout=5)

@pytest.mark.generic
@idf_parametrize('target', ['esp32', 'esp32s2', 'esp32s3'], indirect=['target'])
def test_ulp_fsm_deep_sleep(dut: Dut) -> None:
    dut.expect_exact('Entering deep sleep', timeout=5)

# GPIO Event Tests
@pytest.mark.generic
@idf_parametrize('target', ['esp32', 'esp32s2', 'esp32s3'], indirect=['target'])
def test_gpio_event_simulation(dut: Dut) -> None:
    for i in range(3):
        dut.serial.proc.setDTR(True)
        time.sleep(0.1)
        dut.serial.proc.setDTR(False)
        time.sleep(0.1)
    dut.expect_exact('GPIO event detected', timeout=5)

# NVS Tests
@pytest.mark.generic
@idf_parametrize('target', ['esp32', 'esp32s2', 'esp32s3'], indirect=['target'])
def test_nvs_store_retrieve(dut: Dut) -> None:
    value = int(dut.expect(r'Stored pulse count to NVS:\s+(\d+)', timeout=5).group(1), 10)
    read_value = int(dut.expect(r'Read pulse count from NVS:\s+(\d+)', timeout=5).group(1), 10)
    assert value == read_value, f'NVS stored value {value} does not match read value {read_value}'

@pytest.mark.generic
@idf_parametrize('target', ['esp32', 'esp32s2', 'esp32s3'], indirect=['target'])
def test_nvs_error_handling(dut: Dut) -> None:
    dut.expect_exact('NVS read/write error', timeout=5)
