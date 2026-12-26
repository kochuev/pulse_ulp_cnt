# ESP32-S2 ULP gas meter

The ULP RISC-V coprocessor counts pulses while the main CPU sleeps. The CPU
periodically checkpoints the reading and publishes retained MQTT sensor states
and Home Assistant device discovery. The target is ESP32-S2 with ESP-IDF 6.1.

## Wiring and sampling

- Connect a passive, normally open reed switch between GPIO21 and GND.
- Battery measurement uses ADC1 channel 8 and assumes a 1:2 voltage divider
  and a LiFePO4 cell. The percentage is an estimate, not a charge measurement.
- Optional ULP debug output uses GPIO15 for the LED and GPIO5 for UART TX.

The ULP enables the internal pull-up, waits 500 us, reads GPIO21, disables the
pull-up and sleeps for 20 ms. RTC peripherals use `ESP_PD_OPTION_AUTO`.
Three consecutive matching samples confirm a change. A confirmed HIGH to LOW
transition counts once; a confirmed HIGH rearms the input. On first use, the
initial stable level establishes a baseline without counting a closed switch.

Allow at least three sampling intervals (nominally 62 ms plus execution overhead)
for **each** open and closed phase. The time between pulses does not determine
the closure width. Verify the shortest closure and cable settling time on your
meter before relying on these settings. Timing is in `main/ulp/timing.h`.

## Build and configure

Activate ESP-IDF 6.1 in a fresh terminal. Do not reuse the Python environment
or `PYTHONPATH` from ESP-IDF 5.5. The first build needs network access to fetch
`espressif/mqtt` through the IDF Component Manager using `dependencies.lock`.
Fresh configurations target ESP32-S2 with 4 MB flash and `partitions.csv`.

```sh
idf.py menuconfig
idf.py build
idf.py -p PORT flash monitor
```

In **Project Configuration**, set Wi-Fi and broker credentials, the MQTT URI,
report interval and pulse threshold. Defaults are **900 seconds** and **10
pulses**. Existing `sdkconfig` values take precedence; set the interval to 900
manually on upgrades.

### Upgrading from ESP-IDF 5.5.1

Back up `sdkconfig` privately and keep the previous firmware. From the project
directory, use a separate build directory so CMake does not reuse the 5.5 cache:

```sh
idf.py -B build/idf61 menuconfig
idf.py -B build/idf61 build
```

Check the target, flash size, custom partition table, console, reporting settings
and network credentials before flashing. Do not run `set-target` on an existing
configuration. If the device already uses this layout, update only the application
with `idf.py -B build/idf61 -p PORT app-flash`. Do not erase NVS.

## Persistence and recovery

The count and last stable level are stored together in NVS (`storage/reading`).
The original `storage/pulse_count` is imported if no new reading exists. The
legacy key is not updated; older firmware would restore a stale value after a
downgrade. Power loss can still lose pulses since the last checkpoint.

Only a missing reading and missing legacy key start the count at zero. An
unreadable initial checkpoint prevents startup until a later timer retry. A
failed checkpoint during operation leaves counting active but suppresses the
new MQTT pulse total. Unchanged readings do not require a flash write.

On a ULP trap wake or a heartbeat unchanged across sleep, the CPU stops the
timer, resets the ULP and reloads it with the live count and confirmed level.
Partial debounce samples are discarded. Each of up to three attempts requires
at least two completed samples in 150 ms. After failure the CPU attempts to
report the fault and may restart once if the checkpoint succeeded. A persistent
failure or three consecutive trap wakes suspend counting until the timer retries.
Pulses during downtime cannot be reconstructed.

## Reporting and diagnostics

The CPU samples the battery before enabling Wi-Fi. It configures the station
before starting the driver, waits for `WIFI_EVENT_STA_START` before connecting
and waits for an IP address before starting MQTT. Station startup and up to
three connection attempts share a 10-second Wi-Fi budget. If available, the cached AP channel
and BSSID get the first attempt (up to 3 seconds). Normal scans wait up to
7 seconds each within the remaining budget. An early disconnect allows a retry
without reconfiguring the station unless switching away from the cached AP.
A station stop or system restart interrupts reporting rather than triggering
another connection attempt. To attach the native USB monitor without requesting
a reset on startup, use `idf.py -B build/idf61 -p PORT monitor --no-reset`.
Serial logs distinguish Wi-Fi disconnects and timeouts from MQTT broker refusals,
transport errors and missing acknowledgments.

Failed reports schedule timer retries after 1, 2, 4, 8, 16 and then 30 minutes
until a report succeeds. Earlier timer or pulse wakes still checkpoint the
reading without enabling the radio or postponing the retry. Success restores
the regular interval.

On boards with an active-low FLASH/BOOT button on GPIO0, press it during deep
sleep to request an immediate report and refresh MQTT discovery, even during
retry backoff. The wake cause is `BUTTON` unless a simultaneous ULP trap takes
priority. Holding the button does not repeat the request. If still held when
the report finishes, release wakes the CPU briefly to rearm the button without
another radio connection or restarting the timer. This wake counts toward
Wakeup Count. Normal timer and ULP wakes remain enabled. Holding BOOT during
a hardware reset still selects the ROM downloader.

MQTT discovery is retained at `homeassistant/device/esp32s2_gas_meter/config`
and refreshed on startup and approximately daily. All publications require
QoS 1 acknowledgments. Existing pulse, battery, voltage, RSSI and hang-count
IDs are retained. Uncalibrated battery readings are reported as unknown.

`gas-meter/esp32s2_gas_meter_diagnostics/state` contains heartbeat, trap count,
failed recovery count, recovery result, wakeup cause, reset reason, last sampled
GPIO level, Wi-Fi connection time, previous awake duration and NVS error count.
Hang count tracks silent stalls separately from traps. Diagnostic counters
survive deep sleep but are not lifetime totals. GPIO is a snapshot, not an
edge history.

The same report includes these Home Assistant diagnostics, reset on a full boot:

| Sensor | JSON key | Meaning |
| --- | --- | --- |
| Device Uptime | `uptime_s` | Seconds since boot, including deep sleep |
| ULP Uptime | `ulp_uptime_s` | Seconds since the last verified ULP start or recovery, zero while suspended |
| Wakeup Count | `wakeups` | Deep-sleep wakeups, excluding the initial boot |
| Total Active Time | `total_active_s` | Cumulative CPU awake seconds through the previous completed cycle |
| Last Wi-Fi Disconnect Reason | `wifi_reason` | ESP-IDF disconnect reason code, 0 if none recorded; excludes normal radio shutdown |
| Wi-Fi Connection Failures | `wifi_failures` | Reports lost to Wi-Fi failures, not individual connection attempts |
| MQTT Failures | `mqtt_failures` | Reports that failed at the MQTT stage |
| Consecutive Reporting Failures | `consecutive_failures` | Failed reports immediately preceding this report; resets after acknowledgment |

Keep the ESP-IDF RTC-backed system clock enabled for uptime across deep sleep.
Active time excludes bootloader time and the final sleep transition. The totals
include cycles with skipped or failed reports and require no extra NVS writes.

## Validation

Run `python3 tests/test_firmware.py` with a host C compiler. The simulators
exercise sampling, wakeup and Wi-Fi reporting with hardware and network calls stubbed.

Before deployment, use a spare board and a controlled switch or pulse source:

1. Verify short glitches are rejected, a held switch counts once, and ten
   closures at two-second intervals produce ten counts and a threshold wake.
   Repeat with the shortest measured closure and the actual cable.
2. Power-cycle after checkpointing a closed switch. Confirm no duplicate count.
   On a test build, stop the ULP timer and separately trigger a ULP exception;
   verify the corresponding diagnostics and resumed counting.
3. Disconnect the AP and broker separately. Verify bounded awake time, recovery
   on reconnection, and that the retained total matches the saved reading.
4. Measure supply current with USB disconnected for open and closed contacts,
   including complete reporting cycles and failed connections. Compare charge
   per cycle rather than extrapolating battery life from sleep current alone.
