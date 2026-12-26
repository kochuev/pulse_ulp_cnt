# ESP32-S2 ULP gas meter

The ULP RISC-V coprocessor counts pulses while the main CPU sleeps. The CPU
periodically checkpoints the reading and publishes retained MQTT sensor states
and Home Assistant device discovery. The target is ESP32-S2 with ESP-IDF 6.1.

## Where to find the code

| File under `main/` | Responsibility |
| --- | --- |
| `ulp/main.c` | Sample the switch, reject bounce and count closures while the CPU sleeps. |
| `ulp/timing.h` | Set the sampling interval, settling delay and debounce length. |
| `ulp/count_slots.h` | Define how both processors store a reading and publish a new slot. |
| `ulp_control.c` | Start and stop the ULP, validate shared readings and check heartbeat progress. |
| `reading_store.c` | Save the count and switch level together in flash and read older meters' counts. |
| `pulse_cnt_main.c` | Handle wakes, choose the trusted reading, coordinate recovery, schedule reports and return to sleep. |
| `telemetry.c` | Connect to Wi-Fi, publish Home Assistant data and wait for MQTT acknowledgments. |
| `battery.c` | Measure battery voltage and estimate charge. |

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
downgrade. After a software or awake-watchdog reset the CPU checks the retained
ULP slot against NVS before reloading the ULP. A valid, non-regressing reading
preserves pulses captured during reporting. Before reloading the ULP, the CPU
also saves a checked reading outside the memory cleared by the loader. A reset
during reload can use that reading if it is valid and not behind NVS. Once
the ULP starts, validated pulses are recoverable even during the heartbeat
checks. Power loss or loss of RTC memory can still lose pulses since the
last checkpoint.

Only a missing reading and missing legacy key start the count at zero. An
unreadable initial checkpoint prevents startup until a later timer retry. A
failed checkpoint during operation leaves counting active but suppresses the
new MQTT pulse total. Unchanged readings do not require a flash write.

The ULP checks its GPIO state before indexing a count slot. It writes three
copies of the count and an integrity word before publishing the new stable
level. The extra copies use 24 bytes of RTC memory. If the copies disagree,
the CPU requires two identical values that also pass the integrity and
regression checks. Otherwise it keeps the last trusted reading. If the selector
is intact and all three counts agree without regressing, the CPU can recover
from a single flipped bit in the integrity word. It still records an invalid
state and restarts the ULP to rebuild the integrity word. The selector
uses distinct 32-bit patterns for low, high and unknown, so a single flipped
bit cannot select another valid slot. An invalid selector or slot latches a
fault and signals the CPU once. During recovery the CPU can correct a single
flipped bit in the low or high selector. It accepts the selected count only
if its integrity check passes and the count has not regressed.
The CPU checks for fresh heartbeat progress
over 80 ms on wake and again after reporting, before sleep. A button release
without a report needs only the wake check. Faults found after reporting are
handled before sleep and appear in the next successful report. The CPU also
checks for count regression and ULP traps. It stops and resets the ULP,
retaining the latest validated reading rather than trusting a corrupt slot.
Partial debounce samples are discarded. Each of up to three attempts requires
two samples in the first 80 ms, further heartbeat progress in the next 80 ms
and a valid reading. After failure the CPU attempts to report the fault and
may restart once if the final checkpoint succeeds. A persistent
failure or three consecutive trap wakes suspend counting until the timer retries.
Pulses during downtime cannot be reconstructed.

The application arms the RTC hardware watchdog for 90 seconds at startup and
disables it just before deep sleep. If the CPU gets stuck (including in MQTT
shutdown), the watchdog resets the digital core without resetting the RTC.
The next boot restores counting and defers automatic radio use for 60 seconds
to avoid a tight reset loop. A software restart during recovery preserves the
remaining cooldown. The limit is measured from application startup,
not from power-on, and depends on the RTC clock.

## Reporting and diagnostics

The CPU samples the battery before enabling Wi-Fi. It configures the station
before starting the driver, waits for `WIFI_EVENT_STA_START` before connecting
and waits for an IP address before starting MQTT. On every boot or wake,
station startup and all connection attempts share one 60-second Wi-Fi budget.
The station has up to 10 seconds to start. If available, the cached AP channel
and BSSID get one attempt of up to 3 seconds. If that fails or there is no
cache, the station scans all channels and prefers the strongest matching AP.
Each scan and connection attempt gets up to 7 seconds, with a 500 ms pause
between scans. Retries stop when the budget runs out or the station gets an IP.
An unexpected station stop fails the report. A restart guard covers application
startup through sleep entry. On a system restart the reporting task yields to
ESP-IDF instead of scheduling a retry or entering deep sleep. The shutdown
callback does not write flash. `idf.py -B build/idf61 -p PORT monitor --no-reset` skips the
monitor's explicit reset, but opening native USB CDC can still change RTS/DTR.
Serial logs distinguish Wi-Fi disconnects and timeouts from MQTT broker refusals,
transport errors and missing acknowledgments.

Failed reports schedule timer retries after 1, 2, 4, 8, 16 and then 30 minutes
until a report succeeds. Earlier timer or pulse wakes still checkpoint the
reading without enabling the radio or postponing the retry. If a deferred retry
becomes due before sleep entry, the CPU schedules a one-second wake instead
of waiting a full reporting interval. Success restores the regular interval.

After a successful integrity-fault report, repeated ULP integrity wakes
within 60 seconds still recover and checkpoint the count without starting
Wi-Fi. The next report is due by the end of that window; repeated faults
do not extend it. Normal pulse reports, timer wakes, failed recovery and
manual reports bypass this limit. Network failure backoff still applies.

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
edge history. The following fault diagnostics survive deep sleep, software
restarts and awake-watchdog resets when RTC state is retained:

| Sensor | JSON key | Meaning |
| --- | --- | --- |
| ULP Counter Regression Count | `regressions` | Readings below a validated count |
| ULP Invalid State Count | `invalid_states` | Invalid GPIO or count integrity checks |
| Last Recovery Reason | `last_recovery` | `NONE`, `TRAP`, `HEARTBEAT`, `COUNTER_REGRESSION` or `INVALID_STATE` |
| Awake Watchdog Count | `awake_watchdogs` | Digital-core resets attributed to the application RTC watchdog |

Firmware Version (`firmware`) comes from the ESP-IDF application descriptor.
Last Recovery Reason remains visible on later reports even when the current
ULP Recovery result is `NOT_NEEDED`.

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
   On a spare board, block reporting for over 90 seconds and verify one
   watchdog reset, a radio cooldown and a subsequent report. Inject a pulse
   during reporting, trigger a software restart and check the retained total.
4. Measure supply current with USB disconnected for open and closed contacts,
   including complete reporting cycles and failed connections. Compare charge
   per cycle rather than extrapolating battery life from sleep current alone.
