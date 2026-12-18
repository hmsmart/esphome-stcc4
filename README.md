# STCC4 for ESPHome

This external component adds automatic recovery, optional diagnostics and low-power
single shots to [ESPHome's STCC4 driver](https://github.com/esphome/esphome/tree/2026.11.3/esphome/components/stcc4).
It keeps the configurable continuous polling interval and bare hPa settings used
by earlier versions of this repository.

## Quick start

[example_stcc4.yaml](example_stcc4.yaml) is a standalone ESP32-S3 configuration.
Adjust its I²C pins for your board. To use this checkout in an existing firmware,
point ESPHome at the local `components` directory and remove any other external
source for `stcc4`, including `github://pr#14037`.

```yaml
external_components:
  - source:
      type: local
      path: components  # relative to the YAML file, or use an absolute path
    components: [stcc4]

sensor:
  - platform: stcc4
    id: room_air
    co2:
      name: CO2
    temperature:
      name: Temperature
    humidity:
      name: Humidity
    crc_error_count:
      name: STCC4 CRC Errors
    update_interval: 10s

text_sensor:
  - platform: stcc4
    id: room_air
    sensor_status:
      name: STCC4 Status
    last_error:
      name: STCC4 Last Error
    self_test_result:
      name: STCC4 Self-Test
```

The default I²C address is `0x64`. Use `0x65` when ADDR is tied to VDD.
The sensor supports bus speeds up to 1 MHz. For multiple STCC4s, give each
sensor its own ID and use that same ID in its diagnostic block.

## Continuous measurement and recovery

The default `measurement_mode: continuous` samples internally every second.
`update_interval` controls how often ESPHome reads and publishes the latest sample.
It defaults to 60s and accepts intervals of at least 1s or `never` for manual reads.
A 5–10s interval gives a quick response to stalls without frequent bus traffic.

The driver waits at least one second after START or a completed read cycle.
An early read can be NACKed while the next sample is still in progress. ESPHome
retries twice at 150 ms intervals. If all three attempts fail, the poll counts
as one failed cycle.

When a CO₂ sensor is configured, a response with a valid CRC but a CO₂ value
outside 380–32000 ppm also counts as one failed cycle. The driver still publishes
temperature and humidity and waits for the next poll because the read consumed
the sample. A usable reading clears the streak, including the 390 ppm bypass.

After **three consecutive failed cycles** the driver sends STOP to the STCC4,
waits 1.5s, restores compensation and sends START. A failed restart is retried
after a 5s pause. A good measurement clears the warning. With manual reads,
only requested cycles count toward recovery.

**Optional general-call reset** is off by default. Set
`allow_general_call_reset: true` on the continuous `sensor` entry only if
every device on that I²C bus can safely reset together. After three consecutive
failed restarts the driver broadcasts byte `0x06` to address `0x00`. This can
reset **other devices** that respond to the general call. The driver never
sends a factory reset.

The STCC4 deliberately NACKs the reset (datasheet §3.4.10). After at least
10 ms the driver checks the product ID and CRC, restores compensation and
starts measurement. If communication still fails, it retries the normal
restart with ID verification after 30s. A usable sample re-arms the broadcast.
A bus held low may still need a power cycle.

The three-cycle threshold avoids restarting for brief timing errors. During the
first hour of operation a restart can repeat the initial 390 ppm bypass and
delay the first automatic self-calibration (ASC) save. The bypass normally lasts
20s in continuous mode or two single shots. ASC assumes exposure to fresh air
around 400 ppm at least weekly. See sections 1.1 and 3.4 of the
[Sensirion D1 datasheet](https://sensirion.com/media/documents/6AED4B15/69295E41/CD_DS_STCC4_D1.pdf).

## Single shots

Set `measurement_mode: single_shot` with `update_interval: 10s` for the
datasheet's reference cadence. The allowed automatic range is 5–600s. For
on-demand sampling use `update_interval: never` and trigger `component.update: room_air`.
Keep the same 5–600s cadence for ASC. Overlapping triggers are ignored.

Each shot wakes the chip, restores compensation, starts the measurement,
waits 550 ms, reads the result and returns to sleep even after read failure.
Sleep retains settings, but a power interruption between shots can erase them.
Restoring the configured values on wake covers both cases.

## Compensation

- **SHT4x wired to the STCC4** — Leave out `temperature_source` and
  `humidity_source`. The STCC4 manages the SHT4x at address `0x44` on its
  dedicated controller pads. If the boot test detects this wiring, the driver
  ignores any configured external temperature and humidity inputs.
- **SHT4x wired to the ESP** — Set both `temperature_source` and `humidity_source`
  to the temperature and humidity entity IDs from the **same** sensor.
  Without either source of compensation the STCC4 defaults to 25 °C and 50 %RH.
- **Pressure** — Use one of `ambient_pressure_compensation: 993 mbar`
  (equivalently `993` or `0.993 bar`) or `ambient_pressure_compensation_source: pressure_id`.
  The live source must report local pressure in hPa. The input range is 400–1100 hPa.
  Continuous mode follows changed inputs and restores them on restart even
  if the readings haven't changed.

## Startup and diagnostics

The driver verifies product ID `0x0901018A` and runs an idle self-test before
measuring. On communication or CRC errors it waits 250 ms before the second
and third setup attempts, then 30 s between attempts until the sensor responds.
Polling starts only after setup succeeds. A wrong product ID or a reported
self-test fault still stops initialization.
The test requires stable power and environmental conditions and takes about
360 ms. Use `self_test_on_boot: false` to skip it. With the test disabled,
only configure external temperature and humidity if the STCC4 has no attached SHT4x.

The optional `crc_error_count` sensor starts at zero on each ESP boot. It
counts one error per response rejected by the CRC check during identification,
self-test or measurement. Two corrupt responses followed by a good measurement
add two to the count while `last_error` stays at `none`. NACKs and readings with
valid CRCs but invalid CO₂ values leave the count unchanged. Restarting the
STCC4 preserves the count. Home Assistant receives a `total_increasing` diagnostic.

All three text sensors are optional. Omit the entire `text_sensor` block if unused.

| Key | Meaning |
| --- | --- |
| `sensor_status` | Raw status from the last CRC-checked measurement, such as `0x0000`. Bit `0x0040` means testing mode is active and ASC is paused. The driver leaves this setting alone. |
| `last_error` | `none`, `communication_failed`, `crc_mismatch`, `measurement_invalid`, `unsupported_product` or `self_test_failed`. Successful setup or a good measurement clears the error. |
| `self_test_result` | Boot result with the raw word, such as `passed (0x0010)`, `failed (0x0020)` or `disabled`. Later measurements leave it intact. |

Both `0x0000` and `0x0010` pass. The latter indicates no SHT4x on the STCC4's
controller pads. Other results stop initialization. The logs identify supply,
debug and memory faults. For a memory error, review section 3.4.12 before
resetting hardware. A software general-call reset can affect other devices on
the same bus. A sensor power cycle followed by a fresh boot repeats the test.

## Verification and credits

With ESPHome installed in your Python environment and a C++20 compiler available,
run the following from the repository root.

```sh
python -m unittest discover -s tests -v
esphome config example_stcc4.yaml
esphome compile example_stcc4.yaml
```

The host tests use ESPHome's sensor and Sensirion CRC code with a simulated
clock and I²C bus. They exercise startup failures, retry timing, recovery,
compensation, diagnostics and sleep. They cannot verify physical hardware.

Based on [ESPHome 2026.11.3](https://github.com/esphome/esphome/pull/19434)
by @j9brown and [earlier work by @will-tm](https://github.com/esphome/esphome/pull/14037).
The diagnostic settings and self-test are adapted from
[John Romkey's component](https://github.com/romkey/esphome-stcc4/tree/a740d9ef0e41b727339a187f8b9b24ea1acb2fbd).
See [third-party notices](THIRD_PARTY.md) and the [GPLv3 license](LISENCE).
