# OBD Sentinel

**An OBD2 monitor that learns what is normal for one specific car, then tells the driver when a combination of readings stops looking normal.**

A code reader tells you what already broke. OBD Sentinel watches live engine data, builds a model of how *your* engine behaves at each speed and load, and raises an alert when the pattern shifts: hot intake air together with pulled ignition timing, less boost than this car usually makes, fuel trims drifting away from where they have always sat. A language model then explains the alert in plain English on your phone.

It runs on a $10 ESP32 board and a $40 off-the-shelf Bluetooth OBD2 adapter. First target: a 2017 VW GTI.

![Dashboard replaying a simulated hot-day drive](docs/img/dashboard.png)

> **Project status: works in simulation, not yet run on a car.**
> Everything in the "Tested" column below was run. Nothing has been tested on real hardware yet. See [What has and has not been tested](#what-has-and-has-not-been-tested).

## What is different about it

| Typical OBD2 reader or app | OBD Sentinel |
|---|---|
| Reads stored fault codes after the check-engine light comes on | Watches live data and alerts before a code is set |
| Fixed thresholds, the same for every car | Learns a baseline per car, per operating point (engine speed x load) |
| One reading at a time | Rules over combinations: intake temperature + timing, throttle + boost, load + fuel trim |
| Knock data needs manufacturer-specific requests | Uses them when the car answers, and otherwise infers pulled timing from standard data any car reports |
| Shows numbers | Explains what the numbers mean, what probably caused them, and what to do now |
| Needs a phone app running | Detection runs on the device, with or without signal |

## How it works

```mermaid
flowchart LR
    car[Engine computer] -- CAN bus --> adapter[ELM327 adapter<br/>in the OBD2 port]
    adapter -- Bluetooth LE --> esp
    subgraph esp[ESP32-S3, in the car]
        poll[Poll ~15 readings<br/>twice a second] --> ctx[Compare with the<br/>learned baseline]
        ctx --> rules[Rules over<br/>combinations]
        ctx --> learn[Keep learning<br/>when nothing is wrong]
        rules --> alert[Alert + evidence]
    end
    alert -- WiFi, when available --> llm[Language model<br/>explains the alert]
    llm --> phone[Phone notification]
    alert --> dash[Dashboard served<br/>by the device]
```

1. **Learn.** The baseline is a grid of 48 operating points. Each cell keeps a running mean and spread of ignition timing, manifold pressure, airflow, fuel trim and knock retard. A cell is trusted only after it has seen enough samples on at least three separate drives. The whole baseline is about 3 KB and is saved to flash.
2. **Detect.** Nine rules look at combinations of readings in context. A rule has to hold for several seconds before it fires, and then stays quiet for ten minutes.
3. **Refuse to learn faults.** Samples that look wrong are never added to the baseline, so a fault that lasts for weeks does not slowly become "normal".
4. **Explain.** The alert and its evidence go to a language model, which returns a short headline, an explanation, likely causes and one action. Without internet the device uses built-in text instead.

More detail: [docs/HOW_IT_WORKS.md](docs/HOW_IT_WORKS.md).

### What it watches for

| Alert | Fires when |
|---|---|
| Engine pulling timing in hot intake air | Timing is being retarded under load while intake air is hot |
| Engine pulling timing under load | Same, with normal intake temperature (fuel, plugs, carbon) |
| Running lean under load | Fuel trims add 15% or more at high load |
| Less boost than this car normally makes | Manifold pressure at full throttle is well under this car's learned value |
| Running hotter than normal | Coolant is above this car's learned operating temperature |
| Fuel trim has drifted | Long-term trim has moved 8 points from its learned value |
| Charging voltage out of range | Voltage stays outside 11.8 to 15.3 V with the engine running |
| Engine slow to warm up | Warm-up is taking far longer than this car usually needs |
| Unusual reading for this car | Any tracked reading is far outside its learned range and no rule explains it |

## Try it in two minutes, no hardware

The desktop simulator runs the exact code the ESP32 runs against a simulated car. It learns from 14 healthy drives, then replays ten scenarios.

```bash
pip install platformio
git clone <this repository> && cd obd-sentinel
pio run -e sim && .pio/build/sim/program
```

```
Learning: 14 healthy drives, 42589 samples, 20 operating-point cells learned, 0 alerts raised (expected 0)

SCENARIO           WHAT HAPPENS                                               RESULT
healthy_mild       Healthy car, 18 C day                                      PASS  alerts: none
healthy_warm       Healthy car, 30 C day                                      PASS  alerts: none
heat_soak_knock    39 C day, stop-and-go traffic, then hard acceleration      PASS  alerts: heat_knock
bad_fuel           Low-octane fuel: knock under load, intake temps normal     PASS  alerts: knock
boost_leak         Charge pipe leak: 30% of boost lost                        PASS  alerts: boost_low
lean_under_load    Weak fuel pump: trims climb at high load                   PASS  alerts: lean_under_load, learned_anomaly
vacuum_leak        Intake leak: long-term fuel trim shifted +11%              PASS  alerts: fuel_trim_drift
overheat           Cooling failure 12 minutes into the drive                  PASS  alerts: coolant_high
alternator         Charging fails 5 minutes into the drive                    PASS  alerts: charging
thermostat_open    Thermostat stuck open: never warms up                      PASS  alerts: slow_warmup
```

Other things to try:

```bash
.pio/build/sim/program --no-uds                    # a car that does not report knock directly
.pio/build/sim/program --scenario boost_leak       # one scenario, with the evidence behind each alert
pio test -e native                                 # the 21 tests
ANTHROPIC_API_KEY=... .pio/build/sim/program --scenario heat_soak_knock --explain   # add the AI explanation
```

To see the dashboard, open `docs/demo/` with any static web server (`python3 -m http.server -d docs/demo`) and scrub through the drive.

## Build the real thing

| Part | Pick | About |
|---|---|---|
| OBD2 adapter | Veepeak OBDCheck BLE+ | $42 |
| Board | ESP32-S3-DevKitC-1 (N16R8) | $10 |
| Power | Any USB port in the car, USB-C cable | |

Step-by-step instructions, written for someone who has never flashed a microcontroller: **[docs/SETUP.md](docs/SETUP.md)**.

## What has and has not been tested

| | Tested | How |
|---|---|---|
| ELM327 protocol driver, reply parsing, PID decoding | Yes | Unit tests, and end to end against a simulated adapter |
| Baseline learning, storage format, corruption check | Yes | Unit tests |
| All nine rules, with direct and inferred knock | Yes | Ten simulated scenarios |
| No false alerts on healthy driving | Yes, in simulation | 14 learning drives plus 40 unseen drives from 4 C to 33 C, in both knock modes |
| A persistent fault is not absorbed into the baseline | Yes, in simulation | Ten consecutive drives with a boost leak |
| Model request format and reply handling | Partly | Request shape and reply parser are tested against fixtures. **No live API call has been made.** |
| Firmware | Compiles only | Builds for ESP32-S3. **Never run on a board.** |
| Bluetooth link to the adapter | No | Written against the NimBLE API; needs hardware |
| Anything on a real car | No | |
| VW knock-retard requests (`22 200A` to `22 200D`) | No | Community-sourced and marked unverified. See [docs/VW_GTI.md](docs/VW_GTI.md) |
| Meta Muse as the model provider | No | An OpenAI-compatible client is included; Meta's endpoint was not confirmed |

The simulator and the detector were written together. Passing scenarios show that the pipeline is wired correctly and the logic does what it is meant to. They do not show that the thresholds are right for a real GTI. Those need real drives.

## Limitations worth knowing

- **Thresholds are untuned.** The defaults in `detector.h` are reasonable starting points, not calibrated values.
- **Inferred knock is a proxy.** Without the direct reading, "timing well below this car's normal" can also be traction control, a gear change, or the engine computer's own intake-temperature correction. The rule needs steady conditions and extra margin for that reason.
- **Read-only by design.** The firmware only sends read requests. It never clears codes, writes to the engine computer or sends anything else onto the car's network.
- **Not a safety device.** It can miss faults and it can be wrong.
- **Secrets live in the firmware.** The WiFi password and API key are compiled in. Use a key with a low spend limit.
- **Battery drain.** An adapter left in the port draws a little power with the car off. Unplug it if the car will sit for weeks.

## Repository layout

```
lib/sentinel/   Portable core: ELM327 driver, baseline, rules, model request builder. No Arduino code.
src/            ESP32 firmware: Bluetooth, WiFi, notifications, web server.
sim/            Simulated car and adapter, and the desktop simulator.
test/           Unit and scenario tests.
web/            The dashboard (one HTML file, embedded in the firmware at build time).
docs/           Setup guide, design notes, VW specifics, demo.
```

## Roadmap

1. First drives on the GTI: confirm the adapter link, see which requests the car answers, record real data.
2. Record-and-replay: log real drives on the device and replay them through the simulator harness, so thresholds are tuned on real data.
3. Confirm or replace the VW knock identifiers.
4. More vehicle profiles.

## Credits

Built on [ArduinoJson](https://github.com/bblanchon/ArduinoJson) (MIT), [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) (Apache-2.0) and [Unity](https://github.com/ThrowTheSwitch/Unity) (MIT), all used as unmodified dependencies. No code was copied from other projects. The candidate VW knock identifiers were found in the documentation of [mqbtelemetryreader](https://github.com/Tristar10/mqbtelemetryreader), which credits the SimosTools parameter list.

## License

MIT. See [LICENSE](LICENSE).
