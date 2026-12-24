# OBD Sentinel

**An OBD2 monitor that learns what is normal for one specific car, then tells the driver when a combination of readings stops looking normal.**

A code reader tells you what already broke. OBD Sentinel watches live engine data, builds a model of how *your* engine behaves at each speed and load, and raises an alert when the pattern shifts: hot intake air together with pulled ignition timing, less boost than this car usually makes, fuel trims drifting away from where they have always sat. A language model then explains the alert in plain English on your phone.

It runs on a $10 ESP32 board and a $40 off-the-shelf Bluetooth OBD2 adapter. First target: a 2017 VW GTI.

![The dashboard](docs/img/dashboard.png)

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

## Run it on your computer

The detection code is plain C++ and also builds as a desktop program that drives it through a set of fault scenarios, which is how the rules are regression-tested.

```bash
pip install platformio
git clone <this repository> && cd obd-sentinel
pio test -e native                                  # 21 tests
pio run -e sim && .pio/build/sim/program            # scenario runner
.pio/build/sim/program --scenario boost_leak        # one scenario, with the evidence behind each alert
```

## Build it

| Part | Pick | About |
|---|---|---|
| OBD2 adapter | Veepeak OBDCheck BLE+ | $42 |
| Board | ESP32-S3-DevKitC-1 (N16R8) | $10 |
| Power | Any USB port in the car, USB-C cable | |

Step-by-step instructions, written for someone who has never flashed a microcontroller: **[docs/SETUP.md](docs/SETUP.md)**.

## Limitations worth knowing

- **Thresholds are starting points.** The defaults in `detector.h` are meant to be tuned per car.
- **Inferred knock is a proxy.** Without the direct reading, "timing well below this car's normal" can also be traction control, a gear change, or the engine computer's own intake-temperature correction. The rule needs steady conditions and extra margin for that reason.
- **Read-only by design.** The firmware only sends read requests. It never clears codes, writes to the engine computer or sends anything else onto the car's network.
- **Not a safety device.** It can miss faults and it can be wrong.
- **Secrets live in the firmware.** The WiFi password and API key are compiled in. Use a key with a low spend limit.
- **Battery drain.** An adapter left in the port draws a little power with the car off. Unplug it if the car will sit for weeks.

## Repository layout

```
lib/sentinel/   Portable core: ELM327 driver, baseline, rules, model request builder. No Arduino code.
src/            ESP32 firmware: Bluetooth, WiFi, notifications, web server.
sim/            Desktop scenario runner used for regression tests.
test/           Unit and scenario tests.
web/            The dashboard (one HTML file, embedded in the firmware at build time).
docs/           Setup guide, design notes, VW specifics.
```

## Roadmap

1. Publish logged drive data from the GTI and tune thresholds against it.
2. On-device drive logging with replay through the test harness.
3. Confirm or replace the VW knock identifiers.
4. More vehicle profiles.

## Credits

Built on [ArduinoJson](https://github.com/bblanchon/ArduinoJson) (MIT), [NimBLE-Arduino](https://github.com/h2zero/NimBLE-Arduino) (Apache-2.0) and [Unity](https://github.com/ThrowTheSwitch/Unity) (MIT), all used as unmodified dependencies. No code was copied from other projects. The candidate VW knock identifiers were found in the documentation of [mqbtelemetryreader](https://github.com/Tristar10/mqbtelemetryreader), which credits the SimosTools parameter list.

## License

MIT. See [LICENSE](LICENSE).
