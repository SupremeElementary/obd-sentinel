# How it works

## One code base, three places it runs

All decision-making lives in `lib/sentinel`, which is plain C++ with no hardware dependencies. The firmware, the desktop simulator and the tests all link the same library. The only parts that differ are the byte pipe to the adapter (Bluetooth on the ESP32, a simulated adapter on a PC) and the clock.

```
                 +--------------------- lib/sentinel ----------------------+
 adapter bytes ->| Elm327 -> Poller -> Sample -> Detector -> Alert -> JSON  |-> notifier / dashboard
                 |                        ^         |                        |
                 |                     Baseline <---+ (learn if healthy)     |
                 +-----------------------------------------------------------+
   ESP32: BleLink + millis()          PC: FakeElm + simulated Car + virtual clock
```

That is why simulation results say something about the firmware: the simulated car is read through the same ELM327 text protocol, by the same parser, as a real one.

## Talking to the car

`Elm327` sets the adapter up once (`ATZ`, echo off, CAN 500 kbit/s, talk only to the engine computer) and then sends one short request per reading: `010C` for RPM, `22200A` for a manufacturer-specific identifier. `parse_reply` accepts only a reply that matches the request, so a late answer to an earlier question cannot be mistaken for the current one.

`Poller` asks for fast-changing readings every cycle and slow ones (coolant, long-term trim, ambient) every fifth or tenth. At start-up it probes every request and drops what the car refuses.

## The baseline

A reading only means something in context. Ten degrees of timing is normal at full load and alarming at light cruise. So the baseline is a grid: 8 engine-speed bands by 6 load bands. Each of the 48 cells keeps a running mean and variance for ignition timing, manifold pressure, airflow, short-term fuel trim and knock retard.

Alongside the grid are a few car-wide values: warm coolant temperature, long-term fuel trim, running voltage, intake temperature rise over ambient, warm-up time, and manifold pressure at full throttle for each speed band.

Three choices matter:

- **Several drives before a cell is trusted.** Forty samples from one steady stretch of motorway describe one throttle position, not the cell. Requiring three separate drives fixed false alerts that showed up in simulation.
- **Capped memory.** After a cap, each statistic becomes an exponential average, so the baseline follows slow, legitimate change such as seasons and ageing.
- **Faults are not learned.** A sample is skipped if any rule condition is true, if timing looks pulled, or if it is a strong outlier for a trusted cell. A test drives ten times with a boost leak and checks that the tenth is still reported.

"Full throttle" is also learned: pedal sensors rarely read a clean 0 to 100, so the monitor tracks the highest pedal value it has seen and treats 92% of that as floored.

## Rules

Each rule is a condition over the current sample in context. A condition has to stay true for a hold time (1.5 seconds for low boost, 2 minutes for fuel trim drift) before the rule fires, and a fired rule stays quiet for ten minutes. Thresholds are in `Config` in `detector.h`.

Knock evidence comes from one of two sources:

1. **Direct**: the engine computer's per-cylinder knock retard, if the car answers those requests. Works from the first minute.
2. **Inferred**: with no direct reading, ignition timing at least 2.5 standard deviations below the learned value for the cell, in steady conditions. This needs a trusted cell, and the rule adds 1.5 degrees of margin because the engine computer also trims timing for intake temperature alone.

## Explaining an alert

Detection never waits for the network. When an alert fires it is shown on the dashboard and queued for the notify task, which:

1. sends critical alerts to the phone immediately with the built-in text;
2. builds a request containing the alert, each piece of evidence with its learned normal value, the vehicle description, and how mature the baseline is;
3. asks the model for a headline, a short explanation, up to three likely causes, one action, and an urgency level;
4. pushes the result to the phone, or falls back to the built-in text if the call fails.

With Claude the reply format is enforced by the API (structured outputs), so the device always receives the same JSON shape. The reply is used only when the API reports a normal completion; truncated, refused or schema-failed replies are discarded. For other providers the same prompt asks for JSON and the parser tolerates surrounding text.

The model explains; it does not decide. Whether an alert fires is deterministic code on the device.

## Changing the model

Edit three lines in `src/my_config.h`: provider, model and base URL. `claude-haiku-5-5` is about 100 times cheaper than the default and suits this task. Any OpenAI-compatible endpoint (Meta Muse, OpenRouter, a local server) works through the second provider.

## Adding a car

Add a `VehicleProfile` in `pids.cpp`: a name, a one-line engine description for the model, the CAN addresses, and the list of requests. Standard PIDs can be reused as they are. Mark anything manufacturer-specific `verified = false` until it has been checked on a car.
