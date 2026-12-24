# 2017 VW GTI (MK7) notes

Engine: 2.0 TSI, EA888 Gen 3. Engine computer: Continental Simos 18. Diagnostics run over CAN at 500 kbit/s with 11-bit identifiers; the engine computer listens on `7E0` and answers on `7E8`.

## What is verified and what is not

| Data | Request | Source | Status |
|---|---|---|---|
| RPM, load, coolant, intake temp, manifold pressure, timing advance, fuel trims, speed, throttle, pedal, airflow, voltage, ambient temp | Service `01`, standard PIDs | SAE J1979 | Standard. Formulas are unit-tested. Which of them this car answers is checked at start-up. Not yet read from a real GTI by this project. |
| Knock retard, cylinders 1 to 4 | Service `22`, identifiers `200A`, `200B`, `200C`, `200D`; signed 16-bit, 0.01 degree per count | Listed by the [mqbtelemetryreader](https://github.com/Tristar10/mqbtelemetryreader) project, which credits the SimosTools parameter list and itself marks its diagnostic reads as untested in a car | **Unverified.** Not confirmed on any car by this project. The target of that source is an Audi TT with Simos 18.10; the 2017 GTI is believed to use Simos 18.1, which may differ. |

Why knock is hard: the standard OBD2 data set has no knock reading. Manufacturers expose it through their own identifiers, and VW does not publish them.

## How the firmware handles the uncertainty

- At start-up it sends every request once. Anything the car refuses is dropped and listed in the serial log as `not available`.
- If the knock identifiers are refused, the monitor falls back to a method that needs only standard data: it learns the normal ignition timing for each speed-and-load cell, and treats timing sitting well below that as "the engine computer is pulling timing".
- The decoder takes the magnitude of the value, because the sign convention is not confirmed either.

## How to verify the knock identifiers on your car

1. Do the first-drive check in [SETUP.md](SETUP.md) and see whether the log says `knock: direct`.
2. If it does, the car answers those identifiers, but that does not prove they mean knock retard. Compare with a tool that is known to be right: OBDeleven and VCDS can show per-cylinder ignition retard in the engine module's live data. At warm idle both should read 0. On a hard pull in a high gear on a hot day both should show the same small non-zero values on the same cylinders.
3. If the values disagree, or the car refuses the requests, the identifiers need replacing. Change the four lines in `lib/sentinel/src/sentinel/pids.cpp`.

## EA888 context the model is given

The model is told the engine family so its explanations can mention known weak points when the evidence fits, for example the thermostat housing and water pump, PCV valve, and intake carbon build-up on direct-injection engines. It is instructed to treat the readings in the alert as the only facts it has.
