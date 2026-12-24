# Setup guide

This takes you from a box of parts to alerts on your phone. No electronics experience is needed and there is no soldering. Budget about an hour.

Nothing here has been run on real hardware yet (see the README), so treat the first install as a test. The "First drive" section tells you what to look for and what to send back if something does not match.

## 1. Parts

| Part | Notes |
|---|---|
| Veepeak OBDCheck BLE+ | Bluetooth Low Energy OBD2 adapter. Other BLE ELM327 adapters should work; classic-Bluetooth-only and WiFi adapters will not. |
| ESP32-S3-DevKitC-1 | Any memory size. Get one with the header pins already soldered, or with no pins at all; you do not need them. |
| USB-C data cable | Some cables are charge-only. If your computer does not see the board, try another cable first. |
| USB power in the car | A USB port or a 12 V USB adapter. |

## 2. Install the tools (once)

1. Install [Visual Studio Code](https://code.visualstudio.com/).
2. In VS Code open Extensions (the four-squares icon), search for **PlatformIO IDE**, and install it. Restart VS Code when it asks.
3. Download this repository (green **Code** button on GitHub, then **Download ZIP**, and unzip it), or clone it with git.
4. In VS Code: **File > Open Folder** and pick the `obd-sentinel` folder. PlatformIO spends a few minutes downloading the ESP32 toolchain the first time.

## 3. Your settings

1. In the `src` folder, make a copy of `config.example.h` and name it `my_config.h`.
2. Open `my_config.h` and fill in:
   - `WIFI_SSID` and `WIFI_PASSWORD`: your phone's hotspot. The ESP32 only uses 2.4 GHz. On an iPhone, turn on **Maximize Compatibility** under Personal Hotspot.
   - `LLM_API_KEY`: optional. Create a key at [platform.claude.com](https://platform.claude.com) and set a low monthly spend limit on it. Leave it empty to run with the built-in alert text.
   - `NTFY_TOPIC`: optional, for phone notifications. Install the **ntfy** app (iOS or Android), tap **+**, and subscribe to a long random topic name such as `gti-7f3k9q2x-alerts`. Put the same name here. Anyone who guesses the topic can read your alerts, so do not use something obvious.

`my_config.h` is ignored by git, so these never get pushed to GitHub.

## 4. Flash the board

1. Plug the board into your computer using the USB-C port labelled **UART** (the board has two ports).
2. In VS Code, click the **right arrow** in the blue bar at the bottom (PlatformIO: Upload).
3. Wait for `SUCCESS`. If it stalls at `Connecting...`, hold the **BOOT** button on the board, tap **RESET**, release **BOOT**, and upload again.
4. Click the **plug** icon in the bottom bar (Serial Monitor). You should see:

```
OBD Sentinel  |  2017 Volkswagen GTI (MK7)
[baseline] none stored; starting to learn from scratch
[wifi] connected. Dashboard: http://192.168.x.x/  or  http://obd-sentinel.local/
[ble] saw ...
```

If your phone hotspot is on, open that address in the phone's browser to see the dashboard.

## 5. In the car

1. Plug the Veepeak adapter into the OBD2 port. It is under the dash on the driver's side, above the pedals.
2. Power the ESP32 from a USB port and turn on your phone hotspot.
3. Start the engine.

The light on the board tells you where it is:

| Light | Meaning |
|---|---|
| Blue | Looking for the adapter |
| Purple | Adapter found, setting it up |
| Amber | Adapter ready, waiting for the engine |
| Green | Monitoring |
| Red | An alert fired in the last minute |

No light at all usually means the LED is on the other pin: change `STATUS_LED_PIN` from 48 to 38 in `my_config.h` and flash again.

## 6. First drive: what to check

Do the first drive with a laptop connected to the board's UART port and the Serial Monitor open, engine idling in the driveway. The log answers the open questions about this hardware combination:

1. **Does the adapter connect?** Look for `[ble] connecting to "..."` then `[ble] service ... write ... notify ...`. If your adapter never appears as a match, every device seen is listed as `[ble] saw ...`; add a word from its name to `ADAPTER_NAME_HINTS`.
2. **Does the car answer?** Look for `[obd] car answers N of 18 requests`.
3. **Does the GTI report knock directly?** The same line ends with `knock: direct` or `knock: inferred from timing`. Requests the car refused are listed as `not available: 22200A` and so on. If all four `22200x` requests are refused, the identifiers are wrong for your engine computer and the monitor uses the timing-based fallback. See [VW_GTI.md](VW_GTI.md).
4. **Do the numbers look sane?** Open the dashboard. Idle should show roughly 700 to 900 rpm, coolant climbing toward 90 C, voltage around 14 V.

Copy the first 60 lines of that log somewhere safe. They are the fastest way to diagnose anything that is off.

## 7. Learning period

The monitor starts with an empty baseline. Rules with absolute limits (lean under load, overheating, charging, direct knock) work from the first minute. Rules that compare against "normal for this car" switch on per operating point, once that point has at least 40 samples from three or more separate drives. For everyday driving that is roughly a week. The dashboard shows progress, and the grid at the bottom shows which conditions are trusted.

If the car is already unhealthy while learning, that becomes the baseline. After a repair, a tune or a hardware change, use **Forget learned baseline** on the dashboard.

## Troubleshooting

| Symptom | Try |
|---|---|
| Computer does not see the board | Different cable; the other USB-C port; on Windows install the CP210x or CH343 driver |
| Stays blue | Adapter not powered (some need ignition on); adapter already connected to a phone app, so close it; name not matched, see step 6.1 |
| Purple, then back to blue | The adapter rejected a setup command. Note the last `[elm]` line |
| Stays amber | Ignition is off, or the car did not answer. The firmware assumes 500 kbit/s 11-bit CAN, which is right for the GTI |
| No notifications | Hotspot on? Topic identical in the app and in `my_config.h`? `[push] failed` in the log shows the error code |
| `[llm] HTTP 401` | API key is wrong |
| Dashboard address does not open | The phone must be the hotspot the board joined. Use the numeric address from the log if `obd-sentinel.local` fails |
