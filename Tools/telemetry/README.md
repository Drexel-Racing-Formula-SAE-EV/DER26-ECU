# Live CAN from the car

A Raspberry Pi on the car saves every CAN message and shows the values on a web page. It only listens: there is no code that sends a CAN message, and the adapter is set to listen-only.

```text
car's CAN, 1 Mbit/s -> CANable -> Raspberry Pi -> WiFi or 4G -> page on a laptop or phone
                                       |
                                       +-> log of every message
```

## Try it without the car

On any computer with Python 3.9 or newer:

```bash
python3 Tools/telemetry/demo_log.py demo.BIN
python3 Tools/telemetry/telemetry.py --replay demo.BIN
```

Open <http://localhost:8080>. The demo's numbers are invented. `--replay` also plays a real `CAN###.BIN` of the ECU or `PI####.BIN` of the Pi.

## Set up the Pi, once

1. Install Raspberry Pi OS (Lite is enough), with WiFi and SSH set in the Raspberry Pi Imager.
2. Copy this repository to the Pi and run `sudo bash Tools/telemetry/install.sh`. It needs no other packages. After a `git pull`, run it again.
3. Plug in the CANable. Open `http://<name of the Pi>.local:8080` on the same WiFi.

It starts by itself at every boot. `journalctl -u der-telemetry -e` shows what is wrong, if something is.

**CANable firmware.** Both kinds work, and the page shows which mode is on:

| Firmware | Shows up as | Listen-only |
|---|---|---|
| candleLight, recommended | `can0` | checked after every start; without it the adapter stays off |
| slcan, what CANables are often sold with | serial port | asked for (`M1`), but this firmware can't confirm it |

## On the car

- **Take off the CANable's 120 ohm jumper.** With the car off, CANH to CANL must still read about 60 ohm with the adapter connected.
- Connect CANH, CANL and GND. Keep the wires from the car's bus to the adapter short, under 30 cm.
- Power the Pi from the low-voltage battery through a 5 V, 3 A converter, on the same ground as the ECU. Fuse it. Never connect any of this to the high-voltage side.
- A CANable that isn't isolated is fine this way. Don't plug a mains-powered charger, screen or laptop into the Pi while it is on the car.
- First time: wheels up. Compare the CAN error counters of the ECU and the AMS with the adapter connected and not connected. They must not go up.

## See it while driving

- **Whole track:** the Pi joins a phone hotspot or 4G stick in the car. Install [Tailscale](https://tailscale.com/download) on the Pi and on the pit laptop, in the same account, and open `http://<name of the Pi>:8080`. The page needs no port open to the internet.
- **Near the pit:** the Pi and the laptop on the same WiFi. The range is limited.

When the connection drops, the page says so and greys out old numbers. When it is back, the charts fill the gap from the Pi's last 5 minutes. The log on the Pi has no gap. Everyone on the same network can open the page and download logs, but nobody can change anything with it.

## Logs

`~/can-logs/PI0001.BIN` and so on, a new file after 10 s without CAN. Get them from the page's Logs tab. The format is the one of the ECU's `CAN###.BIN`:

```bash
python Tools/logs/decode_can_log.py PI0001.BIN --plot
```

Every message is saved, known or not. A power cut costs about the last second. Saving stops, with a warning on the page, when less than 300 MB is free. Old logs are never deleted.

## New messages

Messages in `can/*.dbc` show up under *All values* by themselves, multiplexed ones too. Run `install.sh` again to copy the new list to the Pi. An ID that nobody knows is on the *Messages* tab as raw bytes.
