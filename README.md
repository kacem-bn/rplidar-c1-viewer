# RPLIDAR C1 Viewer

[![Build](https://github.com/kacem-bn/rplidar-c1-viewer/actions/workflows/build.yml/badge.svg)](https://github.com/kacem-bn/rplidar-c1-viewer/actions/workflows/build.yml)

> **macOS only.** This app does not work on Ubuntu, Windows or the Arduino UNO Q.

A small Mac app that shows live data from a Slamtec RPLIDAR C1 connected by USB. It shows real
sensor readings only, never simulated data. **ROS 2 is not needed.**

This is an unofficial project. It is not affiliated with or endorsed by Slamtec.

![RPLIDAR C1 Viewer showing a live scan of a room](docs/images/screenshot.png)

<!-- When docs/images/demo.gif exists, remove the comment marks from the next line:
![Live scan in motion](docs/images/demo.gif)
-->

## Why I made this

I couldn't find an application to test my lidar on my Mac, so I built my own. I share it here so everyone can use it for free for noncommercial purposes.

## What it shows

- A live view from above, with distance rings and angles
- Scan frequency, and the minimum and maximum distance over the last second
- The number of points with a distance
- The sensor model, firmware, health, port and baud rate

## What you need

- An RPLIDAR C1 and its USB adapter
- A USB cable that carries data, not only power
- A Mac (see the table)
- Apple's command-line tools

<!-- When docs/images/setup.jpg exists, remove the comment marks from the next line:
![RPLIDAR C1 connected to a Mac by USB](docs/images/setup.jpg)
-->

| System | Status |
|---|---|
| macOS 14.8.9, Intel Mac | Tested with a real RPLIDAR C1 (firmware 1.02) |
| Other macOS versions | Not tested. The code needs macOS 12 or later |
| Apple Silicon Macs | Builds automatically on GitHub. Not tested with a real lidar |
| Ubuntu | Not supported |
| Windows | Not supported |
| Arduino UNO Q | Not supported |

## Install

**1. Install Apple's command-line tools.** Open Terminal and run:

```bash
xcode-select --install
```

If it says they are already installed, continue.

**2. Download and build:**

```bash
git clone https://github.com/kacem-bn/rplidar-c1-viewer.git
cd rplidar-c1-viewer
./build.sh
```

This creates `RPLIDAR C1 Viewer.app` in the same folder. You can run it from there.

**3. Optional: install it.** This builds the app again, copies it to `~/Applications` and puts an alias on your
Desktop. It replaces an older version of this app. No password is needed.

```bash
./install.sh
```

## Run

1. Connect the RPLIDAR C1 to the Mac. On the tested Mac, no extra driver was needed.
2. Open the app: double-click it, or run `open "RPLIDAR C1 Viewer.app"` in the project folder.
3. Press **Start**. The motor starts, and the first points can take a few seconds.
4. Press **Stop** to stop the motor. Closing the window also stops it.

The app finds the serial port by itself.

### Choose the serial port yourself

The app looks for the USB ID `10c4:ea60`. This is a generic ID, also used by many ESP32 boards. If several
matching devices are connected, the app lists them and does not choose one. If the device is not an RPLIDAR, the
app shows an error. This was tested with simulated devices. A real ESP32 board with the same USB chip was not tested.

To find the right port, run this command with the lidar unplugged, then again with it connected. The new
name is the lidar:

```bash
ls /dev/cu.*
```

Then start the app from the project folder with that name:

```bash
"./RPLIDAR C1 Viewer.app/Contents/MacOS/c1_viewer" --port /dev/cu.usbserial-XXXX
```

## Options

| Option | Meaning | Default |
|---|---|---|
| `--port PORT` | Serial port of the lidar | Found by USB ID |
| `--baud RATE` | Baud rate. The C1 uses only 460800 | 460800 |
| `--self-test FOLDER` | **Starts the motor**, scans twice in about 25 seconds and saves pictures of the window in an existing folder. Exits with an error code if the scan fails or gives no points | Off |
| `--help` | Shows the options | |

## Controls

| Control | Keyboard | Action |
|---|---|---|
| Start | Return or Cmd+R | Start the motor and the scan |
| Stop | Esc or Cmd+. | Stop the scan and the motor |
| Display range | | Auto, or 1, 2, 4, 8 or 16 m. Auto fits 90% of the points |
| Close window | Cmd+W | Stop the motor and quit |
| Quit | Cmd+Q | Stop the motor and quit |

## Read the picture

| On screen | Meaning |
|---|---|
| Centre dot | The sensor, seen from above |
| 0° at the top | The sensor's zero-degree marker. Angles go clockwise |
| Bright points | The latest turn. Faded points are from the four turns before it |
| Orange to blue | Near to far |
| White circle | The nearest point in the latest turn |

Distances are not filtered, so some stray points can appear.

## Troubleshooting

**No sensor detected, or port not found**
- Check the cable, and try another USB port on the Mac.
- Run `ls /dev/cu.*`. If no new port appears when you connect the lidar, the Mac does not see the adapter.
- If you used `--port`, check the name. It can change on another USB port.

**Permission denied ("This Mac account is not allowed to use ...")**
- Unplug the lidar and connect it again.
- Check the port with `ls -l /dev/cu.*`. The app needs read and write access. Do not run it with `sudo`.

**The sensor is being used by another program**
- Close the program named in the message. Only one program can read the lidar at a time.

**The device did not answer like an RPLIDAR**
- The port may belong to another device, such as an ESP32 board. Use `--port` to choose the lidar.
- Wrong baud rate: start the app without `--baud`. The C1 uses 460800.
- Unplug the lidar, wait a few seconds and connect it again.

**No points displayed**
- Wait a few seconds after pressing Start, and check that the motor turns.
- Set the display range to Auto. With a small range, far points are hidden.
- Remove anything that covers the sensor.

## Uninstall

Quit the app, then run:

```bash
rm -rf ~/Applications/"RPLIDAR C1 Viewer.app"
rm -f ~/Desktop/"RPLIDAR C1 Viewer"
defaults delete local.rplidar-c1-viewer
```

The last command deletes the saved window position. It is fine if it says that nothing was found. You can then
delete the `rplidar-c1-viewer` folder.

## License and credits

- The viewer is by Kacem Ben Messaoud, under the [PolyForm Noncommercial License 1.0.0](LICENSE). You can use, change
  and share it for any noncommercial purpose, but commercial use needs my permission. To ask, open an issue on GitHub.
- Version 1.0.0 was released under the MIT License, and that version stays under MIT.
- `third_party/rplidar_sdk` contains part of the **Slamtec RPLIDAR SDK, version 2.1.0**. It is copyright RoboPeak
  Team and Shanghai Slamtec Co., Ltd., under its own [BSD license](third_party/rplidar_sdk/LICENSE). The files are
  unchanged. They come from the `sdk` folder of
  [Slamtec/rplidar_ros](https://github.com/Slamtec/rplidar_ros), commit
  [`24cc9b6`](https://github.com/Slamtec/rplidar_ros/commit/24cc9b6dea97e045bda1408eaa867ce730fd3fc3). Only the files
  needed on macOS are included.

RPLIDAR and Slamtec are names of their owner. They are used here only to say which sensor the app works with.
