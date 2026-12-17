# Ultrasonic Radar Sensor + 3D-Printed Enclosure

An Arduino ultrasonic radar prototype that sweeps an HC-SR04-style distance sensor with a servo and sends measurements to a Processing visualization. The repository also includes STL parts for a 3D-printed enclosure and model.

<img width="960" height="838" alt="image" src="https://github.com/user-attachments/assets/dfb0ef91-8bbd-4581-9361-b4b1e75ca040" />


## Features

- 180-degree servo sweep with configurable step size
- Ultrasonic distance measurements using three-pulse median/consistency filtering
- Temperature-compensated sound-speed calculation
- Serial control commands for temperature, pause/resume, reset, and ping interval
- Processing radar display, distance history, statistics, and CSV logging
- Split 3D-printable enclosure/model parts plus a full assembled STL

## Repository Contents

| File | Purpose |
| --- | --- |
| `radar_arduino_IDE.ino` | Arduino firmware |
| `radar_arduino_processing.pde` | Processing desktop visualization |
| `FULL RADAR MODEL.stl` | Full 3D model |
| `radar_1_base.stl` | Base enclosure/model part |
| `radar_2_lid_lattice_dial.stl` | Lid/lattice/dial part |
| `radar_3_deck.stl` | Deck part |
| `radar_4_head.stl` | Sensor head part |
| `radar_5_wing_right.stl` | Right wing |
| `radar_6_wing_left.stl` | Left wing |

## Hardware

- Arduino-compatible board
- HC-SR04-compatible ultrasonic sensor
- Servo motor compatible with your Arduino and power supply
- 3D printer and filament for the STL parts
- Jumper wires and suitable 5 V supply

### Default Pin Connections

| Component | Arduino pin |
| --- | --- |
| Ultrasonic trigger | Digital 10 |
| Ultrasonic echo | Digital 11 |
| Servo signal | Digital 12 |
| Ultrasonic and servo power/ground | Match component ratings and use a common ground |

Power the servo separately when its stall/current draw exceeds the Arduino 5 V supply. Confirm that every component shares a common ground.

## Software Requirements

- Arduino IDE
- Processing 4 (or a compatible recent Processing release)
- Processing Serial library (included with standard Processing installations)

## Setup

### 1. Upload the firmware

1. Open `radar_arduino_IDE.ino` in the Arduino IDE.
2. Select the board and port used for your Arduino.
3. Compile and upload the sketch.
4. Set the Arduino serial monitor baud rate to `115200` if you need to inspect the firmware directly.

The firmware uses servo pin 12, trigger pin 10, and echo pin 11. If your wiring or board differs, update the pin constants near the top of the `.ino` file.

### 2. Run the Processing visualization

1. Open `radar_arduino_processing.pde` in Processing.
2. Run the sketch.
3. The sketch automatically tries to select a likely serial port. If the wrong port is selected, use the in-app serial-port controls or set `PORT_NAME` near the top of the sketch.

The Processing sketch uses a `115200` baud serial connection and full-screen mode. Press `Esc` to exit.

## Serial Protocol

The Arduino sends:

- `I,0,0,<paused>,<temperature>,<sound_speed>,<ping_interval>` status lines
- `D,<angle>,<filtered_distance>,<raw_distance>,<echo_us>,<confidence>` measurement lines

It accepts simple newline-terminated commands:

| Command | Action |
| --- | --- |
| `T<degrees C>` | Set temperature, for example `T25` |
| `P1` / `P0` | Pause / resume |
| `R` | Reset sweep |
| `N<ms>` | Set ping interval (firmware limits: 40-1000 ms) |

## 3D Printing

The STL folder/file set can be opened in a slicer such as Cura, PrusaSlicer, or Bambu Studio. Print settings depend on your printer and the exact model; calibrate fit and tolerances before final assembly. The split files are intended as the modular print set, while `FULL RADAR MODEL.stl` is provided for reference/one-piece printing.

<img width="900" height="900" alt="image" src="https://github.com/user-attachments/assets/64c2bc51-52c6-45a3-8dd7-268c10e7c203" />

## Notes

- Ultrasonic range and accuracy depend on sensor quality, angle, surface reflectivity, wiring, and ambient conditions.
- Check servo voltage and current requirements before connecting it.
- If measurements appear unstable, verify that echo/trigger wiring is correct and that the sensor is not receiving electrical noise from the servo.

## Contributing

Issues and pull requests are welcome. Please describe the hardware board, sensor/servo models, software versions, wiring changes, and steps needed to reproduce any problem.

## License

No license is currently included. A license determines whether and how others may reuse, modify, and distribute this project. Add a license file (and update this section) before inviting reuse.
