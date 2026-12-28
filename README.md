# Self-Balancing Robot (ESP32)

A two-wheeled robot that keeps itself upright. An MPU6050 measures the tilt, an ESP32 runs a PID controller 200 times per second, and a TB6612FNG drives two DC gear motors. It starts by itself when you stand it up, with no computer or cable.

![Live 3D view of the robot](docs/viewer.png)

## Features

- PID balancing with integral anti-windup and a fixed 5 ms control period
- Drift correction that keeps the robot near its place without wheel encoders
- Automatic start, and automatic restart after a fall
- Balance angle calibration with the BOOT button, saved in flash
- Motors stop on a fall, a sensor fault, a control loop stall, or 1 second at full power
- Live tuning from the Serial Monitor
- Live 3D view on a computer over Wi-Fi

## Hardware

| Part | Quantity |
|---|---|
| ESP32 board, 38 pins (NodeMCU ESP-32S) | 1 |
| MPU6050 accelerometer and gyroscope | 1 |
| TB6612FNG dual motor driver | 1 |
| DC gear motor with wheel | 2 |
| 18650 Li-ion cell, 3.7 V | 2 |
| 2-cell battery holder with switch (series, 7.4 V) | 1 |
| 5 V regulator for the ESP32 | 1 |
| Breadboard, jumper wires, three-deck chassis | 1 |

## Wiring

![Wiring diagram](docs/wiring_diagram.png)

| From | To |
|---|---|
| ESP32 GPIO 23 | MPU6050 SDA |
| ESP32 GPIO 22 | MPU6050 SCL |
| ESP32 GPIO 27 / 18 / 21 | TB6612FNG PWMA / AIN1 / AIN2 |
| ESP32 GPIO 32 / 25 / 14 | TB6612FNG PWMB / BIN1 / BIN2 |
| ESP32 3V3 | MPU6050 VCC, TB6612FNG VCC and STBY |
| Battery + | TB6612FNG VM and regulator input |
| Regulator 5 V output | ESP32 5V |
| GND | Common to the battery, regulator, ESP32, driver and sensor |
| TB6612FNG AO1 / AO2 | Motor A |
| TB6612FNG BO1 / BO2 | Motor B |

> **Warning**
> - Never connect the battery directly to the ESP32 or to the driver's VCC.
> - Make sure the regulator output is 5 V before connecting it to the ESP32.
> - Disconnect the regulator from the ESP32 5V pin before plugging in USB.

## Setup

1. In the Arduino IDE, install the **esp32** boards package by Espressif, version 3.x (tested with 3.2.0). No other library is needed.
2. Select the board **ESP32 Dev Module** and your COM port.
3. With the wheels off the ground, check the hardware with `tests/sensor_test` and `tests/motor_test`. If a wheel turns the wrong way, change `MOTOR_A_INVERT` or `MOTOR_B_INVERT` in both `motor_test.ino` and `SelfBalancingRobot/Config.h`.
4. Upload `tests/calibration_test`, hold the robot upright and send `c`. This is needed once; the result stays in flash.
5. Open and upload `SelfBalancingRobot/SelfBalancingRobot.ino`.
6. First run on a new robot: keep it leaning over and send `x`, so it does not start. Hold it upright with the wheels in the air and send `h`. Both wheels must turn toward the side it leans to. Send `x`, lean it over and press EN to return to normal.

The Serial Monitor runs at **115200** baud.

## Use

1. Lay the robot over and switch it on. The blue LED blinks slowly.
2. Stand it upright on a flat floor. The motors start after half a second.
3. If it falls, lean it over and stand it up again.

**Setting the balance point:** do this after any change in weight. Press BOOT, then hold the robot where it falls to neither side while the LED blinks fast. Keep it still while the LED stays on. The LED turns off for a second when the value is saved.

| Blue LED | Meaning |
|---|---|
| Slow blink | Waiting to be held upright |
| On | Balancing |
| Fast blink | Sensor not answering, not calibrated, or BOOT calibration running |
| Off | Stopped by a command, or the program is not running |

## Tuning

Values sent from the Serial Monitor last until the next restart. To keep one, change its default in `Config.h`.

| Command | Meaning | Default |
|---|---|---|
| `p25` | Kp: strength of the reaction to a lean | 25 |
| `i150` | Ki: removes a small steady lean | 150 |
| `d0.8` | Kd: damps the motion | 0.8 |
| `m30` | Minimum PWM that turns the wheels | 30 |
| `v3` | Speed brake: leans back as the robot speeds up | 3 |
| `b3` | Drift correction: learns the true balance angle | 3 |
| `t0` | Trim of the balance angle, in degrees | 0 |
| `s` | Show the settings | |
| `x` / `g` | Stop / start | |
| `h` | Direction check, wheels in the air | |
| `n` / `y` | Lock / unlock balancing (saved in flash) | |

## Live 3D view

`viewer/SelfBalance.py` shows the robot moving in 3D, with its tilt and state. The window adapts to the screen size. The robot only sends data; the viewer cannot control it.

1. Install Python (tested with 3.11), then the library:
   ```
   pip install -r viewer/requirements.txt
   ```
2. Switch the robot on and connect the computer to the Wi-Fi network `BalanceRobot`, password `balance123`. This network has no internet.
3. Start the viewer. It opens in the browser:
   ```
   python viewer/SelfBalance.py
   ```

Until the robot is connected, the model does not move.

- If it stays on "NOT CONNECTED", allow Python through the Windows firewall and check that the computer is still on the robot's network.
- The heading comes from the gyroscope alone and drifts slowly. Press **Reset heading** to correct it.
- The wheels turn according to the motor command, because the motors have no encoders.
- The network name and password are in `Config.h`. Set `ENABLE_TELEMETRY` to `0` there to turn Wi-Fi off.

## Project structure

```
SelfBalancingRobot/   Main sketch
  Config.h            Pins and all settings
  Balance.ino         PID, drift correction, start and stop
  Sensor.ino          MPU6050
  Motors.ino          TB6612FNG
  Calibration.ino     Flash storage and BOOT button
  Commands.ino        Serial commands
  Telemetry.ino       Wi-Fi data for the 3D view
viewer/               3D view (Python)
tests/                Standalone hardware tests
docs/                 Wiring diagram
```

## Limitations

The motors have no encoders, so the robot stays near its place but does not return to an exact spot after a push.

## License

GNU General Public License v3.0. See [LICENSE](LICENSE).
