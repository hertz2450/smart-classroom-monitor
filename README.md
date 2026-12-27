# Smart Classroom Air-Quality & Safety Monitor

A 3D-printed model classroom that reacts to heat, dry air, gas and fire. An Arduino UNO turns sensor readings into yes/no signals, and 19 logic gates on 7 chips decide what the room does.

![Inside the model classroom, seen from above](images/cover.jpg)

By **Osman Şanal**. Course project for MTE 293 Logic Design. [Watch the demo](docs/demo.mp4) or [read the report](docs/Project_Report.pdf).

## What it does

| Situation | Fan and window | Mist | Buzzer | Door |
|---|---|---|---|---|
| Hot or humid room | on | off | off | closed |
| Dry air, window shut | off | on | off | closed |
| Gas or bad air, class in session | on | off | on | opens |
| Gas or bad air, empty room | on | off | on | closed |
| Fire, class in session | off | on | on | opens |
| Fire, empty room | off | on | on | closed |

## Front panel

![Front panel with the LCD, class switch and status LEDs](images/front_panel.jpg)

The LCD shows live values and the LEDs show the gate outputs.

## How it works

![Block diagram](images/block_diagram.jpg)

```
DANGER   = GAS_HW + GAS_MCU + AIR_BAD
FAN_OUT  = (TEMP_HIGH + HUM_HIGH + DANGER) · FLAME_DO
EVACUATE = (DANGER + FIRE) · P
MIST_OUT = HUM_LOW · ¬W · ¬DANGER + FIRE
```

`P` is the class-in-session switch and `W` is the window sensor. `FLAME_DO` is active-LOW, so a flame switches the fan off.

![Gate paths](images/gate_paths.png)

## Results

- All 512 input combinations pass in simulation.
- The door is fully open about one second after the alarm, measured from video.

![Measured results](images/measured_results.jpg)

## Hardware

- Arduino UNO, 16×2 I²C LCD, two SG90 servos
- DHT22, MQ-2, MQ-135, flame sensor, reed switch, class switch
- 74HC04, 2 × 74HC32, 74HC08, CD4081, CD4070, CD4077
- 5 V fan and ultrasonic mist module, each on an IRF520 MOSFET module
- Separate 5 V 3 A supply for the fan, mist module and servos

| Pin | Function | Pin | Function |
|---|---|---|---|
| D2 | flame sensor | D10 | door servo |
| D3 | HUM_LOW flag | D11 | class switch (read) |
| D4 | TEMP_HIGH flag | D12 | DANGER2 (read) |
| D5 | HUM_HIGH flag | D13 | buzzer − (buzzer + to 5 V) |
| D6 | GAS_MCU flag | A0 | MQ-2 analog |
| D7 | AIR_BAD flag | A1 | MQ-135 analog |
| D8 | DHT22 data | A2 / A3 | FAN_OUT / EVACUATE (read) |
| D9 | window servo | A4 / A5 | LCD SDA / SCL |

## Build it

1. Print the parts in `cad/stl`. Editable versions are in `cad/step`.
2. Follow the 3D wiring guide: download `docs/assembly_guide.html` and open it in a browser.
3. Check the parts one by one with the sketches in `tests`.

Two notes from our build:

- **Mist module:** ours needed a button press after every power-up. A 22 µF capacitor across the button, with a 100 kΩ resistor in parallel, starts it automatically.
- **Breadboard:** the power rails are split in the middle. Bridge both halves before wiring.

## Files

| Folder | Contents |
|---|---|
| `classroom_monitor` | Arduino program |
| `tests` | small sketches for the sensors, LEDs, drivers, servos and logic levels |
| `simulation` | gate-level circuit for Digital |
| `cad` | 3D-printable parts (STL) and editable parts (STEP) |
| `docs` | report, demo video and wiring guide |

## Run it

1. Install the DHT sensor library (Adafruit) and LiquidCrystal I2C in the Arduino IDE.
2. Open `classroom_monitor/classroom_monitor.ino` and upload it to an Arduino UNO.
3. Wait 30 seconds in clean air while the gas sensors warm up.

To run the simulation, open `simulation/Smart_Classroom_Monitor.dig` in [Digital](https://github.com/hneemann/Digital) and run its test case.

## Limitations

This is a course prototype, not a certified safety device. Do not rely on it for real gas or fire protection.

- The MQ sensors are not calibrated, so the ppm values are estimates.
- The buzzer and servos depend on the Arduino. Without it, only the fan, mist and LEDs respond.

## License

[MIT](LICENSE)
