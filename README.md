# Spider Robot - ESP32 phone control

A four-legged robot with 8 servos, driven from a phone over WiFi. It uses an ESP32 and a PCA9685 servo driver. No app and no extra Arduino libraries are needed.

## Parts

- ESP32 DevKit (ESP32-WROOM-32, 4MB)
- PCA9685 16-channel servo driver
- 8 servos (4 hips, 4 knees)
- Battery or DC supply, switch, and a step-down converter set to 5-6V
- 3D-printed body and legs

## Wiring

![Wiring diagram](docs/images/wiring_diagram.png)

| PCA9685 | Connect to |
|---|---|
| VCC | ESP32 3V3 |
| GND | ESP32 GND |
| SDA | ESP32 GPIO21 |
| SCL | ESP32 GPIO22 |
| V+ (screw terminal) | Converter output + (5-6V) |
| GND (screw terminal) | Converter output - |

**Before switching on:**

- Set the converter to 5-6V with a multimeter **before** connecting the servo board.
- Never connect servo power (V+) to the ESP32.
- Switch off USB and servo power before moving any wire.

## Servo channels

![Servo channel map](docs/images/servo_channels.png)

| Leg | Hip | Knee |
|---|---|---|
| Front right | CH0 | CH4 |
| Rear right | CH1 | CH5 |
| Front left | CH2 | CH6 |
| Rear left | CH3 | CH7 |

## Sketches

| Sketch | Use |
|---|---|
| [`all_channels_test`](all_channels_test/all_channels_test.ino) | Test servos one at a time from Serial Monitor (115200) |
| [`servo_home_position`](servo_home_position/servo_home_position.ino) | Hold all 8 servos at 90° while fitting the legs |
| [`spider_phone_drive`](spider_phone_drive/spider_phone_drive.ino) | Main program: drive the robot from a phone |

To upload, install the **esp32** boards package in Arduino IDE, open a sketch, choose **ESP32 Dev Module** and your port, then click **Upload**.

## First-time setup

1. Upload `servo_home_position`. **The servos start moving 3 seconds after power-up**, so take the legs off first.
2. When Serial Monitor says `Holding`, fit the legs with every foot pointing at the ground.
3. Switch off the power and tighten the screws.
4. Upload `spider_phone_drive`.

## Driving

1. Join the WiFi network `SpiderBot` (password `12345678`). Stay connected if the phone says there is no internet.
2. Open <http://192.168.4.1>.
3. Press **Stand**, then hold an arrow to walk or turn. Let go to stop.

| Button | Action |
|---|---|
| Arrows | Walk forward or back, turn left or right |
| Stand | Switch the servos on, one at a time, and stand |
| Sleep | Lower the body |
| Hello | Wave the front right leg |
| RELAX | Switch all servos off |

The robot stops by itself if the phone disconnects. Hold it in the air for the first test.

## Settings

Near the top of `spider_phone_drive.ino`:

| Setting | Purpose |
|---|---|
| `WIFI_NAME`, `WIFI_PASS` | Change these so other people can't drive the robot |
| `TRIM` | Correct small leg angle errors, in degrees |
| `REVERSED` | Reverse a servo's direction |
| `MOVE_STEP` | Movement speed (lower is slower) |

## Troubleshooting

| Problem | Check |
|---|---|
| `PCA9685 NOT FOUND` | SDA, SCL, VCC and GND wires |
| Servos don't move | 5-6V at V+, and that Stand was pressed |
| Robot stops and the servos go off | Servo supply too weak, or a loose wire |
| Upload fails | Close Serial Monitor, or hold BOOT while uploading |

## Credits

The walking steps, channel layout and servo calibration come from an existing spider robot sketch, which is not included here.
