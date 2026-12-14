# ⚖️ ESP32 Self-Balancing Robot

A high-performance **two-wheeled self-balancing robot** built around the **ESP32**, an **MPU6050** IMU, and a **TB6612FNG** motor driver. It uses a **Kalman filter** for clean tilt estimation, a **PID controller running at 200 Hz**, Bluetooth remote control, and **live PID tuning over Bluetooth** — no need to re-flash while tuning.

---

## 📌 Features

- ⚡ **200 Hz fixed-rate control loop** for smooth, responsive balancing
- 🧭 **Kalman filter** fusing accelerometer and gyroscope (with automatic gyro bias estimation)
- 🎯 **PID balance control** with gyro-based derivative (no derivative kick)
- 🔁 **Anti-windup** on the integral term
- 🛡️ **Fall detection** — motors cut off beyond ±45° and auto-re-arm when upright
- 📡 **Bluetooth Classic remote control** (forward / back / left / right / stop)
- 🛑 **Command timeout** — robot stops if the remote disconnects
- 🔧 **Live PID tuning** over Bluetooth (no re-upload needed)
- ⚙️ **Auto zero-angle calibration** at boot
- 🔋 **Motor deadzone compensation** for smooth low-speed response
- 🔇 **20 kHz PWM** — inaudible motor whine

---

## 🧠 How It Works

```
   ┌──────────┐   accel + gyro   ┌─────────────┐  tilt angle   ┌─────────┐   PWM    ┌────────────┐
   │  MPU6050 │ ───────────────► │   Kalman    │ ────────────► │   PID   │ ───────► │  TB6612FNG │ ──► Wheels
   └──────────┘                  │   Filter    │   + gyro rate └─────────┘          └────────────┘
                                 └─────────────┘                    ▲
                                                                    │ gains / lean / turn
                                                              ┌─────┴──────┐
                                                              │ Bluetooth  │ ◄── Phone app
                                                              └────────────┘
```

**Balancing principle:** The robot is an inverted pendulum. When it leans forward, the wheels must drive forward to stay under the center of mass. The controller computes:

```
error   = tilt_angle - (trim + lean_command)
output  = Kp·error + I_term + Kd·gyro_rate
left    = output - turn
right   = output + turn
```

- **Positive output → forward.**
- **Lean command** (`F`/`B`) shifts the balance setpoint, making the robot accelerate in that direction.
- **Turn command** (`L`/`R`) creates a differential between wheels.

---

## 🧰 Hardware Requirements

| Component | Qty | Recommended Part | Notes |
|-----------|-----|------------------|-------|
| Microcontroller | 1 | ESP32 DevKit V1 (30-pin) | Any ESP32 with Bluetooth Classic |
| IMU | 1 | MPU6050 GY-521 module | MPU6500 also works |
| Motor driver | 1 | TB6612FNG | Better than L298N: lower drop, cooler |
| DC motors | 2 | N20 6V 300–600 RPM with encoder optional | Gearboxes help low-speed control |
| Wheels | 2 | 60–65 mm rubber wheels | Good grip is critical |
| Battery | 1 | 2S LiPo 7.4 V, 1000–2000 mAh | Keep the center of mass low |
| Voltage regulator | 1 | 5 V / 3.3 V buck converter | Powers ESP32 from LiPo |
| Power switch | 1 | SPDT toggle | |
| Chassis | 1 | Acrylic or 3D-printed | Two-layer, battery low |
| Jumper wires, screws, standoffs | — | — | |

---

## 🔌 Wiring

### ESP32 → MPU6050

| MPU6050 | ESP32 |
|---------|-------|
| VCC | 3V3 |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |

### ESP32 → TB6612FNG

| TB6612FNG | ESP32 | Function |
|-----------|-------|----------|
| AIN1 | GPIO 25 | Left motor direction |
| AIN2 | GPIO 26 | Left motor direction |
| PWMA | GPIO 27 | Left motor speed |
| BIN1 | GPIO 32 | Right motor direction |
| BIN2 | GPIO 33 | Right motor direction |
| PWMB | GPIO 14 | Right motor speed |
| STBY | GPIO 13 | Driver enable |
| GND | GND | Common ground |
| VCC | 3V3 | Logic supply |

### Power

| Connection | Notes |
|------------|-------|
| LiPo (+) → Switch → **VM** on TB6612 | Motor power (max 13.5 V) |
| LiPo (+) → Switch → Buck IN+ | Buck output → **VIN (5 V)** on ESP32 |
| TB6612 **VCC** | Logic supply from ESP32 3V3 |
| Motors → **A01/A02** (left), **B01/B02** (right) | Swap wires to reverse a motor |
| **All GNDs** | Common ground: ESP32, driver, buck, battery |

> ⚠️ **Important:** Never connect 5 V to an ESP32 GPIO. The ESP32 is 3.3 V logic. Keep the LiPo's low-voltage cutoff in mind; use a battery with protection.

---

## 🏗️ Mechanical Tips

- Mount the **battery low** and the **ESP32/IMU near the axle** to keep the center of mass as low as possible.
- Mount the MPU6050 **rigidly** and as close to the axle as possible. Vibration adds noise.
- Use **rubber tires** with good grip. Hard wheels slip and make balancing unstable.
- Balance the chassis left-right so the robot doesn't drift when upright.
- Keep the mechanical axle centered between the wheels.

---

## 💻 Software Setup

### 1. Install Arduino IDE
Download from [arduino.cc](https://www.arduino.cc/en/software).

### 2. Install ESP32 Board Support
1. Go to **File → Preferences**
2. Add this to *Additional Board Manager URLs*:
   ```
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```
3. Go to **Tools → Board → Boards Manager**, search **esp32** by Espressif, and install **version 3.x**.

### 3. Select Board
- **Tools → Board → ESP32 Arduino → ESP32 Dev Module**
- **Tools → Port** → select your COM port / `/dev/ttyUSB0`

> ✅ No external libraries needed. `Wire` and `BluetoothSerial` ship with the ESP32 core.

### 4. Upload
Open `SelfBalancingRobot.ino` and click **Upload**.

---

## 🚀 First Run

1. **Power on** with the robot **held upright and still** for about 3 seconds while it calibrates. The LED blinks during calibration.
2. Open the **Serial Monitor** at **115200 baud**. You should see the angle offset and the telemetry stream: `angle,rate,output`.
3. Connect your phone to **`ESP32-Balance-Bot`** via Bluetooth.
4. Place the robot on the ground and gently lean it forward by hand. **The wheels should spin forward** (under the robot).
   - If they spin the other way, flip `IMU_SIGN` **and** `GYRO_SIGN` in the code.
   - If only one motor is reversed, flip `LEFT_INVERT` or `RIGHT_INVERT`.
5. Tune the PID gains (see below).

---

## 🎛️ Bluetooth Commands

### Driving (single characters)

| Key | Action |
|-----|--------|
| `F` | Move forward (lean forward) |
| `B` | Move backward (lean back) |
| `L` | Turn left |
| `R` | Turn right |
| `S` | Stop |

> Send drive keys **repeatedly** while a button is held (for example, from a controller app with hold-to-drive buttons). If commands stop arriving for 300 ms, the robot stops automatically.

### Tuning (end with newline)

| Command | Example | Effect |
|---------|---------|--------|
| `P<value>` | `P18` | Set Kp |
| `I<value>` | `I0.5` | Set Ki |
| `D<value>` | `D1.2` | Set Kd |
| `T<value>` | `T-0.8` | Set balance trim (degrees) |
| `G` | `G` | Print current gains |

Responses are shown in the Serial Monitor and sent back to the Bluetooth app.

---

## 🎯 PID Tuning Guide

Tune in this order:

1. **Set `I0.0` and `D0.0`.** Start with the robot balanced by hand.
2. **Increase `Kp`** (e.g., `P10`, `P15`, `P20`...) until the robot reacts quickly but starts to oscillate.
3. **Back off `Kp`** by about 20%.
4. **Increase `Kd`** (`D0.5` → `D1.0` → `D1.5`) to damp the oscillation.
5. **Add a little `Ki`** (`I0.2` → `I0.5`) only if the robot slowly drifts or leans to one side.
6. **Fine-tune `Trim`** (`T`) so the robot stands still with no drift when upright.

### Typical starting values

| Parameter | Typical Range | Starting Value |
|-----------|---------------|----------------|
| Kp | 10 – 30 | 15 |
| Ki | 0 – 1.5 | 0.5 |
| Kd | 0.3 – 2.0 | 0.8 |
| Trim | ±3° | 0 |

> 💡 Use the **Arduino Serial Plotter** at 115200 baud to watch the `angle` value. A clean, well-tuned robot shows a tight, low-noise signal near zero.

---

## 📁 Project Structure

```
ESP32-Self-Balancing-Robot/
│
├── SelfBalancingRobot.ino   # Main firmware
├── README.md                # Project documentation
├── docs/
│   ├── wiring_diagram.png   # Wiring diagram (optional)
│   ├── robot_photo.jpg      # Robot photo (optional)
│   └── tuning_log.md        # Your tuning notes (optional)
└── LICENSE
```

---

## 🛠️ Troubleshooting

| Problem | Likely Cause | Solution |
|---------|--------------|----------|
| `MPU6050 not found!` | Wiring or power | Check SDA/SCL on GPIO 21/22 and 3V3 power |
| Robot falls the wrong way | Sign reversed | Flip `IMU_SIGN` and `GYRO_SIGN` together |
| Wheels spin away when robot leans | Motor direction reversed | Flip `LEFT_INVERT` / `RIGHT_INVERT` |
| Robot shakes violently | Kp too high or Kd too high | Lower Kp, then adjust Kd |
| Robot slowly drifts | Ki too low or trim off | Add Ki, or adjust `T` |
| Robot can't balance at all | Center of mass too high, wheels slipping | Lower the battery, use better tires |
| Motors buzz but don't move | Deadzone too low | Increase `MOTOR_DEADZONE` (try 50–70) |
| Robot doesn't respond to Bluetooth | App not sending repeated keys | Send repeated keys while pressing the button |
| Robot wobbles after moving | Lean too strong | Lower `MOVE_LEAN_DEG` |
| Compile error on `ledcAttach` | Old ESP32 core | Install ESP32 core **3.x** |
| Jittery at rest | Vibration or noisy IMU | Mount the IMU more rigidly, use better wheels |

---

## 🚀 Roadmap

- [ ] Add wheel encoders and an outer **speed/position loop** for better drift correction
- [ ] Add a **WiFi web dashboard** and OTA updates
- [ ] Add a **joystick/gamepad** input (PS4 / Xbox via Bluetooth)
- [ ] Add a **Kalman-free complementary-filter** mode for comparison
- [ ] Add **auto-tuning** (relay feedback / Ziegler–Nichols)
- [ ] Add **battery voltage monitoring** and low-battery warning
- [ ] Support **MPU6500 / ICM-20948**

---

## ⚠️ Safety

- Keep fingers and hair away from the wheels during testing.
- Test in an open space with the robot **tethered or near a soft surface** at first.
- Use a **LiPo protection board** or low-voltage cutoff.
- Never charge LiPo batteries unattended.

---

## 📜 License

This project is licensed under the **MIT License**. See the [LICENSE](LICENSE) file for details.

---

## 🙌 Contributing

Contributions are welcome!

1. Fork the repository
2. Create a feature branch: `git checkout -b feature/your-feature`
3. Commit your changes: `git commit -m "Add your feature"`
4. Push the branch: `git push origin feature/your-feature`
5. Open a Pull Request

