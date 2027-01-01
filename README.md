# 2025-2026 Science Olympiad Robot Tour - Astrid


# Astrid Robot
Astrid was created for the Robot Tour event in the 2025-2026 Science Olympiad season. Therefore, Astrid is able to push bottles weighing between 80-100g and traverse a maze-like track autonomously with the sequence inputted beforehand.

*Note: Code is run in Arduino IDE

<img width="653" height="869" alt="image" src="https://github.com/user-attachments/assets/c1a60669-4858-41e5-837b-08892d2925c7" />


https://github.com/user-attachments/assets/21ada552-fa52-4134-9b56-6a1329b55d20

## Bill of Materials

### Mechanical Components
- Styrofoam board body
- Caster wheel
- 2x BaneBot 5cm wheels
- Screws, nuts, zip ties, double-sided tape, rubber bands, masking tape
- Wooden dowel
- Cardboard
- Popsicle sticks

### Electrical Components
- 1x Arduino Uno
- 2x 12V DC encoder motors (130 RPM)
- 1x L298N DC motor driver
- 1x MPU6050 (IMU / gyroscope)
- 1x Breadboard
- 1x Push button
- 8x AA batteries
- Jumper wires (a lot)
- Wago connectors


## Wiring & Pinout

| Signal / Component | Arduino Pin / Bus | Notes |
| :--- | :--- | :--- |
| Encoder A / B | Pins `2`, `3` | Quadrature / direction feedback |
| Left Motor (`ENA`, `IN1`, `IN2`) | Pins `10`, `9`, `8` | `ENA` PWM speed control |
| Right Motor (`ENB`, `IN3`, `IN4`) | Pins `5`, `7`, `6` | `ENB` PWM speed control |
| Start Button / Switch | Pin `13` | Configured with `INPUT_PULLUP` |
| MPU6050 | I2C (`SDA`, `SCL`, `0x68`) | Z-axis gyro used for heading/turns |

<img width="2700" height="1523" alt="astrid-wiring" src="https://github.com/user-attachments/assets/f6e3b773-7f1f-4a8a-8b2f-bc4ab323c25f" />

## Calibration & Usage
1. Place the robot on a flat surface and keep it completely still while the gyroscope calibrates its bias.
2. Press the start button/switch on pin `13` to begin the sequence.
3. Adjust wheel diameter, PPR, PID gains, and segment distances/angles in code as needed for your surface and battery state.

## Notes & Troubleshooting
- **Gyro drift / noise:** Re-check bias calibration after power-up or warming, and ensure the MPU6050 is mounted securely away from motor/wiring noise.
- **Distance & turn accuracy:** Verify wheel diameter (`5.08 cm` vs `5.0 cm`), encoder counts per revolution, and left/right motor polarity if distance or turn angles are off.
