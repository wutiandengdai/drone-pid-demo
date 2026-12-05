# Week 1 wiring and safety

**Parts expected:** UNO R3, HC-SR04, SG90-class servo, USB programming cable, regulated external 5 V servo supply, jumper wires. Confirm your actual kit contents; nothing has been validated on the user's physical equipment.

| Connection | Wiring |
| --- | --- |
| HC-SR04 VCC | UNO 5 V |
| HC-SR04 GND | UNO GND |
| HC-SR04 TRIG | UNO D6 |
| HC-SR04 ECHO | UNO D7 (5 V UNO logic) |
| Servo signal (orange/yellow) | UNO D9 |
| Servo V+ (red) | External **regulated** 5 V positive |
| Servo GND (brown/black) | External supply negative AND UNO GND (common ground) |

**Do not connect the external supply's 5 V output to the UNO 5 V pin** in this setup. Do not power a loaded servo from the UNO USB 5 V supply. Inspect the correct polarity and current capacity before energizing. Keep fingers clear of the servo linkage. Power off while changing wiring.

## Bench checks (run one at a time)

1. With servo disconnected, load `diagnostics/diagnostics.ino`. Open serial monitor at 115200 baud. Move a flat target to 5, 10, 15, and 20 cm. Confirm the reading tracks directionally and record outliers/timeouts. Check that the ball itself is detectable—this is **not** guaranteed.
2. With power OFF, connect servo signal, external 5 V and common GND. Remove the servo horn / disconnect mechanical linkage for first check.
3. Power servo and issue `C`, then `L`, `R`, `C` over serial. Check direction, angle and jitter. If stalling, overheating, resetting, or buzzing severely, disconnect power and investigate.
4. Power OFF, mechanically attach linkage, and test modest ±10° commands with no ball, verifying end stops and full mechanism clearance.
5. Only after these tests, attempt a ball-and-beam closed loop in Week 2.

## Ball-and-beam layout

- Use a shallow rigid track with sidewalls; ensure the ball rolls freely and cannot fall out.
- Support a pivot near the midpoint using a low-friction axle.
- Mount the servo near one end with a linkage that **cannot force the beam beyond its travel**.
- Mount the HC-SR04 at one end, aligned along track toward the ball. Measure valid range empirically with **the actual ball**; a ping-pong ball may be a poor ultrasonic reflector depending on geometry.
- Note that the HC-SR04 reading is distance from sensor, not necessarily exact position along beam; calibration and beam geometry matter.

## Acceptance log

Fill the table with actual readings (do not invent).

| Target distance | 10 readings (cm) | Valid reading count | Notes |
| --- | --- | --- | --- |
| 5 cm | | | |
| 10 cm | | | |
| 15 cm | | | |
| 20 cm | | | |
| Ball at center | | | |

## Gate before Week 2

- At least 9/10 valid readings at center position, with an acceptable jitter for your track geometry.
- Servo moves in both directions and can tilt the beam without binding.
- Mechanism keeps the ball on the track and within sensor range.
- Decide target position and servo travel limits **from measured hardware**, not guesses.
