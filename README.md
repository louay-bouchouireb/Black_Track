# Black_Track
Final line-following robot firmware for Project BlackTrack (AST Festival), featuring PID control and corner-turning optimization in C++ for ESP32.

<H2>Overview</H2>
<p>
The Robot's runs on an ESP32 Developement board, paired with an 8-IR sensor array (QTR-8A), 2 n20 High RPM gear motors.
Its firmware runs a PID Control loop paired with 90 degree corner turn smoothing.
</p>

<H2>Key Features</H2>
<p>
<ul>
<li>PID Loop : Tuned for optimizing line tracking and improving stability</li>
<li>Corner Detection : The robot detects 90 degree turns and runs a special sequence maneuver in order to optimise the turn and minimise loss</li>
<li>Modularity : The robot has been specifically designed to be modular, allowing removal and easy access to any component and easy access </li>
</ul>
</p>
<H2>Hardware</H2>
<ul>
<li>Microcontroller : ESP32 Developement Board</li>
<li>Sensor Array : QTR 8A</li>
<li>Motor Driver : TB6612FNG</li>
<li>Motors : 1000 RPM 12V N20</li>
<li>Buck Converter : LM2596</li>
</ul>
  ### QTR-8 Sensor Array

| Channel | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **ESP32 GPIO** | 14 | 26 | 27 | 25 | 33 | 32 | 35 | 34 |

*Note: GPIOs 34 and 35 are input-only on the ESP32 and do not have internal pull-up resistors.*

### Motor Driver Control

| Signal | ESP32 GPIO |
| :--- | :---: |
| `IN1` | 21 |
| `IN2` | 5 |
| `IN3` | 2 |
| `IN4` | 4 |
| `ENA` (`PWMA`) | 19 |
| `ENB` (`PWMB`) | 15 |

## Control & Tuning

Baseline parameters used during tuning:

| Parameter | Value |
| :--- | :---: |
| `Kp` | `1.25` |
| `Kd` | `3.5` |
| Base Speed | `200` |

Corner handling transitions out of normal PID tracking into a short *stop, settle, and push* maneuver so the robot stabilizes over the junction before committing to the turn.

## Team

Developed by **Bouchouireb Louay** and the Project BlackTrack team for **AST Festival 2026** (AST Club, NHSAST).
  
