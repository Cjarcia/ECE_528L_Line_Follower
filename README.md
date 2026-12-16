# ECE 528L Lab 3: Line Follower

**Author:** Cristian Garcia
**Board:** TI MSP432P401R LaunchPad on the TI-RSLK MAX chassis
**Sensor:** Pololu 8-Channel QTRX Reflectance Sensor Array

The robot follows a black tape maze using the reflectance sensor array. It drives from the start to the T-intersection, turns around, comes back and stops at the dead end. Everything runs from a Timer A1 periodic task; the main while loop is empty.

---

## Pre-Lab

### 1. Chassis_Board_LEDs_Init

P8.0, P8.5, P8.6 and P8.7 together make the mask `1110_0001` = `0xE1`.

```c
/**
 * @brief Initializes the chassis board LEDs as output GPIO pins, all off.
 *  - P8.0 (Front Left Yellow LED)
 *  - P8.5 (Front Right Yellow LED)
 *  - P8.6 (Back Left Red LED)
 *  - P8.7 (Back Right Red LED)
 */
void Chassis_Board_LEDs_Init()
{
    P8->SEL0 &= ~0xE1;
    P8->SEL1 &= ~0xE1;
    P8->DIR  |=  0xE1;
    P8->OUT  &= ~0xE1;
}
```

### 2. Print_Tenth

The full program is in `print_tenth.c`.

```c
void Print_Tenth()
{
    for (int i = 10; i <= 51; i++)
    {
        if (i % 10 == 0)
        {
            printf("Index %d: Every 10th iteration.\n", i);
        }
        else if (i % 10 == 1)
        {
            printf("Index %d: Following the 10th iteration.\n", i);
        }
    }
}
```

Output:

```
Index 10: Every 10th iteration.
Index 11: Following the 10th iteration.
Index 20: Every 10th iteration.
Index 21: Following the 10th iteration.
Index 30: Every 10th iteration.
Index 31: Following the 10th iteration.
Index 40: Every 10th iteration.
Index 41: Following the 10th iteration.
Index 50: Every 10th iteration.
Index 51: Following the 10th iteration.
```

---

## Periodic Sensor Sampling

In Lab 2 the sensor was read in the main loop with a blocking 1 ms delay. Here, Timer A1 interrupts every 1 ms and calls `Timer_A1_Periodic_Task`, which splits the read into two steps so nothing waits:

| Time | Action |
|---|---|
| 10 ms | `Reflectance_Sensor_Start()`: IR LEDs on, charge P7.0–P7.7, switch them to inputs |
| 11 ms | `Reflectance_Sensor_End()`: read P7, IR LEDs off |
| 11 ms | `Detect_Line_Position()` updates the LEDs, then `Line_Follower_Controller()` drives the motors |

The controller runs every 10 ms (100 Hz). The counter is never reset; the `% 10` checks repeat on their own. The handout's screenshot resets the counter inside the 11 ms block, but that makes it go 0 → 1 → 0 → 1, so it never reaches 10 and the sensor is never started (every reading is 0000_0000). Removing the reset fixed it.

```c
void Timer_A1_Periodic_Task(void)
{
    Timer_A1_ms_elapsed++;

    if ((Timer_A1_ms_elapsed % 10) == 0)
    {
        Reflectance_Sensor_Start();
    }

    if ((Timer_A1_ms_elapsed % 10) == 1)
    {
        uint8_t Reflectance_Sensor_Data = Reflectance_Sensor_End();
        Detect_Line_Position(Reflectance_Sensor_Data);
        Line_Follower_Controller(Reflectance_Sensor_Data);
    }
}
```

---

## Line Position

`Compute_Line_Position` gives each sensor a weight and averages the weights of the sensors that see black. Bit 7 is the leftmost sensor and bit 0 is the rightmost.

| Bit | 7 | 6 | 5 | 4 | 3 | 2 | 1 | 0 |
|---|---|---|---|---|---|---|---|---|
| Weight | −332 | −237 | −142 | −47 | 47 | 142 | 237 | 332 |

$$\text{Position} = \frac{\sum w_i \, b_i}{\sum b_i}$$

A few examples:

- Center, 0001_1000: $\frac{-47 + 47}{2} = 0$
- Slightly left, 0001_1100: $\frac{-47 + 47 + 142}{3} = 47$, so the line is to the right
- Left turn, 1111_1000: $\frac{-332 - 237 - 142 - 47 + 47}{5} = -142$, so the line is far to the left

---

## Line Follower FSM

This follows Figure 4.6-1 in the handout.

```mermaid
stateDiagram-v2
    [*] --> MOVE_FORWARD
    MOVE_FORWARD --> MOVE_FORWARD: -47 < Position < 47
    MOVE_FORWARD --> MOVE_TO_LEFT: Position <= -47
    MOVE_FORWARD --> MOVE_TO_RIGHT: Position >= 47
    MOVE_TO_LEFT --> MOVE_FORWARD: -47 < Position < 47
    MOVE_TO_RIGHT --> MOVE_FORWARD: -47 < Position < 47
```

| State | Position | Motor command |
|---|---|---|
| MOVE_FORWARD | −47 to 47 | `Motor_Forward(2500, 2500)` |
| MOVE_TO_LEFT | −47 to −142 | `Motor_Forward(1200, 2500)`, a gentle curve |
| MOVE_TO_LEFT | −142 or less | `Motor_Left(2000, 2000)`, rotate in place |
| MOVE_TO_RIGHT | 47 to 142 | `Motor_Forward(2500, 1200)`, a gentle curve |
| MOVE_TO_RIGHT | 142 or more | `Motor_Right(2000, 2000)`, rotate in place |

Corners are handled by the same rule. A left corner reads 1111_1000, which is −142, so the robot rotates left until the line is back in the middle.

---

## Maze Controller

`Line_Follower_Controller` runs every 10 ms and moves through these stages:

```mermaid
stateDiagram-v2
    [*] --> OUTBOUND
    OUTBOUND --> TURN_BACKUP: 1111_1111 for 3 samples
    TURN_BACKUP --> TURN_SPIN_MIN: after 300 ms
    TURN_SPIN_MIN --> TURN_SPIN_FIND: after 400 ms
    TURN_SPIN_FIND --> RETURN: middle sensor sees line
    RETURN --> DONE: dead end
    OUTBOUND --> DONE: dead end
```

| Stage | What the robot does |
|---|---|
| OUTBOUND | Waits with the motors stopped until the sensor sees the line for the first time, then runs the FSM. Three 1111_1111 readings in a row (30 ms) mean the T-intersection. |
| TURN_BACKUP | Backs up 300 ms, so the sensor sits on the stem below the T bar. |
| TURN_SPIN_MIN | Rotates right for 400 ms and ignores the sensor, to get off the line. |
| TURN_SPIN_FIND | Keeps rotating until bit 3 or 4 sees the line. That's the stem, now behind the robot, after about 180°. |
| RETURN | Runs the FSM back toward the start. |
| DONE | Motors stopped. |

**Dead end vs. a missed corner:** both read 0000_0000. The controller remembers the last turn direction.
- **Turning when the line disappeared:** the robot overshot a corner, so it keeps rotating the same way to find the line again, for up to 1.5 s.
- **Going straight when it disappeared:** it ran off the end of the line, which is the dead end, so it stops.

The last-turn memory clears after 50 ms of driving centered.

**Why 3 samples for the T:** a single 1111_1111 can show up for a moment while the robot rotates through a corner. The T bar stays under the sensor much longer than 30 ms, so requiring three readings in a row filters out the corners.

---

## LED Colors

`Detect_Line_Position` from Lab 2 still runs on every reading, so the LEDs show what the sensor sees while the robot drives.

| Position | Value | LED1 | RGB LED |
|---|---|---|---|
| Center | 0001_1000 | Off | Green |
| Slightly Left | 0001_1100 | Off | Yellow |
| Slightly Right | 0011_1000 | Off | Pink |
| Far Left | 0000_0001 | Off | White |
| Far Right | 1000_0000 | Off | Sky Blue |
| Left Turn | 1111_1000 | On | White |
| Right Turn | 0001_1111 | On | Sky Blue |
| T-Intersection | 1111_1111 | Off | Blue |
| Dead End | 0000_0000 | Off | Red |
| Anything else | --- | Off | Off |

---

## Tuning

All values are `#define`s at the top of `main.c`.

| Constant | Value | What to change it for |
|---|---|---|
| `PWM_NOMINAL` | 2500 | Straight speed. Lower it if the robot overshoots corners. |
| `PWM_SLOW` | 1200 | Inner wheel on gentle corrections. Lower means sharper curves. |
| `PWM_TURN` | 2000 | Rotation speed for corners and the 180° turn. |
| `BACKUP_TIME` | 30 (300 ms) | Raise it if the robot finds the T bar again instead of the stem. |
| `SPIN_MIN_TIME` | 40 (400 ms) | Raise it if the robot stops spinning too early. |
| `SEARCH_TIMEOUT` | 150 (1.5 s) | How long to look for a line lost in a corner. |

---

## Demo Video

The robot starts at the beginning of the maze, follows the line to the T-intersection, turns around, comes back and stops at the dead end.

**Video:** https://youtube.com/shorts/saRFLwHW4Ys?is=DX5R0p_5tY2eCEPN

---

## Files

| File | Purpose |
|---|---|
| `main.c` | Periodic task, FSM, maze controller, `Detect_Line_Position` |
| `src/Reflectance_Sensor.c` | `Reflectance_Sensor_Init`, `Reflectance_Sensor_Start`, `Reflectance_Sensor_End` |
| `print_tenth.c` | Pre-lab Print_Tenth program |

## Running

1. Import the `Line_Follower` project into Code Composer Studio.
2. Build, then flash `Line_Follower.out`.
3. Set the robot at the start of the maze, centered on the line.
4. Press the chassis **Power** button. The robot starts once the sensor sees the line.
5. If it was started off the tape, press the LaunchPad reset button after placing it on the line.
