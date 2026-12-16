/**
 * @file main.c
 * @brief Main source code for the Line Follower program.
 *
 * The robot follows a black line maze using the 8-channel QTRX reflectance
 * sensor array. All work is done in periodic tasks; the main while loop is empty.
 *
 * Behavior:
 *  1. Follow the line from the starting point until the T-intersection.
 *  2. At the T-intersection, back up, spin 180 degrees and find the line again.
 *  3. Follow the line back to the starting point and stop at the dead end.
 *
 * Timers used:
 *  - SysTick: periodic interrupts (1 ms)
 *  - Timer A0: PWM signals used to drive the DC motors
 *  - Timer A1: periodic interrupts at 1 kHz (runs Timer_A1_Periodic_Task)
 *
 * @note For more information regarding the 8-Channel QTRX Sensor Array module,
 * refer to the product page: https://www.pololu.com/product/3672
 *
 * @author Cristian Garcia
 */

#include <stdint.h>
#include <stdio.h>
#include "msp.h"
#include "inc/Clock.h"
#include "inc/CortexM.h"
#include "inc/GPIO.h"
#include "inc/EUSCI_A0_UART.h"
#include "inc/Motor.h"
#include "inc/Timer_A1_Interrupt.h"
#include "inc/SysTick_Interrupt.h"
#include "inc/Reflectance_Sensor.h"

// Initialize constant PWM duty cycle values for the motors (period = 15000)
#define PWM_NOMINAL     2500    // straight driving
#define PWM_SLOW        1200    // inner wheel during a gentle correction
#define PWM_TURN        2000    // rotating in place

// Position thresholds from the Line Follower FSM (Figure 4.6-1)
#define POSITION_CENTER_LIMIT   47
#define POSITION_SHARP_LIMIT    142

// Timing, counted in 10 ms control periods
#define T_CONFIRM_SAMPLES       3       // 0xFF must be seen 3 samples in a row (30 ms)
#define BACKUP_TIME             30      // back up for 300 ms at the T-intersection
#define SPIN_MIN_TIME           40      // spin at least 400 ms before looking for the line
#define SEARCH_TIMEOUT          150     // give up searching for a lost line after 1.5 s
#define CENTER_RESET_SAMPLES    5       // centered for 50 ms clears the last turn direction

// Initialize a global variable for Timer A1 to keep track of elapsed time in milliseconds
static uint32_t Timer_A1_ms_elapsed = 0;

/**
 * @brief Line maze possibilities read from the reflectance sensor array.
 */
typedef enum
{
    CENTER              = 0b00011000,
    SLIGHT_LEFT_CENTER  = 0b00011100,
    SLIGHT_RIGHT_CENTER = 0b00111000,
    FAR_LEFT            = 0b00000001,
    FAR_RIGHT           = 0b10000000,
    LEFT_TURN           = 0b11111000,
    RIGHT_TURN          = 0b00011111,
    T_INTERSECTION      = 0b11111111,
    DEAD_END            = 0b00000000
} Line_Position;

/**
 * @brief Line following states from the FSM in Figure 4.6-1.
 */
typedef enum
{
    MOVE_FORWARD,
    MOVE_TO_LEFT,
    MOVE_TO_RIGHT
} Follower_State;

/**
 * @brief Mission stages for exploring the maze.
 */
typedef enum
{
    OUTBOUND,       // following the line toward the T-intersection
    TURN_BACKUP,    // backing up off the T-intersection bar
    TURN_SPIN_MIN,  // spinning 180 degrees, ignoring the sensor for a short time
    TURN_SPIN_FIND, // still spinning, waiting for the middle sensors to see the line
    RETURN,         // following the line back to the starting point
    DONE            // stopped at the dead end
} Mission_Stage;

/**
 * @brief Direction of the last sharp or gentle turn, used to search for a lost line.
 */
typedef enum
{
    TURN_NONE,
    TURN_LEFT,
    TURN_RIGHT
} Turn_Direction;

// Global state used by the periodic task
static Follower_State follower_state = MOVE_FORWARD;
static Mission_Stage mission_stage = OUTBOUND;
static Turn_Direction last_turn = TURN_NONE;
static uint32_t stage_timer = 0;        // 10 ms periods spent in the current stage
static uint32_t t_count = 0;            // consecutive 0xFF samples
static uint32_t centered_count = 0;     // consecutive centered samples
static uint32_t lost_count = 0;         // 10 ms periods spent searching for a lost line
static uint8_t line_seen = 0;           // set once the robot first sees the line

/**
 * @brief Shows which line maze possibility was detected using LED1 and the RGB LED.
 *
 * Possibility                 Value        LED1   RGB LED
 * Center                      0001_1000    Off    Green
 * Slightly Left from Center   0001_1100    Off    Yellow
 * Slightly Right from Center  0011_1000    Off    Pink
 * Far Left from Center        0000_0001    Off    White
 * Far Right from Center       1000_0000    Off    Sky Blue
 * Left Turn                   1111_1000    On     White
 * Right Turn                  0001_1111    On     Sky Blue
 * T-Intersection              1111_1111    Off    Blue
 * Dead End                    0000_0000    Off    Red
 * Default                     ---          Off    Off
 *
 * @param reflectance_sensor_data 8-bit value read from the reflectance sensor array
 *
 * @return None
 */
void Detect_Line_Position(uint8_t reflectance_sensor_data)
{
    switch (reflectance_sensor_data)
    {
        case CENTER:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_GREEN);
        }
        break;

        case SLIGHT_LEFT_CENTER:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_YELLOW);
        }
        break;

        case SLIGHT_RIGHT_CENTER:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_PINK);
        }
        break;

        case FAR_LEFT:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_WHITE);
        }
        break;

        case FAR_RIGHT:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_SKY_BLUE);
        }
        break;

        case LEFT_TURN:
        {
            LED1_Output(RED_LED_ON);
            LED2_Output(RGB_LED_WHITE);
        }
        break;

        case RIGHT_TURN:
        {
            LED1_Output(RED_LED_ON);
            LED2_Output(RGB_LED_SKY_BLUE);
        }
        break;

        case T_INTERSECTION:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_BLUE);
        }
        break;

        case DEAD_END:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_RED);
        }
        break;

        default:
        {
            LED1_Output(RED_LED_OFF);
            LED2_Output(RGB_LED_OFF);
        }
        break;
    }
}

/**
 * @brief Converts the 8-bit sensor reading into a line position.
 *
 * Each sensor has a weight. Bit 0 is the rightmost sensor and bit 7 is the
 * leftmost. The position is the average weight of the sensors that see black.
 *
 *   Bit:     7     6     5    4   3    2    1    0
 *   Weight: -332 -237 -142  -47  47  142  237  332
 *
 * A positive position means the line is to the right of the robot.
 * A negative position means the line is to the left of the robot.
 * 0001_1000 (center) gives 0.
 *
 * @param reflectance_sensor_data 8-bit value read from the reflectance sensor array
 *
 * @return Line position in the range -332 to 332. Returns 0 if no sensor sees the line.
 */
int32_t Compute_Line_Position(uint8_t reflectance_sensor_data)
{
    const int32_t weights[8] = {332, 237, 142, 47, -47, -142, -237, -332};
    int32_t sum = 0;
    int32_t count = 0;

    for (int i = 0; i < 8; i++)
    {
        if (reflectance_sensor_data & (1 << i))
        {
            sum += weights[i];
            count++;
        }
    }

    if (count == 0)
    {
        return 0;
    }

    return sum / count;
}

/**
 * @brief Line Follower FSM (Figure 4.6-1). Picks a state from the line position
 *        and drives the motors.
 *
 *  - MOVE_FORWARD:  -47 < position < 47           -> both wheels at PWM_NOMINAL
 *  - MOVE_TO_LEFT:  position <= -47                -> curve left, or rotate left if far off
 *  - MOVE_TO_RIGHT: position >= 47                 -> curve right, or rotate right if far off
 *
 * @param position Line position from Compute_Line_Position
 *
 * @return None
 */
void Line_Follower_FSM(int32_t position)
{
    if (position > -POSITION_CENTER_LIMIT && position < POSITION_CENTER_LIMIT)
    {
        follower_state = MOVE_FORWARD;
    }
    else if (position <= -POSITION_CENTER_LIMIT)
    {
        follower_state = MOVE_TO_LEFT;
    }
    else
    {
        follower_state = MOVE_TO_RIGHT;
    }

    switch (follower_state)
    {
        case MOVE_FORWARD:
        {
            Motor_Forward(PWM_NOMINAL, PWM_NOMINAL);

            // Forget the last turn once the robot has been centered for a while
            if (++centered_count >= CENTER_RESET_SAMPLES)
            {
                last_turn = TURN_NONE;
            }
        }
        break;

        case MOVE_TO_LEFT:
        {
            centered_count = 0;
            last_turn = TURN_LEFT;

            if (position > -POSITION_SHARP_LIMIT)
            {
                // Small error: slow the left wheel to curve left
                Motor_Forward(PWM_SLOW, PWM_NOMINAL);
            }
            else
            {
                // Large error or a left corner: rotate in place
                Motor_Left(PWM_TURN, PWM_TURN);
            }
        }
        break;

        case MOVE_TO_RIGHT:
        {
            centered_count = 0;
            last_turn = TURN_RIGHT;

            if (position < POSITION_SHARP_LIMIT)
            {
                // Small error: slow the right wheel to curve right
                Motor_Forward(PWM_NOMINAL, PWM_SLOW);
            }
            else
            {
                // Large error or a right corner: rotate in place
                Motor_Right(PWM_TURN, PWM_TURN);
            }
        }
        break;
    }
}

/**
 * @brief Handles a reading where no sensor sees the line.
 *
 * If the robot was turning, it lost the line in a corner, so it keeps rotating in
 * the same direction to find it again. If it was going straight, or the search runs
 * longer than SEARCH_TIMEOUT, the robot is at the dead end and stops.
 *
 * @return 1 if the dead end was reached, 0 if the robot is still searching
 */
uint8_t Handle_Lost_Line(void)
{
    if (last_turn == TURN_NONE || lost_count >= SEARCH_TIMEOUT)
    {
        Motor_Stop();
        return 1;
    }

    lost_count++;

    if (last_turn == TURN_LEFT)
    {
        Motor_Left(PWM_TURN, PWM_TURN);
    }
    else
    {
        Motor_Right(PWM_TURN, PWM_TURN);
    }

    return 0;
}

/**
 * @brief Line Follower controller. Called every 10 ms with a new sensor reading.
 *
 * OUTBOUND:       wait until the line is seen, then follow it; 3 samples of 0xFF in a row means T-intersection
 * TURN_BACKUP:    back up 300 ms so the sensor sits on the stem below the T bar
 * TURN_SPIN_MIN:  rotate right for 400 ms to get off the line
 * TURN_SPIN_FIND: keep rotating until a middle sensor (bit 3 or 4) sees the line
 * RETURN:         follow the line back; stop when the dead end is reached
 * DONE:           motors stopped
 *
 * @param reflectance_sensor_data 8-bit value read from the reflectance sensor array
 *
 * @return None
 */
void Line_Follower_Controller(uint8_t reflectance_sensor_data)
{
    stage_timer++;

    switch (mission_stage)
    {
        case OUTBOUND:
        case RETURN:
        {
            // Look for the T-intersection only on the way out
            if (mission_stage == OUTBOUND && reflectance_sensor_data == T_INTERSECTION)
            {
                if (++t_count >= T_CONFIRM_SAMPLES)
                {
                    Motor_Stop();
                    mission_stage = TURN_BACKUP;
                    stage_timer = 0;
                    t_count = 0;
                    break;
                }
            }
            else
            {
                t_count = 0;
            }

            if (reflectance_sensor_data == DEAD_END)
            {
                // Wait at the start until the line has been seen at least once
                if (!line_seen)
                {
                    Motor_Stop();
                }
                else if (Handle_Lost_Line())
                {
                    mission_stage = DONE;
                }
            }
            else
            {
                line_seen = 1;
                lost_count = 0;
                Line_Follower_FSM(Compute_Line_Position(reflectance_sensor_data));
            }
        }
        break;

        case TURN_BACKUP:
        {
            Motor_Backward(PWM_NOMINAL, PWM_NOMINAL);

            if (stage_timer >= BACKUP_TIME)
            {
                mission_stage = TURN_SPIN_MIN;
                stage_timer = 0;
            }
        }
        break;

        case TURN_SPIN_MIN:
        {
            Motor_Right(PWM_TURN, PWM_TURN);

            if (stage_timer >= SPIN_MIN_TIME)
            {
                mission_stage = TURN_SPIN_FIND;
                stage_timer = 0;
            }
        }
        break;

        case TURN_SPIN_FIND:
        {
            Motor_Right(PWM_TURN, PWM_TURN);

            // Stop spinning once a middle sensor is on the line
            if (reflectance_sensor_data & 0x18)
            {
                mission_stage = RETURN;
                stage_timer = 0;
                last_turn = TURN_NONE;
                centered_count = 0;
                lost_count = 0;
            }
        }
        break;

        case DONE:
        default:
        {
            Motor_Stop();
        }
        break;
    }
}

/**
 * @brief Periodic task called by the Timer A1 interrupt every 1 ms.
 *
 * - Every 10 ms (10, 20, 30, ...): starts a reflectance sensor reading
 * - 1 ms later (11, 21, 31, ...): finishes the reading, updates the LEDs and
 *   runs the line follower controller
 *
 * @return None
 */
void Timer_A1_Periodic_Task(void)
{
    // Increment Timer_A1_ms_elapsed by 1 every time the Timer A1 periodic interrupt occurs
    Timer_A1_ms_elapsed++;

    // Start the process of reading the reflectance sensor array every 10 ms (i.e. 10, 20, 30, ...)
    if ((Timer_A1_ms_elapsed % 10) == 0)
    {
        Reflectance_Sensor_Start();
    }

    // Finish reading the reflectance sensor array after 1 ms (i.e. 11, 21, 31, ...)
    if ((Timer_A1_ms_elapsed % 10) == 1)
    {
        uint8_t Reflectance_Sensor_Data = Reflectance_Sensor_End();
        Detect_Line_Position(Reflectance_Sensor_Data);
        Line_Follower_Controller(Reflectance_Sensor_Data);
    }
}

int main(void)
{
    // Ensure that interrupts are disabled during initialization
    DisableInterrupts();

    // Initialize the 48 MHz Clock
    Clock_Init48MHz();

    // Initialize the built-in red LED and the RGB LED on the MSP432 microcontroller
    LED1_Init();
    LED2_Init();

    // Initialize the EUSCI_A0_UART module
    EUSCI_A0_UART_Init_Printf();

    // Initialize the DC motors
    Motor_Init();

    // Initialize the 8-Channel QTRX Reflectance Sensor Array module
    Reflectance_Sensor_Init();

    // Initialize the SysTick timer to generate periodic interrupts every 1 ms
    SysTick_Interrupt_Init(SYSTICK_INT_NUM_CLK_CYCLES, SYSTICK_INT_PRIORITY);

    // Initialize Timer A1 periodic interrupts every 1 ms
    Timer_A1_Interrupt_Init(&Timer_A1_Periodic_Task, TIMER_A1_INT_CCR0_VALUE);

    // Enable the interrupts used by the modules
    EnableInterrupts();

    while (1)
    {

    }
}
