# Motion Control

Raspberry Pi Pico / Pico W motion-control project written in C with small modules
for motors, quadrature encoders, an ultrasonic distance sensor, and PID control.

The current `main.c` is a simple motor test that drives the left and right motors
forward and reverse.

## Hardware Pin Map

| Module | Signal | GPIO |
| --- | --- | --- |
| Ultrasonic | ECHO | 0 |
| Ultrasonic | TRIG | 1 |
| Left encoder | A | 6 |
| Left encoder | B | 26 |
| Right encoder | A | 28 |
| Right encoder | B | 27 |
| Right motor | A / forward PWM | 9 |
| Right motor | B / reverse PWM | 8 |
| Left motor | A / forward PWM | 11 |
| Left motor | B / reverse PWM | 10 |

Motor commands use signed values:

- `1.0` is full forward.
- `0.0` is stopped.
- `-1.0` is full reverse.

Values outside `-1.0` to `1.0` are clamped.

## Building

This project uses the Raspberry Pi Pico SDK and CMake.

```powershell
cmake -S . -B build
cmake --build build
```

The UF2 output is generated in the `build` directory. Copy it to the Pico while
the board is mounted in BOOTSEL mode.

USB serial output is enabled and UART serial output is disabled in
`CMakeLists.txt`.

## Motor Functions

Include:

```c
#include "motor.h"
```

Initialize PWM outputs before commanding the motors:

```c
motor_init();
```

Drive the left and right motors:

```c
motor_set_left(0.35f);   // left motor forward at 35%
motor_set_right(-0.5f);  // right motor reverse at 50%
```

Stop both motors:

```c
motor_stop();
```

Functions:

| Function | Description |
| --- | --- |
| `motor_init(void)` | Configures the motor PWM pins and stops both motors. |
| `motor_set_left(float command)` | Sets the left motor speed and direction. |
| `motor_set_right(float command)` | Sets the right motor speed and direction. |
| `motor_stop(void)` | Sets both motor commands to `0.0`. |

## Encoder Functions

Include:

```c
#include "encoder.h"
```

Initialize the encoder GPIOs and interrupts:

```c
encoder_init();
```

Call `encoder_update()` periodically with elapsed time in seconds. This updates
the distance and speed values derived from the interrupt count.

```c
const float dt_s = 0.05f;

while (true)
{
    encoder_update(dt_s);

    float left_speed = encoder_get_left_speed();
    float right_speed = encoder_get_right_speed();

    sleep_ms(50);
}
```

Functions:

| Function | Description |
| --- | --- |
| `encoder_init(void)` | Configures encoder GPIO inputs, pull-ups, and interrupts. |
| `encoder_reset(void)` | Clears counts, distances, and speeds. |
| `encoder_update(float dt_s)` | Updates distance and speed calculations. Pass elapsed time in seconds. |
| `encoder_get_left_count(void)` | Returns the left encoder count. |
| `encoder_get_right_count(void)` | Returns the right encoder count. |
| `encoder_get_left_distance(void)` | Returns left wheel distance in metres. |
| `encoder_get_right_distance(void)` | Returns right wheel distance in metres. |
| `encoder_get_left_speed(void)` | Returns left wheel speed in metres per second. |
| `encoder_get_right_speed(void)` | Returns right wheel speed in metres per second. |

The wheel diameter and encoder counts per revolution are currently defined in
`src/encoder.c`:

```c
#define WHEEL_DIAMETER_M          0.065F
#define ENCODER_COUNTS_PER_REV    20.0F
```

Update these constants to match your real wheel and encoder hardware.

## Ultrasonic Functions

Include:

```c
#include "ultrasonic.h"
```

Initialize the trigger and echo pins:

```c
ultrasonic_init();
```

Read distance in centimetres:

```c
float distance_cm = ultrasonic_get_distance_cm();

if (distance_cm < 0.0f)
{
    // Timeout or no valid echo.
}
```

Functions:

| Function | Description |
| --- | --- |
| `ultrasonic_init(void)` | Configures TRIG as output and ECHO as input. |
| `ultrasonic_get_distance_cm(void)` | Sends a trigger pulse and returns distance in centimetres. Returns `-1.0` on timeout. |

The conversion assumes an HC-SR04-style ultrasonic sensor.

## PID Functions

Include:

```c
#include "pid.h"
```

Create and initialize a controller:

```c
pid_t speed_pid;

pid_init(&speed_pid,
         1.0f,    // kp
         0.2f,    // ki
         0.01f,   // kd
         -1.0f,   // output_min
         1.0f);   // output_max
```

Update the controller periodically. `dt` is the elapsed time in seconds and
should be greater than zero.

```c
float target_speed_mps = 0.4f;
float measured_speed_mps = encoder_get_left_speed();
float command = pid_update(&speed_pid,
                           target_speed_mps,
                           measured_speed_mps,
                           0.05f);

motor_set_left(command);
```

Reset accumulated PID state:

```c
pid_reset(&speed_pid);
```

Functions:

| Function | Description |
| --- | --- |
| `pid_init(pid_t *pid, float kp, float ki, float kd, float output_min, float output_max)` | Initializes gains, clears state, and sets output limits. |
| `pid_update(pid_t *pid, float target, float measured, float dt)` | Calculates a clamped control output from target, measurement, and elapsed time. |
| `pid_reset(pid_t *pid)` | Clears the integral and previous-error state. |

## Example Control Loop

```c
#include "pico/stdlib.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"

int main(void)
{
    stdio_init_all();

    motor_init();
    encoder_init();

    pid_t left_pid;
    pid_init(&left_pid, 1.0f, 0.0f, 0.0f, -1.0f, 1.0f);

    const float dt_s = 0.05f;
    const float target_speed_mps = 0.3f;

    while (true)
    {
        encoder_update(dt_s);

        float command = pid_update(&left_pid,
                                   target_speed_mps,
                                   encoder_get_left_speed(),
                                   dt_s);

        motor_set_left(command);

        sleep_ms(50);
    }
}
```
