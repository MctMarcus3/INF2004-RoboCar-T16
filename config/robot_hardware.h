#ifndef ROBOT_HARDWARE_H
#define ROBOT_HARDWARE_H
/* Separate local-started body scan: 1 = short turn verification, 2 = wider
 * acquisition. Neither profile starts the line-following mission. */
#ifndef ROBOT_BODY_SCAN
#define ROBOT_BODY_SCAN 0
#endif
#if ROBOT_BODY_SCAN < 0 || ROBOT_BODY_SCAN > 2
#error "ROBOT_BODY_SCAN must be 0, 1 or 2"
#endif
#ifndef ROBOT_BODY_SCAN_PWM_LIMIT
#define ROBOT_BODY_SCAN_PWM_LIMIT 25
#endif
#if ROBOT_BODY_SCAN_PWM_LIMIT != 25 && ROBOT_BODY_SCAN_PWM_LIMIT != 35
#error "Body-scan PWM limit must be the reviewed 25 or 35 percent profile"
#endif
#if ROBOT_BODY_SCAN_PWM_LIMIT == 35 && !ROBOT_BODY_SCAN
#error "The 35 percent floor trial is only for a separate body-scan image"
#endif
#ifndef ROBOT_LINE_FOLLOW_TEST
#define ROBOT_LINE_FOLLOW_TEST 0
#endif
#if ROBOT_LINE_FOLLOW_TEST != 0 && ROBOT_LINE_FOLLOW_TEST != 1
#error "ROBOT_LINE_FOLLOW_TEST must be 0 or 1"
#endif
#if ROBOT_LINE_FOLLOW_TEST && (ROBOT_MQTT_MANUAL_TEST || ROBOT_OFFLINE_TEST)
#error "The local line test cannot be combined with manual MQTT or automatic offline tests"
#endif
/* Deliberately separate local-only diagnostic: no sonar obstacle protection.
 * No startup motion, one GP20-started run per boot, GP21 always disarms. */
#define ROBOT_LINE_TEST_RUN_MS 5000U
#define ROBOT_LINE_TEST_SPEED_DCMS 40 /* 4 cm/s target; not a measured speed */
#define ROBOT_LINE_TEST_PWM_PERCENT 25
/* Legacy bench modes are off for integrated autonomous navigation.
 * The full-system GUI supplies diagnostics/configuration, never motion control. */
#ifndef ROBOT_OFFLINE_TEST
#define ROBOT_OFFLINE_TEST 0
#endif
#if ROBOT_OFFLINE_TEST != 0 && ROBOT_OFFLINE_TEST != 1
#error "ROBOT_OFFLINE_TEST must be 0 or 1"
#endif
/* Motor/encoder bench mode: equal speed targets, no line/barcode/IMU gating.
 * Set to 0 for the normal offline line-follow test. */
#ifndef ROBOT_WHEEL_SPEED_TEST
#define ROBOT_WHEEL_SPEED_TEST ROBOT_OFFLINE_TEST
#endif
#if ROBOT_WHEEL_SPEED_TEST != 0 && ROBOT_WHEEL_SPEED_TEST != 1
#error "ROBOT_WHEEL_SPEED_TEST must be 0 or 1"
#endif
#if ROBOT_WHEEL_SPEED_TEST && !ROBOT_OFFLINE_TEST
#error "The wheel-speed test requires ROBOT_OFFLINE_TEST=1"
#endif
#define ROBOT_OFFLINE_START_DELAY_MS 5000U
#define ROBOT_OFFLINE_RUN_MS 10000U
#define ROBOT_ENCODERS_ENABLED 1
/* Physical wheel assignments from the 2 November wiring correction. */
#define ROBOT_MOTOR_LEFT_A_PIN 10U
#define ROBOT_MOTOR_LEFT_B_PIN 11U
#define ROBOT_MOTOR_RIGHT_A_PIN 8U
#define ROBOT_MOTOR_RIGHT_B_PIN 9U
#if (ROBOT_MOTOR_LEFT_A_PIN != 8U && ROBOT_MOTOR_LEFT_A_PIN != 10U) || ROBOT_MOTOR_LEFT_B_PIN != ROBOT_MOTOR_LEFT_A_PIN + 1U || \
    (ROBOT_MOTOR_RIGHT_A_PIN != 8U && ROBOT_MOTOR_RIGHT_A_PIN != 10U) || ROBOT_MOTOR_RIGHT_B_PIN != ROBOT_MOTOR_RIGHT_A_PIN + 1U || \
    ROBOT_MOTOR_LEFT_A_PIN == ROBOT_MOTOR_RIGHT_A_PIN
#error "Each motor needs a distinct Robo Pico M1 (8/9) or M2 (10/11) pair"
#endif
#define ROBOT_ENCODER_LEFT_A_PIN 0
#define ROBOT_ENCODER_LEFT_B_PIN 1
#define ROBOT_ENCODER_RIGHT_A_PIN 26
#define ROBOT_ENCODER_RIGHT_B_PIN 27
/* Change a polarity to -1 if rolling FORWARD produces decreasing counts. */
#define ROBOT_ENCODER_LEFT_POLARITY 1
#define ROBOT_ENCODER_RIGHT_POLARITY 1
/* Tolerate occasional missed/noisy A/B edges, but reject bursts or sustained
 * errors. Speed samples normally span 50-60 ms. Set the transition allowance
 * to 0 for the original strict check. Consecutive-sample counters use 2 bits. */
#ifndef ROBOT_ENCODER_BAD_TRANSITIONS_PER_SAMPLE
#define ROBOT_ENCODER_BAD_TRANSITIONS_PER_SAMPLE 2U
#endif
#ifndef ROBOT_ENCODER_BAD_SAMPLE_LIMIT
#define ROBOT_ENCODER_BAD_SAMPLE_LIMIT 3U
#endif
#if ROBOT_ENCODER_BAD_TRANSITIONS_PER_SAMPLE > 65534U
#error "Encoder bad-transition allowance must be 0..65534"
#endif
#if ROBOT_ENCODER_BAD_SAMPLE_LIMIT < 1U || ROBOT_ENCODER_BAD_SAMPLE_LIMIT > 3U
#error "Encoder bad-sample limit must be 1..3 (2-bit counter)"
#endif
/* Calibrate over 100 cm; enter the absolute count CHANGE for each wheel.
 * Zero means uncalibrated: cm/s regulation remains disabled, motors stop. */
#ifndef ROBOT_ENCODER_LEFT_COUNTS_PER_METRE
#define ROBOT_ENCODER_LEFT_COUNTS_PER_METRE 9397U
#endif
#ifndef ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE
#define ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE 10300U
#endif
/* Full-system wiring follows the final Tribunal table. The operator has
 * confirmed the assembled robot's wiring. Software does not measure ECHO
 * voltage or verify that the physical connector matches these assignments. */
#define ROBOT_LINE_LEFT_PIN 2
#define ROBOT_LINE_RIGHT_PIN 6
#define ROBOT_BARCODE_PIN 7
#define ROBOT_LOCAL_START_PIN 20
#define ROBOT_LOCAL_STOP_PIN 21
#define ROBOT_TRACK_WIDTH_MM 145U /* MEASURE on chassis before turn calibration */
#define ROBOT_BODY_WIDTH_MM 160U /* provisional envelope, verify with chassis */
#if ROBOT_TRACK_WIDTH_MM < 50U || ROBOT_TRACK_WIDTH_MM > 400U || ROBOT_BODY_WIDTH_MM < 50U || ROBOT_BODY_WIDTH_MM > 500U
#error "Robot geometry is outside the documented motion/planner ranges"
#endif
#define ROBOT_SERVO_OFFSET_DEG (-10) /* Buddy 5 measured alignment */
/* Separate diagnostic image only. The two overhead photos suggest about half
 * the assumed travel. This bounded trial doubles pulse displacement about the
 * existing 1444 us forward position; physical bearings still need validation. */
#ifndef ROBOT_SERVO_WIDE_TRIAL
#define ROBOT_SERVO_WIDE_TRIAL 0
#endif
#if ROBOT_SERVO_WIDE_TRIAL != 0 && ROBOT_SERVO_WIDE_TRIAL != 1
#error "ROBOT_SERVO_WIDE_TRIAL must be 0 or 1"
#endif
/* Rollback image after endpoint contact was reported with the wide trial.
 * Restore the original scan pulses and clamp every write to that span. */
#ifndef ROBOT_SERVO_RESTRICTED_TRIAL
#define ROBOT_SERVO_RESTRICTED_TRIAL 0
#endif
#if ROBOT_SERVO_RESTRICTED_TRIAL != 0 && ROBOT_SERVO_RESTRICTED_TRIAL != 1
#error "ROBOT_SERVO_RESTRICTED_TRIAL must be 0 or 1"
#endif
#if ROBOT_SERVO_WIDE_TRIAL && ROBOT_SERVO_RESTRICTED_TRIAL
#error "Select only one servo diagnostic profile"
#endif
#if ROBOT_BODY_SCAN && (ROBOT_LINE_FOLLOW_TEST || ROBOT_MQTT_MANUAL_TEST || ROBOT_OFFLINE_TEST || ROBOT_SERVO_WIDE_TRIAL || !ROBOT_SERVO_RESTRICTED_TRIAL)
#error "Body scanning requires only the restricted servo profile, without other motion test modes"
#endif
#define ROBOT_LINE_BLACK_HIGH 1
/* Wheel-assisted sideways width sweep (width_sweep.c). Bench MQTT image:
 * "Scan while stopped" runs it. Mission image (12 Nov 2026): the obstacle stop
 * runs it, then bypasses around the nearer measured edge and reacquires the
 * line. Not in the line-follow, offline or body-scan test images. */
#ifndef ROBOT_WIDTH_SWEEP
#if ROBOT_LINE_FOLLOW_TEST || ROBOT_OFFLINE_TEST || ROBOT_BODY_SCAN
#define ROBOT_WIDTH_SWEEP 0
#else
#define ROBOT_WIDTH_SWEEP 1
#endif
#endif
#if ROBOT_WIDTH_SWEEP && (ROBOT_LINE_FOLLOW_TEST || ROBOT_OFFLINE_TEST || ROBOT_BODY_SCAN)
#error "The width sweep is not part of the line-follow, offline or body-scan test images"
#endif
/* Who may start a sweep. Bench image: the dashboard "Scan while stopped" (wheel
 * sweep replaces the head scan). Mission image: only the autonomous obstacle
 * stop; dashboard scans there stay head-only and disarmed (no remote motion). */
#if ROBOT_WIDTH_SWEEP && defined(ROBOT_MQTT_MANUAL_TEST) && ROBOT_MQTT_MANUAL_TEST
#define ROBOT_WIDTH_SWEEP_BENCH 1
#else
#define ROBOT_WIDTH_SWEEP_BENCH 0
#endif
/* Adaptive obstacle bypass (avoid_logic.c, docs/ADAPTIVE_BYPASS.md). Mission
 * image only: at the obstacle stop the car scans with the head, then goes
 * round in short checked steps without reversing, and reacquires the line.
 * 0 restores the earlier behaviour (width sweep, then the fixed-distance
 * bypass). The bench image keeps the width sweep as a measuring tool. */
#ifndef ROBOT_ADAPTIVE_BYPASS
#if ROBOT_LINE_FOLLOW_TEST || ROBOT_OFFLINE_TEST || ROBOT_BODY_SCAN || (defined(ROBOT_MQTT_MANUAL_TEST) && ROBOT_MQTT_MANUAL_TEST)
#define ROBOT_ADAPTIVE_BYPASS 0
#else
#define ROBOT_ADAPTIVE_BYPASS 1
#endif
#endif
#if ROBOT_ADAPTIVE_BYPASS && (ROBOT_LINE_FOLLOW_TEST || ROBOT_OFFLINE_TEST || ROBOT_BODY_SCAN)
#error "The adaptive bypass belongs to the mission image only"
#endif
#define ROBOT_BUDDY5_ULTRASONIC_TEST 0
#ifndef ROBOT_ULTRASONIC_ENABLED
#define ROBOT_ULTRASONIC_ENABLED 1 /* acquisition enabled at boot; motion remains disarmed */
#endif
#define ROBOT_ULTRASONIC_TRIG_PIN 16
#define ROBOT_ULTRASONIC_ECHO_PIN 17
#if ROBOT_ULTRASONIC_TRIG_PIN == ROBOT_LINE_LEFT_PIN || ROBOT_ULTRASONIC_TRIG_PIN == ROBOT_LINE_RIGHT_PIN || ROBOT_ULTRASONIC_TRIG_PIN == 18
#error "Ultrasonic TRIG conflicts with line sensing or Robo Pico NeoPixel"
#endif
#endif
