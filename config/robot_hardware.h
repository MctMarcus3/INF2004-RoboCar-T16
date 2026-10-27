#ifndef ROBOT_HARDWARE_H
#define ROBOT_HARDWARE_H
/* Selected by the dedicated IMU build profile. */
#ifndef ROBOT_BUDDY4_IMU_TEST
#define ROBOT_BUDDY4_IMU_TEST 0
#endif
#ifndef ROBOT_BUDDY5_ULTRASONIC_TEST
#define ROBOT_BUDDY5_ULTRASONIC_TEST 0
#endif
#if ROBOT_BUDDY4_IMU_TEST != 0 && ROBOT_BUDDY4_IMU_TEST != 1
#error "ROBOT_BUDDY4_IMU_TEST must be 0 or 1"
#endif
#if ROBOT_BUDDY4_IMU_TEST && ROBOT_BUDDY5_ULTRASONIC_TEST
#error "Select only one isolated subsystem test"
#endif
/* Offline line-follow test: IMU/encoder readiness, 5 s delay, 10 s run, stop.
 * Set to 0 and rebuild with the Wi-Fi profile to restore dashboard control. */
#ifndef ROBOT_OFFLINE_TEST
#define ROBOT_OFFLINE_TEST 1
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
#define ROBOT_ENCODER_LEFT_A_PIN 26
#define ROBOT_ENCODER_LEFT_B_PIN 27
#define ROBOT_ENCODER_RIGHT_A_PIN 0
#define ROBOT_ENCODER_RIGHT_B_PIN 1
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
#define ROBOT_ENCODER_LEFT_COUNTS_PER_METRE 10300U
#endif
#ifndef ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE
#define ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE 9397U
#endif
/* Gavin's right IR sensor remains on GP16.
 * Marcus's original ultrasonic TRIG=16 conflicts with that input.
 * Leave disabled until TRIG is physically rewired to GP18 (ECHO stays GP17),
 * then set ROBOT_ULTRASONIC_ENABLED to 1 and rebuild. */
#ifndef ROBOT_ULTRASONIC_ENABLED
#define ROBOT_ULTRASONIC_ENABLED 0
#endif
#define ROBOT_ULTRASONIC_TRIG_PIN 18
#define ROBOT_ULTRASONIC_ECHO_PIN 17
#endif
