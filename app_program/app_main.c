
#include "buddy4_kernel.h"
#include <tm/tmonitor.h>
#include <stdint.h>

#include "robot_state.h"
#include "robot_shared.h"
#include "buddy4_runtime.h"
#include "motor.h"
#include "encoder.h"
#include "task_display.h"
#include "task_motion.h"
#include "task_perception.h"
#include "task_telemetry.h"
#include "robot_hardware.h"
#include "ultrasonic.h"
#include "servo.h"

#if ROBOT_BUDDY5_ULTRASONIC_TEST

/*
 * Buddy 5 - Stage 3C: Width Calibration
 *
 * Coarse scan, fine scan, median filtering,
 * obstacle profiling, boundary stability and CSV data.
 *
 * No background subtraction.
 * Motors remain stopped in isolated test mode.
 */

#define B5_SERVO_OFFSET_DEG        (-10)

#define B5_COARSE_COUNT            5u
#define B5_FINE_COUNT              5u
#define B5_PROFILE_COUNT           13u

#define B5_DISTANCE_BITS           9u
#define B5_PACKED_BYTES(n) \
    (((n) * B5_DISTANCE_BITS + 7u) / 8u)

#define B5_MAX_DISTANCE_CM         400u
#define B5_NEAR_OBSTACLE_CM        20u
#define B5_PROFILE_RANGE_CM        60u
#define B5_NEAR_MIN_MARGIN_CM      2u
#define B5_EDGE_JUMP_CM            8u
#define B5_LOCATION_SPAN_DEG       20

#define B5_REGION_ENTER_MARGIN_CM  3u
#define B5_REGION_EXIT_MARGIN_CM   6u
#define B5_SAFETY_MARGIN_DEG       10
#define B5_MAX_TRIAL_SPAN_DEG      60

#define B5_FAULT_NO_ECHO           0x01u

#define B5_SCAN_SETTLE_TICKS       800
#define B5_SCAN_PAUSE_TICKS        250
#define B5_CYCLE_PAUSE_TICKS       1000
#define B5_PING_GAP_TICKS          250

#define B5_SAMPLES_PER_ANGLE       3u
#define B5_MAX_SAMPLE_ATTEMPTS     5u

/* =========================================================
 * 1. Servo calibration
 * ========================================================= */

static void b5_set_scan_angle(INT intended_angle)
{
    INT command = intended_angle + B5_SERVO_OFFSET_DEG;

    if (command < 0) {
        command = 0;
    }

    if (command > 180) {
        command = 180;
    }

    servo_set_angle(command);
}

/* =========================================================
 * 2. Compact 9-bit distance storage
 *
 * 0      = invalid
 * 1-400  = valid centimetres
 *
 * 5 readings  = 6 bytes
 * 13 readings = 15 bytes
 * ========================================================= */

static void b5_clear(uint8_t *data, unsigned int count)
{
    unsigned int bytes = B5_PACKED_BYTES(count);

    for (unsigned int i = 0u; i < bytes; i++) {
        data[i] = 0u;
    }
}

static void b5_store(
    uint8_t *data,
    unsigned int index,
    unsigned int value)
{
    unsigned int start = index * B5_DISTANCE_BITS;

    if (value > B5_MAX_DISTANCE_CM) {
        value = 0u;
    }

    for (unsigned int bit = 0u;
         bit < B5_DISTANCE_BITS;
         bit++) {

        unsigned int pos = start + bit;
        unsigned int byte_pos = pos / 8u;
        unsigned int bit_pos = pos % 8u;

        uint8_t mask = (uint8_t)(1u << bit_pos);

        if ((value & (1u << bit)) != 0u) {
            data[byte_pos] |= mask;
        } else {
            data[byte_pos] &= (uint8_t)(~mask);
        }
    }
}

static unsigned int b5_read(
    const uint8_t *data,
    unsigned int index)
{
    unsigned int value = 0u;
    unsigned int start = index * B5_DISTANCE_BITS;

    for (unsigned int bit = 0u;
         bit < B5_DISTANCE_BITS;
         bit++) {

        unsigned int pos = start + bit;
        unsigned int byte_pos = pos / 8u;
        unsigned int bit_pos = pos % 8u;

        if ((data[byte_pos] & (1u << bit_pos)) != 0u) {
            value |= (1u << bit);
        }
    }

    return value;
}

/* =========================================================
 * 3. Median filter
 * ========================================================= */

static INT b5_median3(INT a, INT b, INT c)
{
    INT temp;

    if (a > b) {
        temp = a;
        a = b;
        b = temp;
    }

    if (b > c) {
        temp = b;
        b = c;
        c = temp;
    }

    if (a > b) {
        temp = a;
        a = b;
        b = temp;
    }

    return b;
}

/* =========================================================
 * 4. Median-filtered ultrasonic scan
 *
 * Three valid samples per angle.
 * Maximum five attempts.
 * ========================================================= */

static void b5_scan(
    INT start_angle,
    INT step_angle,
    unsigned int count,
    uint8_t *data,
    uint8_t *fault_mask)
{
    b5_clear(data, count);

    for (unsigned int i = 0u; i < count; i++) {

        INT angle = start_angle + (INT)i * step_angle;

        b5_set_scan_angle(angle);

        (void)tk_dly_tsk(B5_SCAN_SETTLE_TICKS);

        INT samples[B5_SAMPLES_PER_ANGLE] = {0};

        unsigned int valid_count = 0u;
        unsigned int attempts = 0u;

        while (valid_count < B5_SAMPLES_PER_ANGLE &&
               attempts < B5_MAX_SAMPLE_ATTEMPTS) {

            INT measured = ultrasonic_read_cm();

            attempts++;

            if (measured > 0 &&
                measured <= (INT)B5_MAX_DISTANCE_CM) {

                samples[valid_count] = measured;
                valid_count++;

            } else {
                *fault_mask |= B5_FAULT_NO_ECHO;
            }

            if (valid_count < B5_SAMPLES_PER_ANGLE &&
                attempts < B5_MAX_SAMPLE_ATTEMPTS) {

                (void)tk_dly_tsk(B5_PING_GAP_TICKS);
            }
        }

        if (valid_count == B5_SAMPLES_PER_ANGLE) {

            INT median = b5_median3(
                samples[0],
                samples[1],
                samples[2]);

            b5_store(data, i, (unsigned int)median);

            tm_printf((UB *)
                "[B5] %d deg | median %d cm | "
                "samples %d,%d,%d | attempts %d\n",
                angle,
                median,
                samples[0],
                samples[1],
                samples[2],
                (INT)attempts);

        } else {

            b5_store(data, i, 0u);

            *fault_mask |= B5_FAULT_NO_ECHO;

            tm_printf((UB *)
                "[B5] %d deg | INVALID | "
                "%d valid from %d attempts\n",
                angle,
                (INT)valid_count,
                (INT)attempts);
        }

        (void)tk_dly_tsk(B5_SCAN_PAUSE_TICKS);
    }
}

/* =========================================================
 * 5. Select nearest valid measurement
 *
 * Exact ties are resolved using the preferred angle.
 * ========================================================= */

static BOOL b5_select_minimum(
    const uint8_t *data,
    unsigned int count,
    INT start_angle,
    INT step_angle,
    INT preferred_angle,
    unsigned int *chosen_index,
    unsigned int *minimum_distance)
{
    unsigned int minimum = B5_MAX_DISTANCE_CM + 1u;
    BOOL found = FALSE;

    for (unsigned int i = 0u; i < count; i++) {

        unsigned int d = b5_read(data, i);

        if (d == 0u) {
            continue;
        }

        if (d < minimum) {
            minimum = d;
            found = TRUE;
        }
    }

    if (!found) {
        return FALSE;
    }

    INT best_error = 10000;
    unsigned int best = 0u;

    for (unsigned int i = 0u; i < count; i++) {

        if (b5_read(data, i) != minimum) {
            continue;
        }

        INT angle = start_angle + (INT)i * step_angle;
        INT error = angle - preferred_angle;

        if (error < 0) {
            error = -error;
        }

        if (error < best_error) {
            best_error = error;
            best = i;
        }
    }

    *chosen_index = best;
    *minimum_distance = minimum;

    return TRUE;
}

/* =========================================================
 * 6. Integer trigonometry
 *
 * Used for APPARENT ultrasonic width only.
 * This does not calculate verified physical width.
 * ========================================================= */

static INT b5_abs(INT value)
{
    return value < 0 ? -value : value;
}

static INT b5_tan_x1000(INT angle)
{
    static const INT table[] = {
        0, 87, 176, 268, 364, 466, 577,
        700, 839, 1000, 1192, 1428, 1732
    };

    angle = b5_abs(angle);

    if (angle > 60) {
        angle = 60;
    }

    return table[angle / 5];
}

static INT b5_cos_x1000(INT angle)
{
    static const INT table[] = {
        1000, 985, 940, 866, 766, 643, 500
    };

    angle = b5_abs(angle);

    if (angle > 60) {
        angle = 60;
    }

    return table[angle / 10];
}

static INT b5_apparent_width_cm(
    INT left_angle,
    INT right_angle,
    INT closest_angle,
    unsigned int closest_cm)
{
    INT depth_mm =
        ((INT)closest_cm * 10 *
         b5_cos_x1000(closest_angle - 90) + 500)
        / 1000;

    INT left_offset = left_angle - 90;
    INT right_offset = right_angle - 90;

    INT left_mm =
        depth_mm * b5_tan_x1000(left_offset) / 1000;

    INT right_mm =
        depth_mm * b5_tan_x1000(right_offset) / 1000;

    if (left_offset < 0) {
        left_mm = -left_mm;
    }

    if (right_offset < 0) {
        right_mm = -right_mm;
    }

    return (b5_abs(right_mm - left_mm) + 5) / 10;
}

/* =========================================================
 * 7. Obstacle profiling and stability
 *
 * No background subtraction.
 *
 * A repeatable ultrasonic region is NOT proof of
 * the obstacle's real physical width.
 * ========================================================= */

static void b5_profile(const uint8_t *data)
{
    static BOOL previous_valid = FALSE;

    static unsigned int previous_first = 0u;
    static unsigned int previous_last = 0u;
    static unsigned int previous_distance = 0u;

    static BOOL previous_left_jump = FALSE;
    static BOOL previous_right_jump = FALSE;

    unsigned int closest_index = 0u;
    unsigned int closest_cm = 0u;

    tm_printf((UB *)
        "\n[B5] === OBSTACLE PROFILE ===\n");

    if (!b5_select_minimum(
            data,
            B5_PROFILE_COUNT,
            30,
            10,
            90,
            &closest_index,
            &closest_cm)) {

        tm_printf((UB *)
            "[B5] No valid profile readings\n"
            "[B5] Obstacle location: UNKNOWN\n"
            "[B5] Physical width estimate: UNKNOWN\n"
            "[B5] Left/right usable clearance: UNKNOWN\n"
            "[B5] Path NOT confirmed clear\n");

        previous_valid = FALSE;
        return;
    }

    INT closest_angle = 30 + (INT)closest_index * 10;

    tm_printf((UB *)
        "[B5] Closest measured point: %d deg | %d cm\n",
        closest_angle,
        (INT)closest_cm);

    if (closest_cm > B5_PROFILE_RANGE_CM) {

        tm_printf((UB *)
            "[B5] No near return within profiling range\n"
            "[B5] Physical width estimate: UNKNOWN\n"
            "[B5] Left/right usable clearance: UNKNOWN\n"
            "[B5] Path NOT confirmed clear\n");

        previous_valid = FALSE;
        return;
    }

    /* 7A. Determine near-minimum direction range */

    unsigned int first_near = B5_PROFILE_COUNT;
    unsigned int last_near = 0u;

    for (unsigned int i = 0u;
         i < B5_PROFILE_COUNT;
         i++) {

        unsigned int d = b5_read(data, i);

        if (d != 0u &&
            d <= closest_cm + B5_NEAR_MIN_MARGIN_CM) {

            if (first_near == B5_PROFILE_COUNT) {
                first_near = i;
            }

            last_near = i;
        }
    }

    INT near_left = 30 + (INT)first_near * 10;
    INT near_right = 30 + (INT)last_near * 10;

    INT direction_span = near_right - near_left;

    tm_printf((UB *)
        "[B5] Near-minimum directions: %d to %d deg\n",
        near_left,
        near_right);

    tm_printf((UB *)
        "[B5] Direction uncertainty: %d deg\n",
        direction_span);

    if (direction_span > B5_LOCATION_SPAN_DEG) {

        tm_printf((UB *)
            "[B5] Obstacle location: AMBIGUOUS\n"
            "[B5] Closest measured direction: %d deg\n",
            closest_angle);

    } else {

        INT centre = (near_left + near_right) / 2;

        if (centre < 80) {

            tm_printf((UB *)
                "[B5] Obstacle location: LEFT candidate\n");

        } else if (centre > 100) {

            tm_printf((UB *)
                "[B5] Obstacle location: RIGHT candidate\n");

        } else {

            tm_printf((UB *)
                "[B5] Obstacle location: FRONT candidate\n");
        }
    }

    /* 7B. Detect contiguous near-return region */

    unsigned int first = closest_index;
    unsigned int last = closest_index;

    unsigned int enter_limit =
        closest_cm + B5_REGION_ENTER_MARGIN_CM;

    unsigned int exit_limit =
        closest_cm + B5_REGION_EXIT_MARGIN_CM;

    while (first > 0u) {

        unsigned int d = b5_read(data, first - 1u);

        if (d == 0u || d > exit_limit) {
            break;
        }

        first--;
    }

    while (last + 1u < B5_PROFILE_COUNT) {

        unsigned int d = b5_read(data, last + 1u);

        if (d == 0u || d > exit_limit) {
            break;
        }

        last++;
    }

    INT first_angle = 30 + (INT)first * 10;
    INT last_angle = 30 + (INT)last * 10;

    INT angular_span = last_angle - first_angle;

    tm_printf((UB *)
        "[B5] Near-return region: %d to %d deg\n",
        first_angle,
        last_angle);

    tm_printf((UB *)
        "[B5] Observed angular span: %d deg\n",
        angular_span);

    /* 7C. Confirm neighbouring strong measurements */

    BOOL consecutive_region = FALSE;

    for (unsigned int i = first; i < last; i++) {

        unsigned int d1 = b5_read(data, i);
        unsigned int d2 = b5_read(data, i + 1u);

        if (d1 != 0u &&
            d2 != 0u &&
            d1 <= enter_limit &&
            d2 <= enter_limit) {

            consecutive_region = TRUE;
            break;
        }
    }

    tm_printf((UB *)
        "[B5] Consecutive-angle confirmation: %s\n",
        consecutive_region ? "YES" : "WEAK");

    /* 7D. Check scan-limit clipping */

    BOOL left_clipped = (first == 0u);
    BOOL right_clipped =
        (last == B5_PROFILE_COUNT - 1u);

    BOOL left_jump = FALSE;
    BOOL right_jump = FALSE;

    if (!left_clipped) {

        unsigned int outside =
            b5_read(data, first - 1u);

        unsigned int inside =
            b5_read(data, first);

        left_jump =
            outside != 0u &&
            outside >= inside + B5_EDGE_JUMP_CM;
    }

    if (!right_clipped) {

        unsigned int inside =
            b5_read(data, last);

        unsigned int outside =
            b5_read(data, last + 1u);

        right_jump =
            outside != 0u &&
            outside >= inside + B5_EDGE_JUMP_CM;
    }

    tm_printf((UB *)
        "[B5] Left boundary: %s\n",
        left_clipped ? "SCAN LIMIT" : "WITHIN SCAN");

    tm_printf((UB *)
        "[B5] Right boundary: %s\n",
        right_clipped ? "SCAN LIMIT" : "WITHIN SCAN");

    tm_printf((UB *)
        "[B5] Left distance transition: %s\n",
        left_jump ? "CANDIDATE" : "UNCONFIRMED");

    tm_printf((UB *)
        "[B5] Right distance transition: %s\n",
        right_jump ? "CANDIDATE" : "UNCONFIRMED");

    BOOL boundaries_complete =
        !left_clipped &&
        !right_clipped &&
        left_jump &&
        right_jump;

    tm_printf((UB *)
        "[B5] Boundary completeness: %s\n",
        boundaries_complete
            ? "TWO CANDIDATE TRANSITIONS"
            : "INCOMPLETE");

    /* 7E. Compare consecutive scans */

    BOOL region_stable = FALSE;
    BOOL boundary_stable = FALSE;

    if (previous_valid) {

        INT first_difference =
            b5_abs((INT)first - (INT)previous_first);

        INT last_difference =
            b5_abs((INT)last - (INT)previous_last);

        INT distance_difference =
            b5_abs((INT)closest_cm -
                   (INT)previous_distance);

        region_stable =
            first_difference <= 1 &&
            last_difference <= 1 &&
            distance_difference <= 3;

        boundary_stable =
            region_stable &&
            left_jump &&
            right_jump &&
            previous_left_jump &&
            previous_right_jump;

        tm_printf((UB *)
            "[B5] Region stability: %s\n",
            region_stable ? "REPEATABLE" : "CHANGED");

        tm_printf((UB *)
            "[B5] Boundary stability: %s\n",
            boundary_stable
                ? "REPEATABLE CANDIDATES"
                : "NOT CONFIRMED");

    } else {

        tm_printf((UB *)
            "[B5] Region stability: FIRST SCAN\n");

        tm_printf((UB *)
            "[B5] Boundary stability: PENDING\n");
    }

    previous_valid = TRUE;
    previous_first = first;
    previous_last = last;
    previous_distance = closest_cm;
    previous_left_jump = left_jump;
    previous_right_jump = right_jump;

    /* 7F. Apparent width projection */

    INT apparent_width = b5_apparent_width_cm(
        first_angle,
        last_angle,
        closest_angle,
        closest_cm);

    tm_printf((UB *)
        "[B5] Apparent projected width: ~%d cm\n",
        apparent_width);

    BOOL trial_usable =
        consecutive_region &&
        boundaries_complete &&
        boundary_stable &&
        angular_span <= B5_MAX_TRIAL_SPAN_DEG &&
        direction_span <= B5_LOCATION_SPAN_DEG;

    if (trial_usable) {

        tm_printf((UB *)
            "[B5] Trial geometric width: ~%d cm\n",
            apparent_width);

        tm_printf((UB *)
            "[B5] Width status: UNCALIBRATED\n");

    } else {

        tm_printf((UB *)
            "[B5] Physical width estimate: UNRELIABLE\n");

        tm_printf((UB *)
            "[B5] Width status: NEEDS BETTER BOUNDARIES\n");
    }

    /* 7G. Conservative region for later avoidance */

    INT avoid_left =
        first_angle - B5_SAFETY_MARGIN_DEG;

    INT avoid_right =
        last_angle + B5_SAFETY_MARGIN_DEG;

    if (avoid_left < 30) {
        avoid_left = 30;
    }

    if (avoid_right > 150) {
        avoid_right = 150;
    }

    tm_printf((UB *)
        "[B5] Conservative avoid region: %d to %d deg\n",
        avoid_left,
        avoid_right);

    tm_printf((UB *)
        "[B5] Left usable clearance: UNKNOWN\n"
        "[B5] Right usable clearance: UNKNOWN\n"
        "[B5] Safe bypass direction: NOT CONFIRMED\n"
        "[B5] Path NOT confirmed clear\n");
}

/* =========================================================
 * 8. Stage 3C - Calibration CSV
 *
 * One line per completed full-profile scan.
 *
 * Fields:
 * scan number,
 * distance at 30,40,...,150 degrees,
 * closest valid distance,
 * closest measured angle
 *
 * 0 means INVALID.
 *
 * Actual obstacle width, placement and distance
 * are recorded separately during experiments.
 * ========================================================= */

static void b5_print_calibration_csv(
    const uint8_t *data,
    unsigned int scan_number)
{
    unsigned int minimum_index = 0u;
    unsigned int minimum_cm = 0u;

    BOOL found = b5_select_minimum(
        data,
        B5_PROFILE_COUNT,
        30,
        10,
        90,
        &minimum_index,
        &minimum_cm);

    INT nearest_angle =
        found ? 30 + (INT)minimum_index * 10 : 0;

    INT nearest_cm =
        found ? (INT)minimum_cm : 0;

    tm_printf((UB *)
        "[B5CSV] %d,%d,%d,%d,%d,%d,%d,%d,%d,"
        "%d,%d,%d,%d,%d,%d,%d\n",
        (INT)scan_number,
        (INT)b5_read(data, 0u),
        (INT)b5_read(data, 1u),
        (INT)b5_read(data, 2u),
        (INT)b5_read(data, 3u),
        (INT)b5_read(data, 4u),
        (INT)b5_read(data, 5u),
        (INT)b5_read(data, 6u),
        (INT)b5_read(data, 7u),
        (INT)b5_read(data, 8u),
        (INT)b5_read(data, 9u),
        (INT)b5_read(data, 10u),
        (INT)b5_read(data, 11u),
        (INT)b5_read(data, 12u),
        nearest_cm,
        nearest_angle);
}

/* =========================================================
 * 9. Buddy 5 isolated test startup
 * ========================================================= */

EXPORT INT usermain(void)
{
    uint8_t coarse[B5_PACKED_BYTES(B5_COARSE_COUNT)];
    uint8_t fine[B5_PACKED_BYTES(B5_FINE_COUNT)];
    uint8_t profile[B5_PACKED_BYTES(B5_PROFILE_COUNT)];

    unsigned int calibration_scan_number = 0u;

    motor_init();
    motor_stop();

    ultrasonic_init();
    servo_init();

    tm_printf((UB *)
        "\n[B5] === STAGE 3C WIDTH CALIBRATION ===\n");

    tm_printf((UB *)
        "[B5] Servo offset: %d deg\n",
        B5_SERVO_OFFSET_DEG);

    tm_printf((UB *)
        "[B5] Intended 90 deg -> Servo command 80 deg\n");

    tm_printf((UB *)
        "[B5] Median: 3 valid readings per angle\n");

    tm_printf((UB *)
        "[B5] Maximum attempts per angle: 5\n");

    tm_printf((UB *)
        "[B5] Packed 9-bit distance storage enabled\n");

    tm_printf((UB *)
        "[B5] Motors disabled\n");

    tm_printf((UB *)
        "[B5CSV] HEADER: "
        "scan,d30,d40,d50,d60,d70,d80,d90,"
        "d100,d110,d120,d130,d140,d150,"
        "min_cm,min_angle\n");

    b5_set_scan_angle(90);

    (void)tk_dly_tsk(1000);

    for (;;) {

        uint8_t fault_mask = 0u;

        unsigned int coarse_index = 0u;
        unsigned int coarse_cm = 0u;

        unsigned int fine_index = 0u;
        unsigned int fine_cm = 0u;

        /* Stage 1: Coarse scan */

        tm_printf((UB *)
            "\n[B5] === COARSE SCAN ===\n");

        b5_scan(
            30,
            30,
            B5_COARSE_COUNT,
            coarse,
            &fault_mask);

        if (b5_select_minimum(
                coarse,
                B5_COARSE_COUNT,
                30,
                30,
                90,
                &coarse_index,
                &coarse_cm)) {

            INT coarse_angle =
                30 + (INT)coarse_index * 30;

            tm_printf((UB *)
                "[B5] Coarse closest: %d deg | %d cm\n",
                coarse_angle,
                (INT)coarse_cm);

            /* Stage 2: Fine scan */

            INT fine_start = coarse_angle - 20;

            if (fine_start < 30) {
                fine_start = 30;
            }

            if (fine_start > 110) {
                fine_start = 110;
            }

            tm_printf((UB *)
                "\n[B5] === FINE SCAN ===\n");

            b5_scan(
                fine_start,
                10,
                B5_FINE_COUNT,
                fine,
                &fault_mask);

            if (b5_select_minimum(
                    fine,
                    B5_FINE_COUNT,
                    fine_start,
                    10,
                    coarse_angle,
                    &fine_index,
                    &fine_cm)) {

                INT fine_angle =
                    fine_start + (INT)fine_index * 10;

                tm_printf((UB *)
                    "[B5] Fine closest: %d deg | %d cm\n",
                    fine_angle,
                    (INT)fine_cm);

                if (fine_cm <= B5_NEAR_OBSTACLE_CM) {

                    tm_printf((UB *)
                        "[B5] Near return detected\n");

                } else {

                    tm_printf((UB *)
                        "[B5] No near return within 20 cm\n");
                }

            } else {

                tm_printf((UB *)
                    "[B5] No valid fine readings\n");
            }

        } else {

            tm_printf((UB *)
                "[B5] No valid coarse readings\n"
                "[B5] Fine scan skipped\n");
        }

        /* Stage 3: Full profile scan */

        tm_printf((UB *)
            "\n[B5] === FULL PROFILE SCAN ===\n");

        b5_scan(
            30,
            10,
            B5_PROFILE_COUNT,
            profile,
            &fault_mask);

        b5_profile(profile);

        /* Stage 3C: Print calibration data */

        calibration_scan_number++;

        b5_print_calibration_csv(
            profile,
            calibration_scan_number);

        tm_printf((UB *)
            "[B5] Test-local fault mask: 0x%02X\n",
            (unsigned int)fault_mask);

        tm_printf((UB *)
            "[B5] Returning to centre\n");

        b5_set_scan_angle(90);

        (void)tk_dly_tsk(B5_CYCLE_PAUSE_TICKS);
    }

    return 0;
}

#else

/* =========================================================
 * Normal team application startup - unchanged
 * ========================================================= */

static BOOL start_task(
    void (*entry)(INT, void *),
    INT priority,
    SZ stack,
    BOOL imu_owner)
{
    T_CTSK spec = {0};

    spec.tskatr = TA_HLNG | TA_RNG3;
    spec.task = entry;
    spec.itskpri = priority;
    spec.stksz = stack;

#if TK_SUPPORT_SMP
    if (imu_owner) {
        spec.tskatr |= TA_ASSPRC;
        spec.assprc = TP_PRC1;
    }
#else
    (void)imu_owner;
#endif

    ID task = tk_cre_tsk(&spec);

    return task > 0 && tk_sta_tsk(task, 0) >= E_OK;
}

#if ROBOT_BUDDY4_IMU_TEST
EXPORT INT usermain(void)
{
    motor_init();
    motor_stop();
    tm_printf((UB *)"[BOOT] BUDDY4 IMU-ONLY: motors stopped; no motion or MQTT tasks\n");
    tm_printf((UB *)"[BOOT] Keep the car level and still for calibration\n");
    if (!robot_shared_init()) {
        tm_printf((UB *)"[BOOT] IMU shared-state initialization failed\n");
        return -1;
    }
    if (!start_task(buddy4_task, BUDDY4_TASK_PRIORITY, 4096, TRUE) ||
        !start_task(buddy4_diagnostics_task, 14, 2048, FALSE)) {
        tm_printf((UB *)"[BOOT] IMU task creation failed; reboot required\n");
    }
    for (;;) {
        motor_stop();
        (void)tk_dly_tsk(1000);
    }
    return 0;
}
#else
EXPORT INT usermain(void)
{
    motor_init();
    motor_stop();

    if (!robot_state_init() ||
        !robot_shared_init() ||
        !encoder_init()) {

        tm_printf((UB *)
            "[BOOT] Shared-state initialization failed; "
            "motors stopped\n");

        return -1;
    }

    if (
#if !ROBOT_WHEEL_SPEED_TEST
        !start_task(
            buddy4_task,
            BUDDY4_TASK_PRIORITY,
            4096,
            TRUE
        ) ||
        !start_task(
            buddy4_diagnostics_task,
            14,
            2048,
            FALSE
        ) ||
#endif
        !start_task(
            robocar_motion_task,
            8,
            2048,
            FALSE
        ) ||
#if !ROBOT_WHEEL_SPEED_TEST
        !start_task(
            perception_task,
            9,
            2048,
            FALSE
        ) ||
#endif
        !start_task(
            display_task,
            10,
            2048,
            FALSE
        )
#if !ROBOT_OFFLINE_TEST
        || !start_task(
            telemetry_mqtt_task,
            11,
            4096,
            FALSE
        )
#endif
        ) {

        tm_printf((UB *)
            "[BOOT] Task creation failed; "
            "reboot required\n");

        for (;;) {
            motor_stop();
            (void)tk_dly_tsk(10);
        }
    }

    for (;;) {
        (void)tk_dly_tsk(1000);
    }

    return 0;
}

#endif /* ROBOT_BUDDY4_IMU_TEST */
#endif /* ROBOT_BUDDY5_ULTRASONIC_TEST */
