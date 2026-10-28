#include "buddy4_runtime.h"
#include "buddy4_utk.h"

#include <string.h>
#include <tm/tmonitor.h>

#define TIMER_HI (*(volatile const uint32_t *)0x40054024U)
#define TIMER_LO (*(volatile const uint32_t *)0x40054028U)

static buddy4_t imu;
static buddy4_snapshot_t snapshot;

uint64_t buddy4_time_us(void) {
#ifdef BUDDY4_HOST_TEST
  extern uint64_t buddy4_test_time_us(void);
  return buddy4_test_time_us();
#else
  uint32_t a, b, lo;

  do {
    a = TIMER_HI;
    lo = TIMER_LO;
    b = TIMER_HI;
  } while (a != b);

  return ((uint64_t)a << 32U) | lo;
#endif
}

static uint32_t bounded_u32(uint64_t value) {
  return value > UINT32_MAX ? UINT32_MAX : (uint32_t)value;
}

static void sleep_until(uint64_t deadline) {
  uint64_t now = buddy4_time_us();

  if (deadline > now)
    (void)tk_dly_tsk((RELTIM)((deadline - now + 999U) / 1000U));
}

bool buddy4_startup_ready(void) {
  buddy4_snapshot_t s;
  uint8_t mask;

  return robot_shared_read_imu(buddy4_time_us(), &s, &mask) &&
         (s.flags & (IMU_CALIBRATED | IMU_VALID)) ==
             (IMU_CALIBRATED | IMU_VALID);
}

void buddy4_task(INT stacd, void *exinf) {
  uint64_t next;

  struct {
    unsigned int healthy : 2;
    unsigned int previous_impact : 1;
    unsigned int gap : 1;
    unsigned int overrun : 1;
  } history = {0};

  (void)stacd;
  (void)exinf;

  memset(&snapshot, 0, sizeof(snapshot));
  snapshot.flags = IMU_HEIGHT_EXPERIMENTAL;

  for (;;) {
    snapshot.flags = IMU_HEIGHT_EXPERIMENTAL;
    (void)robot_shared_publish_imu(&snapshot);

    if (!buddy4_init(&imu)) {
      snapshot.flags |= IMU_INIT_ERROR;
    } else if (!buddy4_calibrate_stationary(&imu, BUDDY4_CALIBRATION_SAMPLES,
                                            IMU_PERIOD_MS)) {
      snapshot.flags |= IMU_CAL_ERROR;
      lsm303dlhc_close(&imu.sensor);
    } else {
      break;
    }

    (void)robot_shared_publish_imu(&snapshot);

    /* Retry while startup motion gate remains closed. */
    (void)tk_dly_tsk(1000);
  }

  snapshot.flags = IMU_CALIBRATED | IMU_HEIGHT_EXPERIMENTAL;
  next = buddy4_time_us();

  for (;;) {
    uint64_t start, finish, elapsed, late;
    const buddy4_report_t *r;

    sleep_until(next);
    start = buddy4_time_us();

    late = start > next ? start - next : 0U;
    if (late > snapshot.max_release_lateness_us)
      snapshot.max_release_lateness_us = bounded_u32(late);

    snapshot.flags = IMU_CALIBRATED | IMU_HEIGHT_EXPERIMENTAL;

    if (history.overrun)
      snapshot.flags |= IMU_OVERRUN;

    history.overrun = false;

    if (history.gap || (snapshot.sequence != 0U &&
                        start - snapshot.timestamp_us > IMU_STALE_US)) {
      /*
       * Retain calibration and historical hump totals.
       * Discard the incomplete sequence and stale velocity
       * before new processing.
       */
      imu_monitor_abort_hump(&imu.monitor, HUMP_REASON_SENSOR_GAP);

      imu.monitor.hump_completed = false;
      imu.monitor.initialized = false;
      imu.monitor.hump_state = IMU_HUMP_IDLE;
      imu.monitor.hump_sequence_active = false;
      imu.monitor.hump_descent_seen = false;
      imu.monitor.vertical_velocity_um_s = 0;
      imu.monitor.current_hump_height_um = 0;
      imu.monitor.peak_hump_height_um = 0;
      imu.monitor.collision_hold_until_us = 0;

      history.healthy = 0;
      history.previous_impact = false;
      history.gap = false;
    }

    if (!buddy4_update(&imu)) {
      imu_monitor_abort_hump(&imu.monitor, HUMP_REASON_SENSOR_GAP);

      snapshot.hump_result = imu.monitor.hump_result;
      snapshot.height_valid = 0;
      snapshot.current_height_mm = 0;
      snapshot.current_peak_height_mm = 0;
      snapshot.flags |= IMU_READ_ERROR;
      snapshot.read_errors++;

      history.healthy = 0;
      history.gap = true;
    } else {
      r = buddy4_get_report(&imu);

      if (history.healthy < IMU_RECOVERY_SAMPLES)
        history.healthy++;

      if (history.healthy >= IMU_RECOVERY_SAMPLES)
        snapshot.flags |= IMU_VALID;

      snapshot.timestamp_us = r->timestamp_us;
      snapshot.sequence++;

      if (snapshot.sequence == 0U)
        snapshot.sequence = 1U;

      snapshot.pitch_cd = r->pitch_cd;
      snapshot.roll_cd = r->roll_cd;
      snapshot.heading_cd = r->heading_cd;
      snapshot.turn_ddps = r->turn_ddps;
      snapshot.acceleration_mg = r->acceleration_mg;

      snapshot.current_height_mm = r->current_height_mm;
      snapshot.last_height_mm = r->last_height_mm;
      snapshot.maximum_height_mm = r->maximum_height_mm;
      snapshot.completed_humps = r->completed_hump_count;
      snapshot.hump_result = r->hump_result;

      snapshot.height_valid = r->height_valid;
      snapshot.last_height_valid = r->last_height_valid;
      snapshot.maximum_height_valid = r->maximum_height_valid;
      snapshot.current_peak_height_mm = r->current_peak_height_mm;

      snapshot.state = (uint8_t)((unsigned)r->hump_state |
                                 ((unsigned)r->motion_event << 2U) |
                                 (r->collision_detected ? 32U : 0U) |
                                 (r->hump_completed ? 64U : 0U));

      if (r->collision_detected && !history.previous_impact)
        snapshot.impact_count++;

      history.previous_impact = r->collision_detected;
    }

    /*
     * Measure through the protected publication.
     * Metrics appear in the following report, keeping the
     * second copy out of the critical path.
     */
    (void)robot_shared_publish_imu(&snapshot);

    finish = buddy4_time_us();
    elapsed = finish - start;

    if (elapsed > snapshot.max_execution_us)
      snapshot.max_execution_us = bounded_u32(elapsed);

    next += IMU_PERIOD_US;

    if (finish > next) {
      uint64_t missed = (finish - next) / IMU_PERIOD_US + 1U;

      snapshot.deadline_misses += bounded_u32(missed);
      history.overrun = true;
      next += missed * IMU_PERIOD_US;
    }

    /* No console or networking in the acquisition task. */
  }
}

static void imu_print_decimal(const char *label, int value, unsigned scale,
                              unsigned decimals) {
  unsigned mag = (unsigned)(value < 0 ? -value : value);

  tm_printf((UB *)"%s=%s%u.", label, value < 0 ? "-" : "", mag / scale);

  if (decimals == 2U)
    tm_printf((UB *)"%02u", mag % scale);
  else if (decimals == 3U)
    tm_printf((UB *)"%03u", mag % scale);
  else
    tm_printf((UB *)"%u", mag % scale);
}

void buddy4_diagnostics_task(INT stacd, void *exinf) {
  uint32_t last_result_sequence = 0;
  int previous_calibration_status = -1;

  (void)stacd;
  (void)exinf;

  for (;;) {
    buddy4_snapshot_t s;
    uint8_t faults;

    if (robot_shared_read_imu(buddy4_time_us(), &s, &faults)) {
      int calibration_status;

      if (s.flags & IMU_CALIBRATED)
        calibration_status = 3;
      else if (s.flags & IMU_INIT_ERROR)
        calibration_status = 1;
      else if (s.flags & IMU_CAL_ERROR)
        calibration_status = 2;
      else
        calibration_status = 0;

      /* Print startup messages only when the status changes. */
      if (calibration_status != previous_calibration_status) {
        switch (calibration_status) {
        case 0:
          tm_printf((UB *)"[CALIBRATING] Keep the car flat and still...\n");
          break;

        case 1:
          tm_printf(
              (UB *)"[ERROR] Sensor initialization failed. Retrying...\n");
          break;

        case 2:
          tm_printf((UB *)"[ERROR] Calibration failed. Keep the car flat "
                          "and still. Retrying...\n");
          break;

        case 3:
          tm_printf((UB *)"\n[READY] Calibration complete. "
                          "You can start testing.\n");
          break;
        }

        previous_calibration_status = calibration_status;
      }

      /* Do not show normal readings before calibration succeeds. */
      if (!(s.flags & IMU_CALIBRATED)) {
        (void)tk_dly_tsk(500);
        continue;
      }

      if (s.hump_result.sequence != last_result_sequence) {
        uint32_t delta = s.hump_result.sequence - last_result_sequence;

        if (delta > 1U)
          tm_printf((UB *)"HUMP: %u new results; showing latest only\n",
                    (unsigned)delta);

        if (s.hump_result.kind == HUMP_RESULT_COMPLETED &&
            s.last_height_valid) {
          tm_printf((UB *)"HUMP COMPLETED: height=%u mm [experimental]\n",
                    (unsigned)s.last_height_mm);
        } else if (s.hump_result.kind == HUMP_RESULT_COMPLETED) {
          tm_printf((UB *)"HUMP COMPLETED: height unavailable "
                          "(encoder path invalid)\n");
        } else if (s.hump_result.kind == HUMP_RESULT_INCOMPLETE) {
          tm_printf((UB *)"HUMP INCOMPLETE: %s\n",
                    imu_hump_reason_name(s.hump_result.reason));
        }

        last_result_sequence = s.hump_result.sequence;
      }

      tm_printf((UB *)"incomplete humps=%u\n",
                (unsigned)s.hump_result.incomplete_count);

      bool valid = (s.flags & IMU_VALID) && !(s.flags & IMU_STALE);

      tm_printf((UB *)"\n--- IMU sample %u ---\n", (unsigned)s.sequence);

      if (valid) {
        imu_print_decimal("pitch", s.pitch_cd, 100U, 2U);
        tm_printf((UB *)" deg | ");

        imu_print_decimal("roll", s.roll_cd, 100U, 2U);
        tm_printf((UB *)" deg | ");

        imu_print_decimal("heading", s.heading_cd, 100U, 2U);
        tm_printf((UB *)" deg\n");

        imu_print_decimal("turn", s.turn_ddps, 10U, 1U);
        tm_printf((UB *)" deg/s | ");

        imu_print_decimal("acc", s.acceleration_mg, 1000U, 3U);

        tm_printf(
            (UB *)" g\nstate=%s | event=%s\n",
            imu_hump_state_name((imu_hump_state_t)(s.state & 3U)),
            imu_motion_event_name((imu_motion_event_t)((s.state >> 2U) & 7U)));

        tm_printf((UB *)"height method: pitch + encoder [experimental]\n");

        if (s.height_valid) {
          tm_printf((UB *)"current=%d mm | current peak=%u mm\n",
                    (int)s.current_height_mm,
                    (unsigned)s.current_peak_height_mm);
        } else {
          tm_printf((UB *)"current height unavailable "
                          "(inactive or invalid encoder path)\n");
        }

        if (s.last_height_valid)
          tm_printf((UB *)"last=%u mm\n", (unsigned)s.last_height_mm);
        else
          tm_printf((UB *)"last height unavailable\n");

        if (s.maximum_height_valid)
          tm_printf((UB *)"max completed=%u mm\n",
                    (unsigned)s.maximum_height_mm);
        else
          tm_printf((UB *)"max completed unavailable\n");
      } else {
        tm_printf((UB *)"Readings unavailable: %s\n",
                  (s.flags & IMU_STALE) ? "stale or no samples yet"
                                        : "invalid");
      }

      tm_printf((UB *)"sensor=%s | calibrated=%s | timing=%s\n",
                (faults & FAULT_IMU_FAIL) ? "FAULT"
                                          : (valid ? "OK" : "WAITING"),
                (s.flags & IMU_CALIBRATED) ? "yes" : "no",
                (s.flags & IMU_OVERRUN) ? "OVERRUN" : "OK");

      if (s.flags & IMU_INIT_ERROR)
        tm_printf((UB *)"Fault: sensor initialization failed\n");

      if (s.flags & IMU_READ_ERROR)
        tm_printf((UB *)"Fault: sensor read failed\n");

      if (s.flags & IMU_CAL_ERROR)
        tm_printf(
            (UB *)"Fault: calibration failed; keep car level and still\n");

      tm_printf((UB *)"totals: impacts=%u | completed humps=%u | "
                      "read errors=%u\n",
                (unsigned)s.impact_count, (unsigned)s.completed_humps,
                (unsigned)s.read_errors);

      tm_printf((UB *)"timing: max execution=%u us | max lateness=%u us | "
                      "missed releases=%u\n",
                (unsigned)s.max_execution_us,
                (unsigned)s.max_release_lateness_us,
                (unsigned)s.deadline_misses);
    }

    (void)tk_dly_tsk(500);
  }
}