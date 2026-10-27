#include "robot_shared.h"
#include "buddy4_kernel.h"
#include <string.h>
static ID state_mutex;
static buddy4_snapshot_t latest;
static imu_odometry_t odometry;
static struct { unsigned int mask : 5; } fault_state;
#define faults fault_state.mask
bool robot_shared_init(void)
{
    T_CMTX spec = {0};
    if (state_mutex > 0) return false; /* startup-only, not lazy init */
    spec.mtxatr = TA_INHERIT;
    state_mutex = tk_cre_mtx(&spec);
    if (state_mutex <= 0) return false;
    memset(&latest, 0, sizeof(latest));
    latest.flags = IMU_HEIGHT_EXPERIMENTAL;
    faults = FAULT_IMU_FAIL; /* unavailable until calibration + fresh sample */
    return true;
}
static bool lock_state(void)
{
    return state_mutex > 0 && tk_loc_mtx(state_mutex, TMO_FEVR) == E_OK;
}
bool robot_shared_publish_imu(const buddy4_snapshot_t *s)
{
    if (s == NULL || !lock_state()) return false;
    latest = *s;
    if ((s->flags & IMU_VALID) != 0U) faults &= (uint8_t)~FAULT_IMU_FAIL;
    else faults |= FAULT_IMU_FAIL;
    return tk_unl_mtx(state_mutex) == E_OK;
}
bool robot_shared_read_imu(uint64_t now, buddy4_snapshot_t *out, uint8_t *mask)
{
    if (out == NULL || mask == NULL || !lock_state()) return false;
    *out = latest;
    buddy4_apply_freshness(out, now);
    if ((out->flags & IMU_VALID) == 0U) faults |= FAULT_IMU_FAIL;
    *mask = faults;
    return tk_unl_mtx(state_mutex) == E_OK;
}
bool robot_shared_update_fault(uint8_t owned, bool active)
{
    if (owned == 0U || (owned & (uint8_t)~FAULT_ALL) != 0U ||
        (owned & FAULT_IMU_FAIL) != 0U || !lock_state()) return false;
    if (active) faults |= owned;
    else faults &= (uint8_t)~owned;
    return tk_unl_mtx(state_mutex) == E_OK;
}

bool robot_shared_publish_odometry(const imu_odometry_t *s) {
    if (!s || !lock_state()) return false;
    uint32_t discontinuities=odometry.discontinuities + (s->valid ? 0U : 1U);
    odometry=*s;
    odometry.discontinuities=discontinuities;
    return tk_unl_mtx(state_mutex)==E_OK;
}
bool robot_shared_read_odometry(imu_odometry_t *s) {
    if (!s || !lock_state()) return false;
    *s=odometry;
    return tk_unl_mtx(state_mutex)==E_OK;
}
