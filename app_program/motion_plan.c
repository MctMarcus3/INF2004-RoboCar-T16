#include "motion_plan.h"
#include <stdlib.h>
bool motion_request_valid(const MotionRequest *r)
{
    if (!r || r->left_dcms < -1000 || r->left_dcms > 1000 || r->right_dcms < -1000 ||
        r->right_dcms > 1000)
    {
        return false;
    }
    if (r->mode == MOTION_DISTANCE)
    {
        return r->distance_mm >= -60000 && r->distance_mm <= 60000 && r->speed_dcms > 0 &&
               r->speed_dcms <= 1000;
    }
    if (r->mode == MOTION_TURN)
    {
        return r->angle_ddeg >= -3600 && r->angle_ddeg <= 3600 && r->speed_dcms > 0 &&
               r->speed_dcms <= 1000;
    }
    return true;
}
void motion_plan_update(MotionPlan *p, const MotionRequest *r, int32_t lm, int32_t rm, uint32_t now,
                        bool permitted, uint16_t track, int16_t *left, int16_t *right)
{
    *left = 0;
    *right = 0;
    if (!motion_request_valid(r))
    {
        p->active = 0;
        p->failed = 1;
        return;
    }
    if (p->sequence != r->sequence)
    {
        p->sequence = r->sequence;
        p->left_start_mm = lm;
        p->right_start_mm = rm;
        p->started_ms = now;
        p->failed = 0;
        p->paused = 0;
        p->active = r->mode != MOTION_STOP;
    }
    if (!permitted)
    {
        if (p->active)
        {
            if (!p->paused)
            {
                p->blocked_since_ms = now;
                p->paused = 1;
            }
            else if ((uint32_t)(now - p->blocked_since_ms) > 500U)
            {
                p->active = 0;
                p->failed = 1;
            }
        }
        return; /* Hold request until fresh clearance; never acknowledge a blocked move as
                   completed. */
    }
    p->paused = 0;
    if (r->mode == MOTION_STOP || !p->active || p->failed)
    {
        return;
    }
    if (r->mode == MOTION_SPEED)
    {
        *left = r->left_dcms;
        *right = r->right_dcms;
        return;
    }
    int64_t dl = (int64_t)lm - p->left_start_mm, dr = (int64_t)rm - p->right_start_mm;
    int64_t target;
    int direction;
    if (r->mode == MOTION_DISTANCE)
    {
        direction = r->distance_mm < 0 ? -1 : 1;
        target = abs(r->distance_mm);
        if (direction * dl >= target && direction * dr >= target)
        {
            p->active = 0;
            return;
        }
        *left = direction * dl >= target ? 0 : (int16_t)(direction * (int)r->speed_dcms);
        *right = direction * dr >= target ? 0 : (int16_t)(direction * (int)r->speed_dcms);
        /* Distance mismatch correction feeds the independently closed wheel loops. */
        int64_t mismatch = direction * (dl - dr);
        if (mismatch > 3 && *left)
        {
            *left = (int16_t)(*left * 3 / 4);
        }
        if (mismatch < -3 && *right)
        {
            *right = (int16_t)(*right * 3 / 4);
        }
    }
    else
    {
        if (!track)
        {
            p->active = 0;
            p->failed = 1;
            return;
        }
        direction = r->angle_ddeg < 0 ? -1 : 1;
        /* wheel arc = pi * track * angle_ddeg / 3600; pi=355/113 */
        target = ((int64_t)355 * track * abs(r->angle_ddeg) + 203400) / (113 * 3600);
        if (-direction * dl >= target && direction * dr >= target)
        {
            p->active = 0;
            return;
        }
        *left = -direction * dl >= target ? 0 : (int16_t)(-direction * (int)r->speed_dcms);
        *right = direction * dr >= target ? 0 : (int16_t)(direction * (int)r->speed_dcms);
        /* Keep the two wheels in step (19 Nov field runs): a wheel that runs
         * ahead finishes its arc first, the other then pivots the car about
         * it, and every turn slides the car sideways by a few cm. */
        int64_t lead = -direction * dl - direction * dr;
        if (lead > 3 && *left)
        {
            *left = (int16_t)(*left * 3 / 4);
        }
        if (lead < -3 && *right)
        {
            *right = (int16_t)(*right * 3 / 4);
        }
    }
    /* Watchdog allows nominal travel time plus five seconds. A missing encoder
     * cannot turn a distance primitive into an unbounded motor run. */
    uint32_t limit = (uint32_t)(target * 1000U / (r->speed_dcms ? r->speed_dcms : 1U)) + 5000U;
    if ((uint32_t)(now - p->started_ms) > limit)
    {
        p->active = 0;
        p->failed = 1;
        *left = 0;
        *right = 0;
    }
}
