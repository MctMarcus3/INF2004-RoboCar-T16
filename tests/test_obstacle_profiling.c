/* Synthetic geometry and independent trigonometric reference; no hardware. */
#include "obstacle_profile.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void fine_set(uint8_t *p, unsigned i, unsigned value)
{
    for (unsigned bit = 0; bit < 9U; ++bit)
    {
        unsigned at = i*9U+bit;
        p[at/8U] = (uint8_t)((p[at/8U] & ~(1U << (at%8U))) | (((value>>bit)&1U) << (at%8U)));
    }
}
static void fixture(uint8_t *coarse, uint8_t *fine, unsigned depth)
{
    memset(coarse,0,15);
    memset(fine,0,6);
    for (unsigned i = 0; i < 5; ++i)
    {
        assert(obstacle_distance_set(coarse,i*3U,i == 2U ? depth : 400U));
        fine_set(fine,i,i == 0U || i == 4U ? 400U : depth);
    }
}
int main(void)
{
    uint8_t coarse[15], fine[6];
    for (unsigned depth = 5; depth <= 300; depth += 5)
    {
        fixture(coarse,fine,depth);
        ObstacleProfile p = obstacle_targeted_profile(coarse,fine,80,false);
        double y = depth*sin(85.0*3.141592653589793/180.0);
        unsigned expected = (unsigned)floor(2.0*y*tan(7.5*3.141592653589793/180.0)+0.5);
        assert(p.valid && p.closest_cm == depth && p.closest_angle == 90U);
        assert(p.apparent_width_available && !p.width_valid && !p.boundary_open);
        assert(abs((int)p.apparent_width_cm-(int)expected) <= 1);
        assert(!p.left_clearance_cm && !p.right_clearance_cm);
        /* Missing unrelated coarse data cannot invalidate two directly
         * observed fine edge brackets. A missing adjacent echo must do so. */
        assert(obstacle_distance_set(coarse,3,0));
        assert(obstacle_targeted_profile(coarse,fine,80,false).apparent_width_available);
        fine_set(fine,0,0);
        assert(!obstacle_targeted_profile(coarse,fine,80,false).apparent_width_available);
    }
    fixture(coarse,fine,40);
    fine_set(fine,0,401);
    assert(!obstacle_targeted_profile(coarse,fine,80,false).apparent_width_available);
    fixture(coarse,fine,40);
    fine[5] |= 0x20U;
    assert(!obstacle_targeted_profile(coarse,fine,80,false).apparent_width_available);
    fixture(coarse,fine,40);
    assert(!obstacle_targeted_profile(coarse,fine,29,false).apparent_width_available);
    assert(!obstacle_targeted_profile(coarse,fine,131,false).apparent_width_available);
    memset(fine,0,sizeof(fine));
    ObstacleProfile p = obstacle_targeted_profile(coarse,fine,80,false);
    assert(p.closest_cm == 40 && p.closest_angle == 90 && !p.apparent_width_available);
    fine_set(fine,2,40);
    assert(!obstacle_targeted_profile(coarse,fine,80,false).apparent_width_available);
    for (unsigned i = 0; i < 13; ++i) assert(obstacle_distance_set(coarse,i,40));
    for (unsigned i = 0; i < 5; ++i) fine_set(fine,i,40);
    assert(!obstacle_targeted_profile(coarse,fine,80,false).apparent_width_available);
    assert(!obstacle_targeted_profile(coarse,fine,30,false).apparent_width_available);
    assert(!obstacle_targeted_profile(coarse,fine,130,false).apparent_width_available);
    assert(!obstacle_targeted_profile(NULL,fine,80,false).valid);
    assert(!obstacle_targeted_profile(coarse,NULL,80,false).valid);
    memset(coarse,0,sizeof(coarse));
    memset(fine,0,sizeof(fine));
    for (unsigned i = 0; i < 5U; ++i)
    {
        if (i == 2U) assert(obstacle_distance_set(coarse,i*3U,40));
        else assert(obstacle_no_return_set(coarse,i*3U));
        fine_set(fine,i,i == 0U || i == 4U ? OBSTACLE_NO_RETURN : 40U);
    }
    p = obstacle_targeted_profile(coarse,fine,80,false);
    assert(p.valid && p.apparent_width_available && p.width_inferred && p.boundary_open);
    assert(p.apparent_width_cm >= 10U && p.apparent_width_cm <= 11U);
    assert(!p.width_valid && !p.left_clearance_cm && !p.right_clearance_cm);
    assert(obstacle_distance_get(coarse,3) == 0 && obstacle_is_no_return(coarse,3));
    assert(!obstacle_distance_set(coarse,3,OBSTACLE_NO_RETURN));
    assert(obstacle_distance_set(coarse,3,0)); /* one unknown outside slot blocks the edge */
    assert(!obstacle_targeted_profile(coarse,fine,80,false).apparent_width_available);
    for (unsigned i = 0; i < 13U; ++i) assert(obstacle_no_return_set(coarse,i));
    for (unsigned i = 0; i < 5U; ++i) fine_set(fine,i,OBSTACLE_NO_RETURN);
    assert(!obstacle_targeted_profile(coarse,fine,80,false).valid);
    for (unsigned i = 4; i <= 8U; ++i) assert(obstacle_distance_set(coarse,i,40));
    p = obstacle_profile_analyze(coarse);
    assert(p.apparent_width_available && p.width_inferred && p.boundary_open && !p.width_valid);
    assert(p.apparent_width_cm > 30U && p.apparent_width_cm < 40U);
    assert(!p.left_clearance_cm && !p.right_clearance_cm);
    puts("Stage 3: independent flat-face width reference at 60 distances, tentative no-background edges, nearest surface, "
         "missing/reserved echoes, scan limits, fine fallback and no physical-width/clearance claims passed.");
}
