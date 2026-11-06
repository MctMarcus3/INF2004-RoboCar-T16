#ifndef ROBOCAR_OBSTACLE_PROFILE_H
#define ROBOCAR_OBSTACLE_PROFILE_H
#include <stdbool.h>
#include <stdint.h>
#define OBSTACLE_SCAN_COUNT 13U
#define OBSTACLE_PACKED_BYTES 15U
/* Feature revision 3: typed sample marker, never a distance or clear path. */
#define OBSTACLE_NO_RETURN 401U
typedef struct
{
    unsigned int closest_cm : 9;
    unsigned int closest_angle : 8;
    unsigned int apparent_width_cm : 10;
    unsigned int left_clearance_cm : 9;
    unsigned int right_clearance_cm : 9;
    unsigned int valid : 1;
    unsigned int width_valid : 1;
    unsigned int boundary_open : 1;
    unsigned int apparent_width_available : 1;
    unsigned int width_inferred : 1; /* tentative no-return boundary */
} ObstacleProfile;
bool obstacle_distance_set(uint8_t packed[OBSTACLE_PACKED_BYTES], unsigned index, unsigned cm);
unsigned obstacle_distance_get(const uint8_t packed[OBSTACLE_PACKED_BYTES], unsigned index);
bool obstacle_no_return_set(uint8_t packed[OBSTACLE_PACKED_BYTES], unsigned index);
bool obstacle_is_no_return(const uint8_t packed[OBSTACLE_PACKED_BYTES], unsigned index);
ObstacleProfile obstacle_profile_analyze(const uint8_t packed[OBSTACLE_PACKED_BYTES]);
/* Diagnostic sampling hint only: midpoint of an observed nearest-group
 * transition, or 0 if no transition was observed. One typed no-return ray is
 * sufficient to investigate a boundary, never to validate width/clearance. */
unsigned obstacle_refinement_center(const uint8_t packed[OBSTACLE_PACKED_BYTES], bool prefer_left);
/* Stage 3 for a stopped targeted scan. Combines only actual coarse/fine
 * observations; duplicate angles prefer the newer fine median, including an
 * invalid fine echo. Width is an uncalibrated flat-face edge-midpoint estimate,
 * never physical width or bypass clearance. No new shared/wire fields. */
ObstacleProfile obstacle_targeted_profile(const uint8_t coarse[OBSTACLE_PACKED_BYTES],
                                         const uint8_t fine[6], unsigned fine_start_deg);
#endif
