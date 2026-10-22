#ifndef MOTION_FEEDBACK_H
#define MOTION_FEEDBACK_H
#include "encoder.h"
typedef struct {
    EncoderReading previous;
    uint64_t sample_us;
    uint64_t diagnostic_us;
    uint64_t left_stall_since_us, right_stall_since_us;
    unsigned int stalled : 1;
    unsigned int valid : 1;
    unsigned int left_bad_samples : 2;
    unsigned int right_bad_samples : 2;
    signed int left_dcms : 11;
    signed int right_dcms : 11;
} MotionFeedback;
void motion_feedback_init(MotionFeedback *feedback, uint64_t now);
void motion_feedback_update(MotionFeedback *feedback, uint64_t now);
#endif
