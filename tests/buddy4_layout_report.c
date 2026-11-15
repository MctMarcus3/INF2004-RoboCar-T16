#include "buddy4_utk.h"
#include "buddy4_codec.h"
#include "robot_state.h"
#include "PID.h"
#include "encoder.h"
#include "robot_protocol.h"
#include <stdio.h>
int main(void) {
    printf("Host sizeof buddy4_report_t=%zu snapshot=%zu sample=%zu monitor=%zu runtime=%zu\n",
      sizeof(buddy4_report_t),sizeof(buddy4_snapshot_t),sizeof(imu_sample_t),
      sizeof(imu_monitor_t),sizeof(buddy4_t));
    printf("Legacy standalone IMU codec=%u bytes; active full-system binary frame=%u bytes.\n",
        BUDDY4_WIRE_SIZE,ROBOT_FULL_BYTES);
    printf("RobotState=%zu PIDController=%zu PIDConfig=%zu EncoderCounter=%zu; legacy vehicle codec=%u bytes.\n",
        sizeof(RobotState),sizeof(PIDController),sizeof(PIDConfig),sizeof(EncoderCounter),ROBOT_TELEMETRY_BYTES);
    puts("Buddy4 private elapsed timer=26 meaningful bits; local error latch=1 bit; wire schema unchanged.");
    puts("Host ABI sizes are not RP2040 linked RAM; runtime adds stacks/mutex/diagnostics.");
    return 0;
}
