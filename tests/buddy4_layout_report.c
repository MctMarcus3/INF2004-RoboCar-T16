#include "buddy4_utk.h"
#include "buddy4_codec.h"
#include "robot_state.h"
#include "PID.h"
#include "encoder.h"
#include <stdio.h>
int main(void) {
    printf("Host sizeof buddy4_report_t=%zu snapshot=%zu sample=%zu monitor=%zu runtime=%zu\n",
      sizeof(buddy4_report_t),sizeof(buddy4_snapshot_t),sizeof(imu_sample_t),
      sizeof(imu_monitor_t),sizeof(buddy4_t));
    printf("Pitch/hump field=1 byte; dedicated IMU payload=%u bytes.\n",BUDDY4_WIRE_SIZE);
    printf("RobotState=%zu PIDController=%zu PIDConfig=%zu EncoderCounter=%zu; vehicle payload=26 bytes.\n",
        sizeof(RobotState),sizeof(PIDController),sizeof(PIDConfig),sizeof(EncoderCounter));
    puts("Host ABI sizes are not RP2040 linked RAM; runtime adds stacks/mutex/diagnostics.");
    return 0;
}
