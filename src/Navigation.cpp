// #include "Navigation.h"
// #include "Calibrated_Drive.h"
// #include "FixedPointTrig_4.h"
// #include "TB6612.h"

// // Instantiate static memory configurations
// s_pose   cNavigation::current_pose;
// s_pose   cNavigation::target_pose;
// uint32_t cNavigation::last_update_time = 0;
// bool     cNavigation::is_navigating = false;

// // Hook into global PollingScheduler clock pulse variable
// extern uint32_t time_ticks;

// void cNavigation::setup(FixedPointReal_4 start_x, FixedPointReal_4 start_y, int16_t start_theta) {
//     current_pose.x = start_x;
//     current_pose.y = start_y;
//     current_pose.theta = start_theta;
//     last_update_time = time_ticks;
//     is_navigating = false;
// }

// void cNavigation::DriveToPoint(FixedPointReal_4 x, FixedPointReal_4 y) {
//     target_pose.x = x;
//     target_pose.y = y;
//     is_navigating = true;
// }

// uint32_t cNavigation::loop() {
//     // 1. Calculate the elapsed execution window (Delta-T) in 0.5us scheduler units
//     uint32_t current_time = time_ticks;
//     uint32_t dt_ticks = current_time - last_update_time;
//     last_update_time = current_time;

//     // 2. Poll low-level operational execution flags via the friend linkage
//     bool drive_active = cCalibrated_Drive::working();
    
//     if (drive_active && dt_ticks > 0) {
//         // Fetch active open-loop speed matching current voltage tables
//         FixedPointReal_4 active_speed = cCalibrated_Drive::p_speed; 
        
//         // --- PROVEN SAFE RAW BIT-MATH SHIFT ENGINE ---
//         // Preserves the Q16.16 scaling properties exactly without triggering constructors.
//         // 1 second = 2,000,000 ticks at your 0.5us task scheduler baseline.
//         int32_t raw_delta = ((int64_t)active_speed.getRaw() * (int32_t)dt_ticks) / 2000000LL;
//         FixedPointReal_4 delta_dist = FixedPointReal_4(raw_delta, true);

//         // Read active opcode directly out of the low-level register hook
//         uint8_t active_cmd = cCalibrated_Drive::p_command;
        
//         switch (active_cmd) {
//             case DRIVE_FORWARD:
//                 // Accumulate spatial steps by applying our high-speed Flash lookup table projections
//                 current_pose.x += delta_dist * FixedPointReal_4::cos(current_pose.theta);
//                 current_pose.y += delta_dist * FixedPointReal_4::sin(current_pose.theta);
//                 break;

//             case DRIVE_BACKWARD:
//                 current_pose.x -= delta_dist * FixedPointReal_4::cos(current_pose.theta);
//                 current_pose.y -= delta_dist * FixedPointReal_4::sin(current_pose.theta);
//                 break;

//             case DRIVE_LEFT_SPIN:
//                 // Tracks rotational change when mechanical wheel slip occurs.
//                 // Shifting raw value down handles quick integer degree estimations.
//                 // This formula safely gets replaced once your MPU6050 Gyro is active.
//                 current_pose.theta += (int16_t)(delta_dist.getRaw() >> 19); 
//                 break;

//             case DRIVE_RIGHT_SPIN:
//                 current_pose.theta -= (int16_t)(delta_dist.getRaw() >> 19);
//                 break;
//         }

//         // Enforce boundary logic constraints to normalize orientation between 0 and 359 degrees
//         current_pose.theta = current_pose.theta % 360;
//         if (current_pose.theta < 0) current_pose.theta += 360;
//     }

//     // 3. CLOSED-LOOP AUTOPILOT GUIDANCE CONTROLLER
//     if (is_navigating) {
//         FixedPointReal_4 dx = target_pose.x - current_pose.x;
//         FixedPointReal_4 dy = target_pose.y - current_pose.y;

//         // Bounding Arrival Target Verification Check: If within 10mm, execute a clean halt
//         if (dx.fixed_abs() < FixedPointReal_4(10) && dy.fixed_abs() < FixedPointReal_4(10)) {
//             cCalibrated_Drive::cmd(DRIVE_STOP);
//             is_navigating = false;
//             return 20000; // Sleep task for 10ms (20,000 ticks at 0.5us resolution scale)
//         }

//         // If the low-level physical motors have finished their current movement instructions,
//         // compute the next geometric trajectory update vector step.
//         if (!drive_active) {
//             // Read next vector orientation from high-speed binary lookup arc-tangent table
//             int16_t target_heading = FixedPointReal_4::atan2(dy, dx);
//             int16_t steering_error = target_heading - current_pose.theta;

//             // Normalize rotational error corrections safely across the -180 to +180 gap
//             if (steering_error > 180)  steering_error -= 360;
//             if (steering_error < -180) steering_error += 360;

//             // If heading error is greater than 5 degrees, force an in-place turn calculation
//             if (steering_error > 5 || steering_error < -5) {
//                 uint8_t turn_cmd = (steering_error > 0) ? DRIVE_LEFT_SPIN : DRIVE_RIGHT_SPIN;
//                 uint16_t abs_error = (steering_error < 0) ? -steering_error : steering_error;
                
//                 // Directly pass absolute degree count changes down into distance parameter field
//                 // Safe pass-through behavior enforced by your command handler's new DRIVE_EOL check!
//                 cCalibrated_Drive::cmd(turn_cmd, FixedPointReal_4((int32_t)abs_error), FixedPointReal_4(150));
//             } else {
//                 // Direction vector matches target angle; calculate remaining line-of-sight distance
//                 FixedPointReal_4 straight_distance = ((dx * dx) + (dy * dy)).sqrt();
//                 cCalibrated_Drive::cmd(DRIVE_FORWARD, straight_distance, FixedPointReal_4(200));
//             }
//         }
//     }

//     return 20000; // Yield execution task; sleep loop for 10ms
// }
