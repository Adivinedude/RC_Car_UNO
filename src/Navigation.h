// #ifndef NAVIGATION_H
// #define NAVIGATION_H

// #include "FixedPointReal_4.h"

// /**
//  * @brief Struct to maintain absolute position vectors inside the maze.
//  * Utilizes integer degrees for heading to save memory and match Flash tables.
//  */
// struct s_pose {
//     FixedPointReal_4 x;     // Global X coordinate in mm (Q16.16)
//     FixedPointReal_4 y;     // Global Y coordinate in mm (Q16.16)
//     int16_t          theta; // Global heading angle tracking in integer degrees (0 to 359)
// };

// class cNavigation {
//     private:
//         static s_pose   current_pose;
//         static s_pose   target_pose;
//         static uint32_t last_update_time;
//         static bool     is_navigating;

//     public:
//         cNavigation() = delete;

//         // Establishes baseline grid starting coordinates
//         static void setup(FixedPointReal_4 start_x, FixedPointReal_4 start_y, int16_t start_theta);
        
//         // Non-blocking autopilot task called by the scheduler
//         static uint32_t loop();

//         // Sets the next Cartesian point target coordinates
//         static void DriveToPoint(FixedPointReal_4 x, FixedPointReal_4 y);

//         // State feedback inspection utilities
//         static s_pose GetCurrentPose() { return current_pose; }
//         static bool   IsWorking() { return is_navigating; }
// };

// #endif // NAVIGATION_H
