#ifndef AUTOPILOT_H
#define AUTOPILOT_H

    #include "../config.h"
    #include <stdint.h>
    #include "FixedPointReal.h"
    #include "MapData.h"

    class cAutoPilot
    {
        public:
            cAutoPilot() = delete;
            ~cAutoPilot();

            static void setup();
            static uint32_t loop();
            static bool working();

            /* Set the navigation target.
             * x, y : target coordinates in mm (from cMapData::COORD space)
             * speed: desired travel speed in mm/sec (optional, 0 = default)
             */
            static void setTarget(int16_t x, int16_t y, FixedPointReal speed = 0);

            /* Get the last assigned target */
            static int16_t getTargetX() { return p_target_x; }
            static int16_t getTargetY() { return p_target_y; }

            /* Callback for cCommand_Handler to report the result of CMD_ULTRASONIC_CHECK */
            static void reportObstacleCheckResult(bool blocked, FixedPointReal distance);

            /* Force the autopilot into idle, stop the drive, and reset the path finder. */
            static void abort();

            /* calculates the direction to the target relitave to current position and heading.*/
            static uint16_t calculateDirectionToTarget();

        private:
            // Autopilot state machine states
            enum eState : uint8_t
            {
                STATE_IDLE = 0,             // Awaiting new targets
                STATE_SELECT_WAYPOINT,      // Requests a path search from cPathFinder
                STATE_WAIT_FOR_PATHFINDER,  // Yields while path search compiles
                STATE_EXECUTE_MOTION,       // Extracts packet (Spin or Drive) & pushes to cCommand_Handler
                STATE_BRAKING,              // Active steering safety, background pings, & arrival monitoring
                STATE_BRAKING_ACTIVE,       // E-stop active; background pings & path clearance monitoring
                STATE_CHECK_DESTINATION,    // Tests if final global destination has been reached
                STATE_TRIGGER_SCAN,         // Hardware ultrasonic scan sweeps surroundings
                STATE_WAIT_FOR_SCAN,        // Yields while physical sensor head moves
                STATE_GENERATE_WAYPOINTS,   // Computes local open navigation corner nodes
                STATE_WAIT_FOR_WAYPOINTS,   // Yields for waypoint generator completion
                STATE_ERROR                 // Fallback catch-all for failures
            };

            static uint8_t          p_state;            // current state machine state
            static uint8_t          p_next_state;       // next state to call after a scan is complete.
            static int16_t          p_target_x;         // target X coordinate (mm)
            static int16_t          p_target_y;         // target Y coordinate (mm)
            static FixedPointReal   p_target_speed;     // requested travel speed
            static bool             p_target_set;       // true when a target has been assigned
            static bool             p_los_blocked;      // Tracks if the direct target line-of-sight is obstructed

            // Active steering safety / braking fence
            static bool             p_enable_collision_detection;   // Safety monitor armed during physical travel
            static int16_t          p_travel_heading;        // Servo lock angle (degrees) for current travel vector
            static FixedPointReal   p_safety_ping_distance;  // Latest raw background ping range (mm)
            static bool             p_brake_engaged;         // E-stop active; awaiting clear path
            static bool             p_safety_ping_pending;   // True while a background N_21 ping is in flight
            static bool             p_travel_started;        // True once the drive has started for the current travel leg
            
            // Optimization properties
            static int16_t          p_last_servo_angle;      // Tracks last sent servo heading to prevent bus flooding
            static uint32_t         p_break_active_timer;    // Track time the collision avoidance break has been engaged.
    };

#endif // AUTOPILOT_H
