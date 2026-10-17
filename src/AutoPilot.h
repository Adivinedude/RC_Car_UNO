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
            static void reportObstacleCheckResult(bool blocked);

        private:
            // Autopilot state machine states
            enum eState : uint8_t
            {
                STATE_IDLE = 0,
                STATE_ORIENT_SENSOR,
                STATE_WAIT_FOR_SERVO,
                STATE_PING_TARGET,
                STATE_WAIT_FOR_PING,
                STATE_EVALUATE_LOS,
                STATE_WAIT_FOR_LOS,
                STATE_TRIGGER_SCAN,
                STATE_WAIT_FOR_SCAN,
                STATE_GENERATE_WAYPOINTS,
                STATE_WAIT_FOR_WAYPOINTS,
                STATE_SELECT_WAYPOINT,
                STATE_WAIT_FOR_PATHFINDER,
                STATE_TRAVEL,
                STATE_WAIT_FOR_ARRIVAL,
                STATE_TARGET_REACHED,
                STATE_ERROR
            };

            static uint8_t          p_state;            // current state machine state
            static int16_t          p_target_x;         // target X coordinate (mm)
            static int16_t          p_target_y;         // target Y coordinate (mm)
            static FixedPointReal   p_target_speed;     // requested travel speed
            static bool             p_target_set;       // true when a target has been assigned
            static bool             p_los_blocked;      // Tracks if the direct target line-of-sight is obstructed
    };

#endif // AUTOPILOT_H
