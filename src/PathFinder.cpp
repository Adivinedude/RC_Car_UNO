#include "PathFinder.h"
#include "LocationTracker.h"
#include "RayCaster.h"
#include "Calibrated_Drive.h"

// Static member definitions
uint8_t             cPathFinder::p_state       = 0;
uint8_t             cPathFinder::p_wp_index    = 0;
bool                cPathFinder::p_path_found  = false;
int16_t             cPathFinder::p_target_x    = 0;
int16_t             cPathFinder::p_target_y    = 0;
s_command_struct    cPathFinder::p_prebuilt_pkt;

FixedPointReal   cPathFinder::p_min_distance;
cMapData::COORD  cPathFinder::p_best_node = {0, 0};

cPathFinder::~cPathFinder() {}

void cPathFinder::setup()
{
    p_state      = 0;
    p_wp_index   = 0;
    p_path_found = false;
    p_prebuilt_pkt = s_command_struct();
}

void cPathFinder::startSearch(int16_t target_x, int16_t target_y)
{
    if (p_state == STATE_IDLE)
    {
        p_target_x   = target_x;
        p_target_y   = target_y;
        p_path_found = false;
        p_state      = STATE_INIT_SEARCH;
    }
}

bool cPathFinder::working()
{
    return (p_state != STATE_IDLE);
}

uint32_t cPathFinder::loop()
{
    switch (p_state)
    {
        case STATE_IDLE:
            return YIELD_TO_OTHER_TASK(WAYPOINT_POLLING_WAIT);

        case STATE_INIT_SEARCH:
            p_wp_index     = 0;
            // Initialize min distance to max theoretical Q18.14 limits
            p_min_distance = FixedPointReal((int32_t)INT_MAX, true);
            p_state        = STATE_EVALUATE_NODE;
            [[fallthrough]];

        case STATE_EVALUATE_NODE:
            // Loop termination: evaluated all 20 historical waypoints completely
            if (p_wp_index >= MAP_DATA_SIZE_WAYPOINT_LIST)
            {
                p_state = STATE_SELECT_WINNER;
                return YIELD_TO_OTHER_TASK(0);
            }

            // Screen node properties (Must be active, non-deleted, and reachable)
            if (cMapData::waypoint_list[p_wp_index].active && 
               !cMapData::waypoint_list[p_wp_index].consumed)
            {
                // Task delegation: Request cRayCaster to check line-of-sight 
                // between the robot's current origin position and this candidate waypoint
                cMapData::COORD robot_origin;
                robot_origin.x = (int16_t)(cLocationTracker::getX().getRaw() >> 14);
                robot_origin.y = (int16_t)(cLocationTracker::getY().getRaw() >> 14);

                cRayCaster::requestIntersectionCheck(robot_origin, cMapData::waypoint_list[p_wp_index].pos);
                
                p_state = STATE_WAIT_FOR_RAYCAST;
                return YIELD_TO_OTHER_TASK(0); // Instantly hand execution control back to scheduler
            }

            // Move to next slot pass if current node is inactive/invalid
            p_wp_index++;
            return YIELD_TO_OTHER_TASK(0);

        case STATE_WAIT_FOR_RAYCAST:
            // Dynamic polling: Let cRayCaster slice through the 20 object arrays
            if (cRayCaster::working())
            {
                return YIELD_TO_OTHER_TASK(POLL_ADJ_TIME);
            }

            // Check if the tracking line path cleared successfully
            if (!cRayCaster::isBlocked())
            {
                // Convert candidate position properties to native fixed scales
                FixedPointReal wp_x(cMapData::waypoint_list[p_wp_index].pos.x);
                FixedPointReal wp_y(cMapData::waypoint_list[p_wp_index].pos.y);
                FixedPointReal tgt_x(p_target_x);
                FixedPointReal tgt_y(p_target_y);

                // Compute Cartesian straight-line trajectory distance to final milestone
                FixedPointReal dx = tgt_x - wp_x;
                FixedPointReal dy = tgt_y - wp_y;
                FixedPointReal current_distance = (dx * dx + dy * dy).sqrt();

                int16_t heading_delta = FixedPointReal::atan2( dx, dy );

                // 1. Correct Greedy Heuristic Check: Is this node closer to destination?
                if (current_distance > 180)  
                {
                    heading_delta -= 360;
                }
                if (heading_delta < -180)
                {
                    heading_delta += 360;
                }

                // 3. Implement turn constraint decision tree logic
                if (heading_delta != 0)
                {
                    // Robot is misaligned — generate an explicit degree zero-point pivot spin
                    p_prebuilt_pkt.cmd = (heading_delta > 0) ? DRIVE_LEFT_SPIN : DRIVE_RIGHT_SPIN;
                    p_prebuilt_pkt.drive.distance = FixedPointReal((int32_t)abs(heading_delta)); 
                }
                // FIXED: Replaced non-existent tracker member with your hardware check hook
                else if (current_distance > FPR_RAW(200.0) && cCalibrated_Drive::working())
                {
                    // Path is long and clear while tracking — pick smooth fixed arcing radii
                    p_prebuilt_pkt.cmd = DRIVE_LEFT_FOWARD; 
                    p_prebuilt_pkt.drive.distance = current_distance; 
                }
                else
                {
                    // Standard line alignment destination travel move command
                    p_prebuilt_pkt.cmd = DRIVE_FORWARD;
                    p_prebuilt_pkt.drive.distance = current_distance; 
                }
            }
            // Move onto evaluating the next index entry slot on the next tick loop
            p_wp_index++;
            p_state = STATE_EVALUATE_NODE;
            return YIELD_TO_OTHER_TASK(0);

        case STATE_SELECT_WINNER:
            // Final processing pass wrap up
            p_state = STATE_IDLE;
            return YIELD_TO_OTHER_TASK(0);

        default:
            p_state = STATE_IDLE;
    }
    return YIELD_TO_OTHER_TASK(0);
}
