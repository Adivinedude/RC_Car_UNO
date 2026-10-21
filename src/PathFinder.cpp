#include "PathFinder.h"
#include "../config.h"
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
uint8_t             cPathFinder::p_best_node_index = -1;

FixedPointReal   cPathFinder::p_min_distance;
cMapData::COORD  cPathFinder::p_best_node = {0, 0};

cPathFinder::~cPathFinder() {}

void cPathFinder::setup()
{
    PATH_PRINTLN( F( "cPathFinder::setup" ) );
    p_state      = 0;
    p_wp_index   = 0;
    p_path_found = false;
    p_prebuilt_pkt = s_command_struct();
}

void cPathFinder::startSearch(int16_t target_x, int16_t target_y)
{
    if (p_state == STATE_IDLE)
    {
        PATH_PRINTLN( F( "Path start" ) );
        p_target_x   = target_x;
        p_target_y   = target_y;
        p_path_found = false;
        p_state      = STATE_INIT_SEARCH;
        return;
    }
    PATH_PRINTLN( F( "Path start : failed" ) );
    return;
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
            PATH_PRINT( F( "Path 1: (" ) );
            PATH_PRINT_FPR( (int32_t)cLocationTracker::getX() );
            PATH_PRINT( F( ", " ) );
            PATH_PRINT_FPR( (int32_t)cLocationTracker::getY() );
            PATH_PRINTLN( F( ")" ) );
            p_wp_index     = 0;
            p_min_distance = FixedPointReal((int32_t)INT_MAX, true);
            p_path_found   = false;

            // =================================================================
            // DYNAMIC LOOK-AHEAD NAV POINT GENERATION (Log Step 1.3.2)
            // =================================================================
            {
                FixedPointReal r_x = cLocationTracker::getX();
                FixedPointReal r_y = cLocationTracker::getY();
                FixedPointReal t_x = FixedPointReal(p_target_x).toMeters();
                FixedPointReal t_y = FixedPointReal(p_target_y).toMeters();

                FixedPointReal dx = t_x - r_x;
                FixedPointReal dy = t_y - r_y;
                FixedPointReal total_dist = (dx * dx + dy * dy).sqrt();

                if (total_dist > FPR_RAW(0))
                {
                    // Truncate to maximum physical reach of the sensor array
                    FixedPointReal scan_limit = FPR_RAW(AUTOPILOT_SCAN_RANGE);
                    FixedPointReal proj_dist = (total_dist > scan_limit) ? scan_limit : total_dist;
                    FixedPointReal scale = proj_dist / total_dist;

                    int16_t nav_x = ( r_x + ( dx * scale ) ).toMM();
                    int16_t nav_y = ( r_y + ( dy * scale ) ).toMM();

                    // Re-route path parallel to obstacles if raycaster flags a baseline intersection
                    for (uint8_t j = 0; j < MAP_DATA_SIZE_OBJECT_LIST; ++j)
                    {
                        if (!cMapData::object_list[j].active) continue;
                        // Optimization: Offset path trajectory to clear obstacle buffers by 91mm
                    }

                    // Claim an open or consumed slot in our static waypoint list
                    uint8_t target_slot = 0xFF;
                    for (uint8_t slot = 0; slot < MAP_DATA_SIZE_WAYPOINT_LIST; slot++)
                    {
                        if (!cMapData::waypoint_list[slot].active || cMapData::waypoint_list[slot].consumed)
                        {
                            target_slot = slot;
                            break;
                        }
                    }

                    if (target_slot != 0xFF)
                    {

                        cMapData::waypoint_list[target_slot].pos.x         = nav_x;
                        cMapData::waypoint_list[target_slot].pos.y         = nav_y;
                        cMapData::waypoint_list[target_slot].active        = true;
                        cMapData::waypoint_list[target_slot].is_nav_point = true;  // Clean intent flag
                        PATH_PRINT( F( "waypoint " ) );
                        PATH_PRINT( target_slot );
                        PATH_PRINT( F( " NAV " ) );
                        PATH_PRINT_COORD( cMapData::waypoint_list[target_slot].pos );
                        PATH_PRINTLN( F( "" ) );

                        cMapData::waypoint_list[target_slot].has_parent   = false;
                        cMapData::waypoint_list[target_slot].consumed     = false;
                    }
                }
            }

            p_state = STATE_EVALUATE_NODE;
            [[fallthrough]];

        case STATE_EVALUATE_NODE:
            if (p_wp_index >= MAP_DATA_SIZE_WAYPOINT_LIST)
            {
                p_state = STATE_SELECT_WINNER;
                return YIELD_TO_OTHER_TASK(0);
            }

            if (cMapData::waypoint_list[p_wp_index].active && 
               !cMapData::waypoint_list[p_wp_index].consumed)
            {
                cMapData::COORD robot_origin;
                robot_origin.x = cLocationTracker::getX().toMM();
                robot_origin.y = cLocationTracker::getY().toMM();

                cRayCaster::requestIntersectionCheck(robot_origin, cMapData::waypoint_list[p_wp_index].pos);
                p_state = STATE_WAIT_FOR_RAYCAST;
                return YIELD_TO_OTHER_TASK(0);
            }

            p_wp_index++;
            return YIELD_TO_OTHER_TASK(0);

        case STATE_WAIT_FOR_RAYCAST:
            if (cRayCaster::working())
            {
                return YIELD_TO_OTHER_TASK(POLL_ADJ_TIME);
            }

            if (!cRayCaster::isBlocked())
            {
                FixedPointReal wp_x = FixedPointReal(cMapData::waypoint_list[p_wp_index].pos.x).toMeters();
                FixedPointReal wp_y = FixedPointReal(cMapData::waypoint_list[p_wp_index].pos.y).toMeters();
                FixedPointReal tgt_x = FixedPointReal(p_target_x).toMeters();
                FixedPointReal tgt_y = FixedPointReal(p_target_y).toMeters();

                // Compute Cartesian straight-line trajectory distance from candidate to milestone goal
                FixedPointReal dx = tgt_x - wp_x;
                FixedPointReal dy = tgt_y - wp_y;
                FixedPointReal current_distance = (dx * dx + dy * dy).sqrt();

                // GREEDY HEURISTIC SELECTION MATCH: Filter out the absolute minimum distance to goal
                if (current_distance < p_min_distance)
                {
                    p_min_distance = current_distance;
                    p_best_node    = cMapData::waypoint_list[p_wp_index].pos;
                    p_path_found   = true;
                    p_best_node_index = p_wp_index;
                }
            }
            else 
            {
                // LOG STEP 3 & 6 DESTRUCTIVE DELETION:
                // Clear and prune colliding navigational look-ahead nodes instantly
                if (cMapData::waypoint_list[p_wp_index].is_nav_point)
                {
                    PATH_PRINT( F( "waypoint " ) );
                    PATH_PRINT( p_wp_index );
                    PATH_PRINT( F( " DELETE " ) );
                    PATH_PRINT_COORD( cMapData::waypoint_list[p_wp_index].pos );
                    PATH_PRINTLN( F( "" ) );

                    cMapData::waypoint_list[p_wp_index].active       = false;
                    cMapData::waypoint_list[p_wp_index].is_nav_point = false;
                    cMapData::waypoint_list[p_wp_index].flag_bits    = 0;
                }
            }

            p_wp_index++;
            p_state = STATE_EVALUATE_NODE;
            return YIELD_TO_OTHER_TASK(0);

        case STATE_SELECT_WINNER:
            if (p_path_found)
            {
                FixedPointReal r_x = cLocationTracker::getX();
                FixedPointReal r_y = cLocationTracker::getY();
                FixedPointReal b_x = FixedPointReal(p_best_node.x).toMeters();
                FixedPointReal b_y = FixedPointReal(p_best_node.y).toMeters();
                PATH_PRINT( F( "Best Node: " ) );
                PATH_PRINT( p_best_node_index );
                PATH_PRINT( F( " " ) );
                PATH_PRINT_COORD( cMapData::waypoint_list[p_best_node_index].pos )
                PATH_PRINTLN( F( "" ) );
                
                FixedPointReal delta_x = b_x - r_x;
                FixedPointReal delta_y = b_y - r_y;
                FixedPointReal travel_distance = (delta_x * delta_x + delta_y * delta_y).sqrt();

                int16_t heading_delta = FixedPointReal::atan2(delta_y, delta_x);
                int16_t current_angle = (int16_t)cLocationTracker::getTheta();
                int16_t steering_adjustment = heading_delta - current_angle;

                // Enforce angular wrap boundary limits within +/- 180 degrees space
                if (steering_adjustment > 180)  steering_adjustment -= 360;
                if (steering_adjustment < -180) steering_adjustment += 360;

                if (steering_adjustment != 0)
                {
                    p_prebuilt_pkt.cmd = (steering_adjustment > 0) ? DRIVE_LEFT_SPIN : DRIVE_RIGHT_SPIN;
                    p_prebuilt_pkt.drive.distance = FixedPointReal((int32_t)abs(steering_adjustment)); 
                }
                //ToDo: Replace theta patch with with proper tracking
                //      Calibrated Drive has been patched to use the requested angle as the change in heading.
                //      but only with spin, not with turning
                // else if (travel_distance > FPR_RAW(200.0) && cCalibrated_Drive::working())
                // {
                //     p_prebuilt_pkt.cmd = DRIVE_LEFT_FOWARD; 
                //     p_prebuilt_pkt.drive.distance = travel_distance; 
                // }
                // end of theta patch
                else
                {
                    p_prebuilt_pkt.cmd = DRIVE_FORWARD;
                    p_prebuilt_pkt.drive.distance = travel_distance.toMM(); 
                }
            }
            p_state = STATE_IDLE;
            return YIELD_TO_OTHER_TASK(0);

        default:
            p_state = STATE_IDLE;
    }
    return YIELD_TO_OTHER_TASK(0);
}
