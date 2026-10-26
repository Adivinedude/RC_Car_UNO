#include "PathFinder.h"
#include "../config.h"
#include "LocationTracker.h"
#include "RayCaster.h"
#include "Calibrated_Drive.h"
#include "WaypointGenerator.h"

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
    PATH_PRINTLN( F( "{cPathFinder::setup}" ) );
    p_state      = 0;
    p_wp_index   = 0;
    p_path_found = false;
    p_prebuilt_pkt = s_command_struct();
}

void cPathFinder::startSearch(int16_t target_x, int16_t target_y)
{
    if (p_state == STATE_IDLE)
    {
        PATH_PRINT( F( "{Path start " ) );
        PATH_PRINT_FPR( FixedPointReal(target_x).toMeters() );
        PATH_PRINT( F( ", " ) );
        PATH_PRINT_FPR( FixedPointReal(target_y).toMeters() );
        PATH_PRINTLN( F( "}" ) );
        p_target_x   = target_x;
        p_target_y   = target_y;
        p_path_found = false;
        p_state      = STATE_INIT_SEARCH;
        p_prebuilt_pkt.cmd = 0;
        p_prebuilt_pkt.raw_payload[0] = 0;
        p_prebuilt_pkt.raw_payload[1] = 0;
        return;
    }
    PATH_PRINTLN( F( "{Path start : failed}" ) );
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
            PATH_PRINT( F( "{PATH 1: ( current location " ) );
            PATH_PRINT_FPR( cLocationTracker::getX() );
            PATH_PRINT( F( ", " ) );
            PATH_PRINT_FPR( cLocationTracker::getY() );
            PATH_PRINT( F( " heading " ) );
            PATH_PRINT( cLocationTracker::getTheta() );
            PATH_PRINTLN( F( ")}" ) );
            
            p_wp_index     = 0;
            p_min_distance = FPR_RAW(130000);
            p_path_found   = false;

            p_state = STATE_EVALUATE_NODE;
            [[fallthrough]];

        case STATE_EVALUATE_NODE:
            // If we have scanned all normal waypoints from the list
            if (p_wp_index >= MAP_DATA_SIZE_WAYPOINT_LIST)
            {
                PATH_PRINT( F( "{PATH 2:" ) );
                // If standard list processing failed to find an opening, hand off to global fallback
                if (!p_path_found)
                {
                    PATH_PRINTLN( F( "Failed}" ) );
                    p_state = STATE_EVALUATE_GLOBAL_FALLBACK;
                }
                else
                {
                    PATH_PRINTLN( F( "Success}" ) );
                    p_state = STATE_SELECT_WINNER;
                }
                return YIELD_TO_OTHER_TASK(0);
            }

            if (cMapData::waypoint_list[p_wp_index].active && 
               !cMapData::waypoint_list[p_wp_index].consumed)
            {
                cMapData::COORD robot_origin;
                robot_origin.x = cLocationTracker::getX().toMM();
                robot_origin.y = cLocationTracker::getY().toMM();
                PATH_PRINT( F( "{PATH 2: ric " ) );
                PATH_PRINT( p_wp_index );
                PATH_PRINTLN( F( "}" ) );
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
            PATH_PRINT( F( "{PATH 3: results " ) );
            // Waypoint raycast returned clear: calculate greedy metric
            if (!cRayCaster::isBlocked())
            {
                PATH_PRINTLN( F( "pass}" ) );
                FixedPointReal wp_x = FixedPointReal(cMapData::waypoint_list[p_wp_index].pos.x).toMeters();
                FixedPointReal wp_y = FixedPointReal(cMapData::waypoint_list[p_wp_index].pos.y).toMeters();
                FixedPointReal tgt_x = FixedPointReal(p_target_x).toMeters();
                FixedPointReal tgt_y = FixedPointReal(p_target_y).toMeters();
                PATH_PRINT( F( "{wp_x: ") );
                PATH_PRINT_FPR( wp_x );
                PATH_PRINT( F( " wp_y: " ) );
                PATH_PRINT_FPR( wp_y );
                PATH_PRINT( F( "} " ) );
                PATH_PRINT( F( "{tgt_x: ") );
                PATH_PRINT_FPR( tgt_x );
                PATH_PRINT( F( " tgt_y: " ) );
                PATH_PRINT_FPR( tgt_y );
                PATH_PRINT( F( "} " ) );
                
               
                FixedPointReal dx = tgt_x - wp_x;
                FixedPointReal dy = tgt_y - wp_y;
                PATH_PRINT( F( "{dx: ") );
                PATH_PRINT_FPR( dx );
                PATH_PRINT( F( " dy: " ) );
                PATH_PRINT_FPR( dy );
                PATH_PRINT( F( "} " ) );

                FixedPointReal current_distance = (dx * dx + dy * dy).sqrt();
                PATH_PRINT( F( "{current_distance: ") );
                PATH_PRINT_FPR( current_distance );
                PATH_PRINTLN( F( "} " ) );

                if (current_distance < p_min_distance)
                {
                    PATH_PRINTLN( F( "{best_node updated}" ) );   
                    p_min_distance = current_distance;
                    p_best_node    = cMapData::waypoint_list[p_wp_index].pos;
                    p_path_found   = true;
                    p_best_node_index = p_wp_index;
                }
            }
            else 
            {
                PATH_PRINTLN( F( "blocked}" ) );
                // Prune colliding dynamic nav nodes instantly
                if (cMapData::waypoint_list[p_wp_index].is_nav_point)
                {
                    PATH_PRINT( F( "{waypoint " ) );
                    PATH_PRINT( p_wp_index );
                    PATH_PRINT( F( " DELETE " ) );
                    PATH_PRINT_COORD( cMapData::waypoint_list[p_wp_index].pos );
                    PATH_PRINTLN( F( "}" ) );

                    cMapData::waypoint_list[p_wp_index].active       = false;
                    cMapData::waypoint_list[p_wp_index].is_nav_point = false;
                    cMapData::waypoint_list[p_wp_index].flag_bits    = 0;
                }
            }

            p_wp_index++;
            p_state = STATE_EVALUATE_NODE;
            return YIELD_TO_OTHER_TASK(0);

        case STATE_EVALUATE_GLOBAL_FALLBACK:
            if (cRayCaster::working())
            {
                return YIELD_TO_OTHER_TASK(POLL_ADJ_TIME);
            }
            PATH_PRINT( F( "{PATH 4 (" ) );

            // Check if a raw direct trajectory line to the target is unblocked
            {
                cMapData::COORD robot_origin;
                robot_origin.x = cLocationTracker::getX().toMM();
                robot_origin.y = cLocationTracker::getY().toMM();

                cMapData::COORD final_goal;
                final_goal.x = p_target_x;
                final_goal.y = p_target_y;

                PATH_PRINT_COORD( robot_origin );
                PATH_PRINT( F( ") (" ) );
                PATH_PRINT_COORD( final_goal );
                PATH_PRINTLN( F( ")}" ) );

                cRayCaster::requestIntersectionCheck(robot_origin, final_goal);
            }
            
            // Shift to waiting block, but use state machine redirection instead of inline falls
            p_state = STATE_SELECT_WINNER; 
            return YIELD_TO_OTHER_TASK(POLL_ADJ_TIME);

        case STATE_SELECT_WINNER:
            if (cRayCaster::working())
            {
                return YIELD_TO_OTHER_TASK(POLL_ADJ_TIME);
            }
            PATH_PRINT( F( "{PATH 5: " ) );
            // Check if our fallback execution state populated a direct path solution
            if (!p_path_found && !cRayCaster::isBlocked())
            {
                PATH_PRINT( F( "No path, Target Set " ) );
                p_best_node.x     = p_target_x;
                p_best_node.y     = p_target_y;
                p_path_found      = true;
                p_best_node_index = 99; // Explicit out of bounds tracker index for final global destination
            }

            if (p_path_found)
            {
                FixedPointReal r_x = cLocationTracker::getX();
                FixedPointReal r_y = cLocationTracker::getY();
                FixedPointReal b_x = FixedPointReal(p_best_node.x).toMeters();
                FixedPointReal b_y = FixedPointReal(p_best_node.y).toMeters();
                
                PATH_PRINT( F( "Best Node: " ) );
                PATH_PRINT( p_best_node_index );
                PATH_PRINT( F( " " ) );
                PATH_PRINT_COORD( p_best_node );
                
                FixedPointReal delta_x = b_x - r_x;
                FixedPointReal delta_y = b_y - r_y;
                FixedPointReal travel_distance = (delta_x * delta_x + delta_y * delta_y).sqrt();

                int16_t heading_delta = FixedPointReal::atan2(delta_y, delta_x);
                int16_t current_angle = (int16_t)cLocationTracker::getTheta();
                int16_t steering_adjustment = heading_delta - current_angle;

                if (steering_adjustment > 180)  steering_adjustment -= 360;
                if (steering_adjustment < -180) steering_adjustment += 360;

                if (abs(steering_adjustment) > 5)
                {
                    PATH_PRINT( F( " spin" ) );
                    p_prebuilt_pkt.cmd = (steering_adjustment > 0) ? DRIVE_LEFT_SPIN : DRIVE_RIGHT_SPIN;
                    p_prebuilt_pkt.drive.distance = FixedPointReal((int32_t)abs(steering_adjustment)); 
                }
                else
                {
                    PATH_PRINT( F( " drive" ) );
                    p_prebuilt_pkt.cmd = DRIVE_FORWARD;
                    p_prebuilt_pkt.drive.distance = travel_distance; 
                }
            }
            else
            {
                PATH_PRINT( F( "  Failed" ) );
            }
            PATH_PRINTLN( F( "}" ) );
            p_state = STATE_IDLE;
            return YIELD_TO_OTHER_TASK(0);

        default:
            p_state = STATE_IDLE;
    }
    return YIELD_TO_OTHER_TASK(0);
}
