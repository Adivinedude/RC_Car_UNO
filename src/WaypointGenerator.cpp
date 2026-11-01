#include "WaypointGenerator.h"
#include "../config.h"
#include "RANSAC.h"
#include "LocationTracker.h"
#include "RayCaster.h"
#include "AutoPilot.h"

// Static member definitions
uint8_t cWaypointGenerator::p_state                    = 0;
uint8_t cWaypointGenerator::p_object_index             = 0;
uint8_t cWaypointGenerator::p_write_index              = 0;
uint8_t cWaypointGenerator::p_candidate_waypoint_index = 0;
cMapData::COORD cWaypointGenerator::p_current_candidate = {0, 0};

cWaypointGenerator::~cWaypointGenerator() {}

void cWaypointGenerator::setup()
{
    PATH_PRINTLN( F( "{cWaypointGen::setup}" ) );
    p_state                     = 0;
    p_object_index              = 0;
    p_write_index               = 0;
    p_candidate_waypoint_index  = 0;
    p_current_candidate         = {0, 0};
}

void cWaypointGenerator::startProcessing()
{
    if( p_state == 0 )
    {
        PATH_PRINTLN( F( "{WP start}" ) );
        p_state = 1;
    }
}
uint32_t cWaypointGenerator::loop()
{
    switch (p_state)
    {
        case STATE_IDLE: 
            return YIELD_TO_OTHER_TASK(WAYPOINT_POLLING_WAIT);
        
        case STATE_RESET: 
            p_object_index              = 0;
            p_candidate_waypoint_index  = 0;
            p_state                     = STATE_ADD_OBJECT_ENDPOINTS;
            [[fallthrough]];
        
        case STATE_ADD_OBJECT_ENDPOINTS:
            if (p_object_index >= MAP_DATA_SIZE_OBJECT_LIST)
            {
                PATH_PRINTLN( F( "{waypoint loop complete, transitioning to NAV calculation}" ) );
                p_state = STATE_ADD_NAV_POINTS; 
                return YIELD_TO_OTHER_TASK(0);
            }

            if (!cMapData::object_list[p_object_index].active ||
                 cMapData::object_list[p_object_index].waypoint)
            {
                p_object_index++;
                p_candidate_waypoint_index = 0;
                return YIELD_TO_OTHER_TASK(0);
            }

            if (p_candidate_waypoint_index >= 6)
            {
                cMapData::object_list[p_object_index].waypoint = true;
                p_object_index++;
                p_candidate_waypoint_index = 0;
                return YIELD_TO_OTHER_TASK(0);
            }

            {
                cMapData::COORD begin = cMapData::object_list[p_object_index].begin;
                cMapData::COORD end   = cMapData::object_list[p_object_index].end;
                int16_t dx = end.x - begin.x;
                int16_t dy = end.y - begin.y;

                FixedPointReal dx_fpr = FixedPointReal(dx).toMeters();
                FixedPointReal dy_fpr = FixedPointReal(dy).toMeters();
                FixedPointReal length = (dx_fpr * dx_fpr + dy_fpr * dy_fpr).sqrt();

                if (length <= FPR_RAW(0))
                {
                    cMapData::object_list[p_object_index].waypoint = true;
                    p_object_index++;
                    p_candidate_waypoint_index = 0;
                    return YIELD_TO_OTHER_TASK(0);
                }

                FixedPointReal safe_dist = FPR_RAW(WAYPOINT_SAFE_DISTANCE + 0.005);
                FixedPointReal scale     = safe_dist / length;

                int16_t ext_x  = (dx_fpr * scale).toMM();
                int16_t ext_y  = (dy_fpr * scale).toMM();
                int16_t perp_x = ((FixedPointReal(0) - dy_fpr) * scale).toMM();
                int16_t perp_y = (dx_fpr * scale).toMM();

                switch (p_candidate_waypoint_index)
                {
                    case 0: p_current_candidate.x = begin.x - ext_x; p_current_candidate.y = begin.y - ext_y; break;
                    case 1: p_current_candidate.x = begin.x + perp_x; p_current_candidate.y = begin.y + perp_y; break;
                    case 2: p_current_candidate.x = begin.x - perp_x; p_current_candidate.y = begin.y - perp_y; break;
                    case 3: p_current_candidate.x = end.x + ext_x;   p_current_candidate.y = end.y + ext_y;   break;
                    case 4: p_current_candidate.x = end.x + perp_x;   p_current_candidate.y = end.y + perp_y;   break;
                    case 5: p_current_candidate.x = end.x - perp_x;   p_current_candidate.y = end.y - perp_y;   break;
                }

                cMapData::COORD robot_origin;
                robot_origin.x = cLocationTracker::getX().toMM();
                robot_origin.y = cLocationTracker::getY().toMM();

                cRayCaster::requestIntersectionCheck(robot_origin, p_current_candidate);
                p_state = STATE_WAIT_FOR_RAYCAST;
                return YIELD_TO_OTHER_TASK(0);
            }
        case STATE_WAIT_FOR_RAYCAST:
            if (cRayCaster::working())
            {
                return YIELD_TO_OTHER_TASK(POLL_ADJ_TIME);
            }

            if (p_candidate_waypoint_index == 6) 
            {
                if (!cRayCaster::isBlocked())
                {
                    p_write_index = addWaypoint(p_current_candidate.x, p_current_candidate.y, 0, p_write_index, true);
                }
                else
                {
                    PATH_PRINTLN(F("{WP GEN: Dynamic NAV POINT BLOCKED by environment - dropped}"));
                }
                
                p_state = STATE_IDLE; 
                return YIELD_TO_OTHER_TASK(0);
            }
            else 
            {
                if (!cRayCaster::isBlocked())
                {
                    p_write_index = addWaypoint(p_current_candidate.x, p_current_candidate.y, p_object_index, p_write_index);
                }
                else
                {
                    PATH_PRINT(F("{WP GEN: Candidate "));
                    PATH_PRINT(p_candidate_waypoint_index);
                    PATH_PRINTLN(F(" BLOCKED by environment}"));
                }

                p_candidate_waypoint_index++;
                p_state = STATE_ADD_OBJECT_ENDPOINTS;
                return YIELD_TO_OTHER_TASK(0);
            }

        case STATE_ADD_NAV_POINTS:
        {
            FixedPointReal cur_x = cLocationTracker::getX();
            FixedPointReal cur_y = cLocationTracker::getY();
            FixedPointReal tgt_x = FixedPointReal(cAutoPilot::getTargetX()).toMeters();
            FixedPointReal tgt_y = FixedPointReal(cAutoPilot::getTargetY()).toMeters();
            FixedPointReal dx = tgt_x - cur_x;
            FixedPointReal dy = tgt_y - cur_y;

            if (dx != FPR_RAW(0) || dy != FPR_RAW(0))
            {
                int16_t        heading = FixedPointReal::atan2(dy, dx);
                FixedPointReal dist    = (dx * dx + dy * dy).sqrt();
                FixedPointReal reach   = FPR_RAW(WAYPOINT_NAV_LOOKAHEAD);
                if (dist < reach)
                {
                    reach = dist;
                }

                p_current_candidate.x = (cur_x + reach * FixedPointReal::cos(heading)).toMM();
                p_current_candidate.y = (cur_y + reach * FixedPointReal::sin(heading)).toMM();
                p_candidate_waypoint_index = 6;

                cMapData::COORD robot_origin;
                robot_origin.x = cur_x.toMM();
                robot_origin.y = cur_y.toMM();

                cRayCaster::requestIntersectionCheck(robot_origin, p_current_candidate);
                p_state = STATE_WAIT_FOR_RAYCAST;
                return YIELD_TO_OTHER_TASK(0);
            }

            p_state = STATE_IDLE;
            break;
        }
        default:
            p_state = STATE_IDLE;
    }
    return YIELD_TO_OTHER_TASK(0);
}

uint8_t cWaypointGenerator::addWaypoint(int16_t x, int16_t y, OBJECT_LIST_ITERATOR_TYPE parent, uint8_t index, bool nav_point)
{
    // Unconditional FIFO ring buffer write
    uint8_t slot = index;

    // Capture the old active state before initializing the clean bit slate
    bool was_active = cMapData::waypoint_list[slot].active;

    cMapData::waypoint_list[slot].pos.x         = x;
    cMapData::waypoint_list[slot].pos.y         = y;
    cMapData::waypoint_list[slot].parent_object = parent;
    cMapData::waypoint_list[slot].flag_bits     = 0;
    cMapData::waypoint_list[slot].active        = true;
    cMapData::waypoint_list[slot].consumed      = false;
    cMapData::waypoint_list[slot].has_parent    = !nav_point;
    cMapData::waypoint_list[slot].is_nav_point  = nav_point;

    // --- RESTORED ORIGINAL STRINGS ---
    PATH_PRINT( F( "{WP: " ) );
    PATH_PRINT( slot );
    if (!was_active)
    {
        PATH_PRINT( F( " NEW " ) );
    }
    else
    {
        PATH_PRINT( F( " USED " ) );
    }
    PATH_PRINT_COORD( cMapData::waypoint_list[slot].pos );
    PATH_PRINTLN( F( "}" ) );

    return (slot + 1) % MAP_DATA_SIZE_WAYPOINT_LIST;
}

bool cWaypointGenerator::working()
{
    return (p_state != 0);
}
