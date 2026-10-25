#include "WaypointGenerator.h"
#include "../config.h"
#include "RANSAC.h"
#include "LocationTracker.h"
#include "RayCaster.h"

// Static member definitions
uint8_t cWaypointGenerator::p_state         = 0;
uint8_t cWaypointGenerator::p_object_index  = 0;
uint8_t cWaypointGenerator::p_write_index   = 0;

cWaypointGenerator::~cWaypointGenerator() {}

void cWaypointGenerator::setup()
{
    PATH_PRINTLN( F( "{cWaypointGen::setup}" ) );
    p_state         = 0;
    p_object_index  = 0;
    p_write_index   = 0;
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
        case 0: // idle
            return YIELD_TO_OTHER_TASK(WAYPOINT_POLLING_WAIT);
        
        case 1: // Start a fresh pass over the object list
            p_object_index = 0;
            p_state++;
            [[fallthrough]];
        
        case 2: // process objects one at a time, yielding between each
            // PATH_PRINTLN( "{waypoint 2}" );
            // PATH_PRINT( F( "index: " ) );
            // PATH_PRINT( p_object_index );
            // PATH_PRINT( F( " a:" ) );
            // PATH_PRINT( (uint8_t)cMapData::object_list[p_object_index].active );
            // PATH_PRINT( F( " wp:" ) );
            // PATH_PRINT( (uint8_t)cMapData::object_list[p_object_index].waypoint );
            // PATH_PRINTLN( F( "}") );

            if (p_object_index >= MAP_DATA_SIZE_OBJECT_LIST)
            {
                PATH_PRINTLN( F( "{waypoint loop complete}" ) );
                p_state = 0; // pass complete, return to idle
                return YIELD_TO_OTHER_TASK(0);
            }

            if (cMapData::object_list[p_object_index].active &&
                !cMapData::object_list[p_object_index].waypoint)
            {
                cMapData::COORD begin = cMapData::object_list[p_object_index].begin;
                cMapData::COORD end   = cMapData::object_list[p_object_index].end;

                int16_t dx = end.x - begin.x;
                int16_t dy = end.y - begin.y;

                // Compute segment length using fixed-point math to normalize vectors
                FixedPointReal dx_fpr = FixedPointReal(dx).toMeters();
                FixedPointReal dy_fpr = FixedPointReal(dy).toMeters();
                FixedPointReal length = (dx_fpr * dx_fpr + dy_fpr * dy_fpr).sqrt();

                if (length > FPR_RAW(0))
                {
                    FixedPointReal safe_dist = FPR_RAW(WAYPOINT_SAFE_DISTANCE + 0.005);
                    FixedPointReal scale     = safe_dist / length;

                    // 1. Calculate standard collinear offsets (0 and 180 degrees)
                    int16_t ext_x = (dx_fpr * scale).toMM();
                    int16_t ext_y = (dy_fpr * scale).toMM();

                    // 2. Calculate perpendicular normal offsets (90 degrees left and right)
                    int16_t perp_x = ((FixedPointReal(0) - dy_fpr) * scale).toMM();
                    int16_t perp_y = (dx_fpr * scale).toMM();

                    // --- GENERATING THE 6-WAYPOINT STATIC FAN ---

                    // [ENDPOINT A: BEGIN VERTEX TIP]
                    // 180° Inline backwards extension
                    p_write_index = addWaypoint(begin.x - ext_x, begin.y - ext_y, p_object_index, p_write_index);
                    // 90° Perpendicular Left
                    p_write_index = addWaypoint(begin.x + perp_x, begin.y + perp_y, p_object_index, p_write_index);
                    // 90° Perpendicular Right
                    p_write_index = addWaypoint(begin.x - perp_x, begin.y - perp_y, p_object_index, p_write_index);

                    // [ENDPOINT B: END VERTEX TIP]
                    // 0° Inline forwards extension
                    p_write_index = addWaypoint(end.x + ext_x, end.y + ext_y, p_object_index, p_write_index);
                    // 90° Perpendicular Left
                    p_write_index = addWaypoint(end.x + perp_x, end.y + perp_y, p_object_index, p_write_index);
                    // 90° Perpendicular Right
                    p_write_index = addWaypoint(end.x - perp_x, end.y - perp_y, p_object_index, p_write_index);
                }

                // Mark this object as processed so we don't duplicate waypoints
                cMapData::object_list[p_object_index].waypoint = true;
            }

            p_object_index++;
            return YIELD_TO_OTHER_TASK(0);

        default:
            p_state = 0;
    }
    return YIELD_TO_OTHER_TASK(0);
}

uint8_t cWaypointGenerator::addWaypoint(int16_t x, int16_t y, OBJECT_LIST_ITERATOR_TYPE parent, uint8_t index)
{
    for (uint8_t i = 0; i < MAP_DATA_SIZE_WAYPOINT_LIST; i++)
    {
        uint8_t slot = (index + i) % MAP_DATA_SIZE_WAYPOINT_LIST;

        if (!cMapData::waypoint_list[slot].active)
        {
            // Empty slot — use it
            cMapData::waypoint_list[slot].pos.x         = x;
            cMapData::waypoint_list[slot].pos.y         = y;
            cMapData::waypoint_list[slot].parent_object = parent;
            cMapData::waypoint_list[slot].has_parent    = true;
            cMapData::waypoint_list[slot].active        = true;
            cMapData::waypoint_list[slot].consumed      = false;

            PATH_PRINT( F( "{WP: " ) );
            PATH_PRINT( slot );
            PATH_PRINT( F( " NEW " ) );
            PATH_PRINT_COORD( cMapData::waypoint_list[slot].pos );
            PATH_PRINTLN( F( "}" ) );

            return (slot + 1) % MAP_DATA_SIZE_WAYPOINT_LIST;
        }

        if (cMapData::waypoint_list[slot].consumed)
        {
            // FIFO eviction: reuse the oldest consumed slot
            cMapData::waypoint_list[slot].pos.x         = x;
            cMapData::waypoint_list[slot].pos.y         = y;
            cMapData::waypoint_list[slot].parent_object = parent;
            cMapData::waypoint_list[slot].has_parent    = true;
            cMapData::waypoint_list[slot].active        = true;
            cMapData::waypoint_list[slot].consumed      = false;
            PATH_PRINT( F( "{WP: " ) );
            PATH_PRINT( slot );
            PATH_PRINT( F( " USED " ) );
            PATH_PRINT_COORD( cMapData::waypoint_list[slot].pos );
            PATH_PRINTLN( F( "}" ) );

            return (slot + 1) % MAP_DATA_SIZE_WAYPOINT_LIST;
        }
    }

    // List full and no consumed slots available — keep index unchanged
    return index;
}

bool cWaypointGenerator::working()
{
    return (p_state != 0);
}
