#include "WaypointGenerator.h"

// Static member definitions
uint8_t cWaypointGenerator::p_state         = 0;
uint8_t cWaypointGenerator::p_object_index  = 0;
uint8_t cWaypointGenerator::p_write_index   = 0;

cWaypointGenerator::~cWaypointGenerator() {}

void cWaypointGenerator::setup()
{
    p_state         = 0;
    p_object_index  = 0;
    p_write_index   = 0;
}

void cWaypointGenerator::startProcessing()
{
    if( p_state == 0 )
    {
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
            if (p_object_index >= MAP_DATA_SIZE_OBJECT_LIST)
            {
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

                // Compute segment length using fixed-point math
                FixedPointReal dx_fpr(dx);
                FixedPointReal dy_fpr(dy);
                FixedPointReal length = (dx_fpr * dx_fpr + dy_fpr * dy_fpr).sqrt();

                if (length > FPR_RAW(0))
                {
                    FixedPointReal safe_dist = FPR_RAW(WAYPOINT_SAFE_DISTANCE);
                    FixedPointReal scale     = safe_dist / length;

                    int16_t ext_x = (int16_t)(dx_fpr * scale);
                    int16_t ext_y = (int16_t)(dy_fpr * scale);

                    // WP1: extend backwards from begin (away from end)
                    p_write_index = addWaypoint(begin.x - ext_x, begin.y - ext_y, p_write_index);
                    // WP2: extend forwards from end (away from begin)
                    p_write_index = addWaypoint(end.x + ext_x,   end.y + ext_y,   p_write_index);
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

uint8_t cWaypointGenerator::addWaypoint(int16_t x, int16_t y, uint8_t index)
{
    for (uint8_t i = 0; i < MAP_DATA_SIZE_WAYPOINT_LIST; i++)
    {
        uint8_t slot = (index + i) % MAP_DATA_SIZE_WAYPOINT_LIST;

        if (!cMapData::waypoint_list[slot].active)
        {
            // Empty slot — use it
            cMapData::waypoint_list[slot].pos.x = x;
            cMapData::waypoint_list[slot].pos.y = y;
            cMapData::waypoint_list[slot].active    = true;
            return (slot + 1) % MAP_DATA_SIZE_WAYPOINT_LIST;
        }

        if (cMapData::waypoint_list[slot].consumed)
        {
            // FIFO eviction: reuse the oldest consumed slot
            cMapData::waypoint_list[slot].pos.x = x;
            cMapData::waypoint_list[slot].pos.y = y;
            cMapData::waypoint_list[slot].active    = true;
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
