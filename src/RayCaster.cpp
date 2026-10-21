#include "RayCaster.h"

// Static member definitions
uint8_t  cRayCaster::p_state        = 0;
uint8_t  cRayCaster::p_object_index = 0;
bool     cRayCaster::p_is_blocked   = false;
cMapData::COORD cRayCaster::p_ray_start = {0, 0};
cMapData::COORD cRayCaster::p_ray_end   = {0, 0};

cRayCaster::~cRayCaster() {}

void cRayCaster::setup()
{
    p_state        = 0;
    p_object_index = 0;
    p_is_blocked   = false;
}

void cRayCaster::requestIntersectionCheck(cMapData::COORD start, cMapData::COORD end)
{
    if (p_state == 0) // Only accept requests when idle
    {
        p_ray_start  = start;
        p_ray_end    = end;
        p_is_blocked = false;
        p_state      = 1; // Transition to initialization pass
    }
}

bool cRayCaster::working()
{
    return (p_state != 0);
}

uint32_t cRayCaster::loop()
{
    switch (p_state)
    {
        case 0: // Idle state
            return YIELD_TO_OTHER_TASK(WAYPOINT_POLLING_WAIT);

        case 1: // Initialize lookups
            p_object_index = 0;
            p_state++;
            [[fallthrough]];

        case 2: // Evaluate obstacle_list one element per loop pass
            if (p_object_index >= MAP_DATA_SIZE_OBJECT_LIST)
            {
                p_state = 0; // Exhausted list without any collisions, ray is clear
                return YIELD_TO_OTHER_TASK(0);
            }

            // Isolate active obstacle parameters
            if (cMapData::object_list[p_object_index].active)
            {
                cMapData::COORD obj_begin = cMapData::object_list[p_object_index].begin;
                cMapData::COORD obj_end   = cMapData::object_list[p_object_index].end;

                // Fire vector intersection math using native Q14 scaling properties
                if (testSegmentIntersection(
                        FixedPointReal(p_ray_start.x).toMeters(), FixedPointReal(p_ray_start.y).toMeters(),
                        FixedPointReal(p_ray_end.x).toMeters(),   FixedPointReal(p_ray_end.y).toMeters(),
                        FixedPointReal(obj_begin.x).toMeters(),   FixedPointReal(obj_begin.y).toMeters(),
                        FixedPointReal(obj_end.x).toMeters(),     FixedPointReal(obj_end.y).toMeters()))
                {
                    p_is_blocked = true;
                    p_state = 0; // Collision identified, break out early
                    return YIELD_TO_OTHER_TASK(0);
                }
            }

            p_object_index++;
            return YIELD_TO_OTHER_TASK(0); // Yield to other tasks

        default:
            p_state = 0;
    }
    return YIELD_TO_OTHER_TASK(0);
}

// Deterministic 2D Line Segment Intersection Algorithm via Vector Cross Products
// Ray segment: P0 to P1. Obstacle segment: P2 to P3.
bool cRayCaster::testSegmentIntersection(
    FixedPointReal p0_x, FixedPointReal p0_y, 
    FixedPointReal p1_x, FixedPointReal p1_y,
    FixedPointReal p2_x, FixedPointReal p2_y, 
    FixedPointReal p3_x, FixedPointReal p3_y)
{
    // Direction vectors
    FixedPointReal s1_x = p1_x - p0_x;
    FixedPointReal s1_y = p1_y - p0_y;
    FixedPointReal s2_x = p3_x - p2_x;
    FixedPointReal s2_y = p3_y - p2_y;

    // Cross product denominator
    FixedPointReal denom = (s1_x * s2_y) - (s2_x * s1_y);
    
    // Collinear or parallel boundary line protection
    if (denom == FPR_RAW(0)) return false; 

    FixedPointReal s_num = (s1_x * (p0_y - p2_y)) - (s1_y * (p0_x - p2_x));
    FixedPointReal t_num = (s2_x * (p0_y - p2_y)) - (s2_y * (p0_x - p2_x));

    // Calculate scalars along parameter paths using overloaded scaling division rules
    FixedPointReal s = s_num / denom;
    FixedPointReal t = t_num / denom;

    // A valid intersection occurs strictly when both scalar values reside between 0.0 and 1.0
    if (s >= FPR_RAW(0) && s <= FPR_RAW(1) && t >= FPR_RAW(0) && t <= FPR_RAW(1))
    {
        return true; // Ray crossed an active obstacle line!
    }

    return false;
}
