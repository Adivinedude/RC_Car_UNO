#include "RANSAC.h"

// -----------------------------------------------------------------------------
// Static Member Definitions
// -----------------------------------------------------------------------------
int32_t cRansac::p_sq_thresh = 0;
uint8_t cRansac::p_state = 0; 
POINT_LIST_ITERATOR_TYPE cRansac::p_i = 0;
OBJECT_LIST_ITERATOR_TYPE cRansac::p_j = 0; 
POINT_LIST_ITERATOR_TYPE cRansac::p_k = 0;

OBJECT_LIST_ITERATOR_TYPE cRansac::p_best_obj_idx = 0;
int32_t cRansac::p_min_obj_dSq = 0x7FFFFFFF;
bool cRansac::p_best_extA = false;
bool cRansac::p_best_extB = false;

POINT_LIST_ITERATOR_TYPE cRansac::p_best_p1_idx = 0;
POINT_LIST_ITERATOR_TYPE cRansac::p_best_p2_idx = 0;
uint16_t cRansac::p_max_inliers = 0;

// -----------------------------------------------------------------------------
// Public Static Implementation
// -----------------------------------------------------------------------------

void cRansac::Setup(int16_t distance_threshold) {
    RANSAC_PRINT( F( "RANSAC Setup: " ) );
    RANSAC_PRINTLN( distance_threshold );

    p_sq_thresh =(int32_t)(distance_threshold) * distance_threshold;
    p_state = 0; 
    p_i = 0;
    p_j = 0;
    p_k = 0;
    p_best_obj_idx = 0;
    p_min_obj_dSq = 0x7FFFFFFF;
    p_best_extA = false;
    p_best_extB = false;
    p_best_p1_idx = 0;
    p_best_p2_idx = 0;
    p_max_inliers = 0;
}

bool cRansac::startProcessing() {
    if( p_state != 0)
    {
        return false; 
    }
    p_state = 1; 
    return true;
}

uint32_t cRansac::loop() 
{
    switch (p_state) 
    {
        case 0: // IDLE
            return YIELD_TO_OTHER_TASK(RANSAC_POLLING_WAIT);

        case 1: // START process
        {
            RANSAC_PRINTLN( F( "RANSAC 1") );
            p_max_inliers = 0;
            
            for( POINT_LIST_ITERATOR_TYPE i = 0; i < MAP_DATA_SIZE_POINT_LIST; ++i) 
            {
                MapData::point_list[i].consumed = 0;
            }

            p_i = 0;
            p_j = 0;
            p_min_obj_dSq = 0x7FFFFFFF; // Initialize tracking for the first point
            p_state++;
            [[fallthrough]];
        }

        case 2: // ITERATIVE PRE-PROCESSING SCAN (Processes exactly ONE point against ONE object per call)
        {
            // Advance past inactive points cleanly
            while (p_i < MAP_DATA_SIZE_POINT_LIST && !MapData::point_list[p_i].active) 
            {
                p_i++;
                p_j = 0; 
                p_min_obj_dSq = 0x7FFFFFFF; // Reset for next point
            }

            // If all points have been fully evaluated against all objects, transition out
            if( p_i >= MAP_DATA_SIZE_POINT_LIST) 
            {
                RANSAC_PRINTLN( F( "RANSAC 2: done") );
                p_i = 0;
                p_k = 1;
                p_state = 3; // Transition directly to the core RANSAC loop stage
                return 0;
            }

            // Evaluate the specific point-object pair if the object is active
            if( MapData::object_list[p_j].active) 
            {
                bool extA, extB;
                int32_t dSq = pointToSegmentDistSq( MapData::point_list[p_i].pos, 
                                                    MapData::object_list[p_j].begin, 
                                                    MapData::object_list[p_j].end, 
                                                    extA, 
                                                    extB);
                
                // Track the absolute closest object within the global threshold bounds
                if( dSq <= p_sq_thresh && dSq < p_min_obj_dSq) 
                {
                    p_min_obj_dSq = dSq;
                    p_best_obj_idx = p_j;
                    p_best_extA = extA;
                    p_best_extB = extB;
                }
            }

            // Increment the object index to step through the rest of the list
            p_j++;
            if( p_j >= MAP_DATA_SIZE_OBJECT_LIST) 
            {
                // We reached the end of the object list: apply changes from the true closest match
                if( p_min_obj_dSq <= p_sq_thresh) 
                {
                    MapData::point_list[p_i].consumed = 1;
                    if( p_best_extA) 
                    {
                        MapData::object_list[p_best_obj_idx].begin = MapData::point_list[p_i].pos;
                    } 
                    else if( p_best_extB) 
                    { 
                        MapData::object_list[p_best_obj_idx].end = MapData::point_list[p_i].pos;
                    }
                }

                p_j = 0;                    // Reset object sub-index
                p_min_obj_dSq = 0x7FFFFFFF; // Reset tracking for the next point
                p_i++;                      // Move to the next point
            }

            return 0; // Yield control immediately to the scheduler
        }

        case 3: // RUNNING (RANSAC Core Iterations)
        {
            while (p_i < MAP_DATA_SIZE_POINT_LIST)
            {
                if( MapData::point_list[p_i].active && !MapData::point_list[p_i].consumed) 
                {
                    break;
                }
                p_i++;
                p_k = p_i + 1;
            }

            if( p_i >= MAP_DATA_SIZE_POINT_LIST || p_k >= MAP_DATA_SIZE_POINT_LIST) 
            {
                RANSAC_PRINTLN( F( "RANSAC 3: done") );
                p_state = 4; // Shift to the final stage evaluation block
                return 0;
            }

            if( MapData::point_list[p_k].active && !MapData::point_list[p_k].consumed) 
            {
                uint16_t current_inliers = 0;

                for( POINT_LIST_ITERATOR_TYPE m = 0; m < MAP_DATA_SIZE_POINT_LIST; ++m) 
                {
                    if( !MapData::point_list[m].active || MapData::point_list[m].consumed) 
                    {
                        continue;
                    }

                    bool extA, extB;
                    int32_t dSq = pointToSegmentDistSq( MapData::point_list[m].pos, 
                                                        MapData::point_list[p_i].pos, 
                                                        MapData::point_list[p_k].pos, 
                                                        extA, 
                                                        extB);
                    if( dSq <= p_sq_thresh) 
                    {
                        current_inliers++;
                    }
                }

                if( current_inliers > p_max_inliers) 
                {
                    p_max_inliers = current_inliers;
                    p_best_p1_idx = p_i;
                    p_best_p2_idx = p_k;
                }
            }

            p_k++;
            if( p_k >= MAP_DATA_SIZE_POINT_LIST) 
            {
                p_i++;
                p_k = p_i + 1;
            }
            break;
        }

        case 4: // FINISHING (Hypothesis evaluation and segment generation)
        {
            RANSAC_PRINTLN( F( "RANSAC 4") );

            if( p_max_inliers >= 2) 
            {
                MapData::LINE_SEGMENT new_seg;
                new_seg.begin = MapData::point_list[p_best_p1_idx].pos;
                new_seg.end = MapData::point_list[p_best_p2_idx].pos;
                new_seg.active = 1;
                new_seg.explored = 0;
                new_seg.consumed = 0;

                bool merged = false;

                for( OBJECT_LIST_ITERATOR_TYPE j = 0; j < MAP_DATA_SIZE_OBJECT_LIST; ++j) 
                {
                    MapData::LINE_SEGMENT& obj = MapData::object_list[j];
                    if( !obj.active) continue;

                    bool dummyA, dummyB;
                    int32_t d_begin = pointToSegmentDistSq(new_seg.begin, obj.begin, obj.end, dummyA, dummyB);
                    int32_t d_end   = pointToSegmentDistSq(new_seg.end, obj.begin, obj.end, dummyA, dummyB);

                    if( (d_begin <= p_sq_thresh || d_end <= p_sq_thresh) && isCollinear(obj, new_seg)) 
                    {
                        RANSAC_PRINT( F( "merged: ") );
                        RANSAC_PRINT( new_seg.begin.x );
                        RANSAC_PRINT( F( " : " ) );
                        RANSAC_PRINTLN( new_seg.begin.y );

                        obj = findMaxSpan(obj, new_seg);
                        merged = true;
                        break;
                    }
                }

                if( !merged) 
                {
                    for( OBJECT_LIST_ITERATOR_TYPE j = 0; j < MAP_DATA_SIZE_OBJECT_LIST; ++j) 
                    {
                        if( !MapData::object_list[j].active) {
                            RANSAC_PRINT( F( "new segment: ( " ) );
                            RANSAC_PRINT( new_seg.begin.x );
                            RANSAC_PRINT( F( ", " ) );
                            RANSAC_PRINT( new_seg.begin.y );
                            RANSAC_PRINT( F( " ),( " ) );
                            RANSAC_PRINT( new_seg.end.x );
                            RANSAC_PRINT( F( ", " ) );
                            RANSAC_PRINT( new_seg.end.y );
                            RANSAC_PRINTLN( F( " )" ) );

                            MapData::object_list[j] = new_seg;
                            break;
                        }
                    }
                }
            }
            p_state = 0; // Return to base IDLE state
            break;
        }
        
        default:
            p_state = 0;
            break;
    }
    return 0; 
}

// -----------------------------------------------------------------------------
// Private Static Implementations
// -----------------------------------------------------------------------------
int32_t cRansac::distSq(const MapData::COORD& p1, const MapData::COORD& p2) {
    int32_t dx =(int32_t)(p2.x) - p1.x;
    int32_t dy =(int32_t)(p2.y) - p1.y;
    return (dx * dx) + (dy * dy);
}

int32_t cRansac::pointToSegmentDistSq(const MapData::COORD& p, const MapData::COORD& a, const MapData::COORD& b, bool& extA, bool& extB) {
    extA = false; extB = false;
    int32_t ab_x =(int32_t)(b.x) - a.x;
    int32_t ab_y =(int32_t)(b.y) - a.y;
    int32_t ab_len_sq = (ab_x * ab_x) + (ab_y * ab_y);

    if( ab_len_sq == 0) return distSq(p, a);

    int32_t ap_x =(int32_t)(p.x) - a.x;
    int32_t ap_y =(int32_t)(p.y) - a.y;
    int32_t dot = (ap_x * ab_x) + (ap_y * ab_y);

    if( dot < 0) {
        extA = true;
        return distSq(p, a);
    } else if( dot > ab_len_sq) {
        extB = true;
        return distSq(p, b);
    }

    int32_t cross = (ab_x * ap_y) - (ab_y * ap_x);
    return (cross * cross) / ab_len_sq;
}

bool cRansac::isCollinear(const MapData::LINE_SEGMENT& s1, const MapData::LINE_SEGMENT& s2) {
    int32_t v1_x =(int32_t)(s1.end.x) - s1.begin.x;
    int32_t v1_y =(int32_t)(s1.end.y) - s1.begin.y;
    int32_t v2_x =(int32_t)(s2.end.x) - s2.begin.x;
    int32_t v2_y =(int32_t)(s2.end.y) - s2.begin.y;
    int32_t cross_lines = (v1_x * v2_y) - (v1_y * v2_x);

    if( cross_lines * cross_lines > p_sq_thresh) 
        return false;
    int32_t v3_x =(int32_t)(s2.begin.x) - s1.begin.x;
    int32_t v3_y =(int32_t)(s2.begin.y) - s1.begin.y;
    int32_t cross_track = (v1_x * v3_y) - (v1_y * v3_x);

    return (cross_track * cross_track) <= p_sq_thresh;
}

MapData::LINE_SEGMENT cRansac::findMaxSpan(const MapData::LINE_SEGMENT& s1, const MapData::LINE_SEGMENT& s2) {
    MapData::COORD candidates[4] = { s1.begin, s1.end, s2.begin, s2.end };
    POINT_LIST_ITERATOR_TYPE max_i = 0, max_j = 1;
    int32_t max_d_sq = -1;
    for( POINT_LIST_ITERATOR_TYPE i = 0; i < 4; ++i) 
    {
        for( POINT_LIST_ITERATOR_TYPE j = i + 1; j < 4; ++j) 
        {
            int32_t d_sq = distSq(candidates[i], candidates[j]);
            if( d_sq > max_d_sq) 
            {
                max_d_sq = d_sq;
                max_i = i;
                max_j = j;
            }
        }
    }
    MapData::LINE_SEGMENT merged = s1;
    merged.begin = candidates[max_i];
    merged.end = candidates[max_j];
    return merged;
}