#include "RANSAC.h"

// -----------------------------------------------------------------------------
// Static Member Definitions
// -----------------------------------------------------------------------------
int32_t                     cRansac::p_sq_thresh    = 0;
uint8_t                     cRansac::p_state        = 0; 
POINT_LIST_ITERATOR_TYPE    cRansac::p_iter_seg_start   = 0;
OBJECT_LIST_ITERATOR_TYPE   cRansac::p_iter_object  = 0; 
POINT_LIST_ITERATOR_TYPE    cRansac::p_iter_seg_end     = 0;
POINT_LIST_ITERATOR_TYPE    cRansac::p_iter_test_point            = 0;

OBJECT_LIST_ITERATOR_TYPE   cRansac::p_best_obj_idx = 0;
int32_t                     cRansac::p_min_obj_dst  = 0x7FFFFFFF;
bool                        cRansac::p_best_extA    = false;
bool                        cRansac::p_best_extB    = false;

POINT_LIST_ITERATOR_TYPE    cRansac::p_best_p1_idx  = 0;
POINT_LIST_ITERATOR_TYPE    cRansac::p_best_p2_idx  = 0;
uint16_t                    cRansac::p_max_inliers  = 0;
uint16_t                    cRansac::p_current_inliers = 0;
uint32_t                    cRansac::p_point_dst_list[MAP_DATA_SIZE_POINT_LIST] = {};
POINT_LIST_ITERATOR_TYPE    cRansac::p_point_dst_list_size = 0;
POINT_LIST_ITERATOR_TYPE    cRansac::p_end_of_process_tracker = 0;

// -----------------------------------------------------------------------------
// Public Static Implementation
// -----------------------------------------------------------------------------

void cRansac::Setup( int16_t distance_threshold )
{
    RANSAC_PRINT( F( "{RANSAC Setup: " ) );
    RANSAC_PRINT( distance_threshold );
    RANSAC_PRINTLN( F( "}" ) );

    p_sq_thresh =( int32_t )( distance_threshold ) * distance_threshold;
    p_state = 0; 
    p_iter_seg_start = 0;
    p_iter_object = 0;
    p_iter_seg_end = 0;
    p_best_obj_idx = 0;
    p_min_obj_dst = 0x7FFFFFFF;
    p_best_extA = false;
    p_best_extB = false;
    p_best_p1_idx = 0;
    p_best_p2_idx = 0;
    p_max_inliers = 0;
}

bool cRansac::startProcessing( ) 
{
    if( p_state != 0 )
    {
        RANSAC_PRINTLN( F( "{Ransac start failed}") );
        return false; 
    }
     RANSAC_PRINTLN( F( "{Ransac start}") );
   p_state = 1;
    return true;
}

uint32_t cRansac::loop( ) 
{
    switch ( p_state ) 
    {
        case 0: // IDLE
            return YIELD_TO_OTHER_TASK( RANSAC_POLLING_WAIT );

        case 1: // prep for inital processing
            RANSAC_PRINTLN( F( "{Ransac 1}") );
            p_end_of_process_tracker = -1;
            // mark all active points as unconsumed.
            for (p_iter_test_point = 0; p_iter_test_point < MAP_DATA_SIZE_POINT_LIST; ++p_iter_test_point)
            {
                cMapData::point_list[p_iter_test_point].consumed = false;
            }
            [[fallthrough]];
        case 2:
            RANSAC_PRINTLN( F( "{Ransac 2}") );
            p_iter_object = 0;
            p_iter_test_point = 0;
            p_iter_seg_start = 0;
            p_iter_seg_end = 1;
            p_state++;
            [[fallthrough]];
        case 3: // PRE-PROCESS points. remove points that are within known objects
        {
            // 1. SKIP invalid objects
            while (p_iter_object < MAP_DATA_SIZE_OBJECT_LIST && !cMapData::object_list[p_iter_object].active)
            {
                p_iter_object++;
                p_iter_test_point = 0;
            }

            // 2. Check if the entire process is complete
            if (p_iter_object >= MAP_DATA_SIZE_OBJECT_LIST)
            {
                RANSAC_PRINTLN( F( "{Ransac 3 complete}") );
                p_state++;
                return YIELD_TO_OTHER_TASK(0);
            }

            // 3. SKIP invalid or consumed points
            while (p_iter_test_point < MAP_DATA_SIZE_POINT_LIST &&
                (!cMapData::point_list[p_iter_test_point].active || cMapData::point_list[p_iter_test_point].consumed))
            {
                p_iter_test_point++;
            }

            // 4. Check if the inner loop for the current object is complete
            if (p_iter_test_point >= MAP_DATA_SIZE_POINT_LIST)
            {
                p_iter_object++;
                p_iter_test_point = 0; // Reset inner loop pointer for the next object
            }
            else // 5. inner loop body
            {
                bool extA, extB;
                int32_t dst = pointToSegmentDistSq(
                    cMapData::point_list[p_iter_test_point].pos,
                    cMapData::object_list[p_iter_object].begin,
                    cMapData::object_list[p_iter_object].end,
                    extA, extB
                );

                // Test if the point is within the object line segment and not an endpoint.
                if (dst <= p_sq_thresh && !extA && !extB)
                {
                    if (cMapData::point_list[p_iter_test_point].pos != cMapData::object_list[p_iter_object].begin
                        && cMapData::point_list[p_iter_test_point].pos != cMapData::object_list[p_iter_object].end)
                    {
                        cMapData::point_list[p_iter_test_point].consumed = true;
                    }
                }
                p_iter_test_point++; // Move to next point to be checked.
            }
            return YIELD_TO_OTHER_TASK(0);
        }

        case 4: // PROCESS points.
                // 1) Draw a line between two points.
                // 2) Measure how many points fall on this line
                // 3) Track which line has the most points fall onto it.
                // 4) Repeat for every combination of points.
            RANSAC_PRINTLN( F( "{Ransac 4}") );
            p_iter_seg_start = 0;
            p_iter_seg_end = 1;
            p_iter_test_point = 0; 
            p_current_inliers = 0;
            p_state++;
            [[fallthrough]];
        case 5:
        {
            // 1. SKIP inactive or consumed START points
            while( p_iter_seg_start < MAP_DATA_SIZE_POINT_LIST )
            {
                if( cMapData::point_list[p_iter_seg_start].active && !cMapData::point_list[p_iter_seg_start].consumed ) 
                {
                    break;
                }
                p_iter_seg_start++;
                p_iter_seg_end = p_iter_seg_start + 1;
                p_current_inliers = 0;
            }


            // 2. Check if the entire process is complete
            if( p_iter_seg_start >= MAP_DATA_SIZE_POINT_LIST ) 
            {
                RANSAC_PRINTLN( F( "{Ransac 5 complete}") );
                p_state = 10;
                return YIELD_TO_OTHER_TASK(0);
            }

            // 3. SKIP inactive or consumed END points
            while (p_iter_seg_end < MAP_DATA_SIZE_POINT_LIST)
            {
                if (cMapData::point_list[p_iter_seg_end].active && !cMapData::point_list[p_iter_seg_end].consumed)
                {
                    break;
                }
                p_iter_seg_end++;
                p_current_inliers = 0;
            }

            // 4. Check if the interior loop is complete
            if (p_iter_seg_end >= MAP_DATA_SIZE_POINT_LIST)
            {
                p_iter_seg_start++;
                p_iter_seg_end = p_iter_seg_start + 1;
                p_current_inliers = 0;

                return YIELD_TO_OTHER_TASK(0);
            }

            // 5. Check if the line end point is valid
            if( cMapData::point_list[p_iter_seg_end].active && !cMapData::point_list[p_iter_seg_end].consumed ) 
            {
                // 6. Process points on the line made by seg_start,seg_end;

                // Test if the point is already on a known line segment.
                for( p_iter_test_point = 0; p_iter_test_point < MAP_DATA_SIZE_POINT_LIST; p_iter_test_point++)
                {
                    // reset flag indicating if this point is part of the line segment.
                    cMapData::point_list[p_iter_test_point].segmentPart = false;
                   // Test for valid point that is not consumed.
                    if( !cMapData::point_list[p_iter_test_point].active || cMapData::point_list[p_iter_test_point].consumed ) 
                    {
                        continue;
                    }

                    // Calculate the distance from a line segment or endpoint.
                    bool extA, extB;
                    int32_t dst = pointToSegmentDistSq( cMapData::point_list[p_iter_test_point].pos,
                                                        cMapData::point_list[p_iter_seg_start].pos, 
                                                        cMapData::point_list[p_iter_seg_end].pos, 
                                                        extA, 
                                                        extB );
                    // Test if this is considered good data.
                    if( !extA && !extB && dst <= p_sq_thresh ) 
                    {
                        p_current_inliers++;
                        cMapData::point_list[p_iter_test_point].segmentPart = true;
                    }
                }

                if( p_current_inliers > p_max_inliers ) 
                {
                    // analize line segment and verify all points are not to far apart from each other
                    if( validate_line_segment(p_iter_seg_start, p_iter_seg_end) )
                    {
                        
                        p_max_inliers       = p_current_inliers; 
                        p_best_p1_idx       = p_iter_seg_start;
                        p_best_p2_idx       = p_iter_seg_end;
                    }
                }
            }
            p_current_inliers = 0;
            p_iter_seg_end++;
            if( p_iter_seg_end >= MAP_DATA_SIZE_POINT_LIST ) 
            {
                p_iter_seg_start++;
                p_iter_seg_end = p_iter_seg_start + 1;
            }
            break;
        }

        case 10: // FINISHING ( Hypothesis evaluation and segment generation )
        {
            RANSAC_PRINTLN( F( "{Ransac 10}") );

            if( p_max_inliers >= 2 ) 
            {
                cMapData::LINE_SEGMENT new_seg = {};
                new_seg.begin = cMapData::point_list[p_best_p1_idx].pos;
                new_seg.end = cMapData::point_list[p_best_p2_idx].pos;
                new_seg.active = 1;
                // new_seg.consumed = 0;
                // new_seg.waypoint = 0;

                bool merged = false;

                for( OBJECT_LIST_ITERATOR_TYPE j = 0; j < MAP_DATA_SIZE_OBJECT_LIST; ++j ) 
                {
                    cMapData::LINE_SEGMENT& obj = cMapData::object_list[j];
                    if( !obj.active ) continue;

                    bool dummyA, dummyB;
                    int32_t d_begin = pointToSegmentDistSq( new_seg.begin, obj.begin, obj.end, dummyA, dummyB );
                    int32_t d_end   = pointToSegmentDistSq( new_seg.end, obj.begin, obj.end, dummyA, dummyB );

                    if( ( d_begin <= p_sq_thresh || d_end <= p_sq_thresh ) && isCollinear( obj, new_seg ) ) 
                    {
                        POINTS_PRINT( F( "{merged: " ) );
                        POINTS_PRINT_COORD(new_seg.begin);
                        POINTS_PRINT(F(","));
                        POINTS_PRINT_COORD(new_seg.end);
                        POINTS_PRINT(F(" into "));
                        POINTS_PRINT_COORD(obj.begin);
                        POINTS_PRINT(F(","));
                        POINTS_PRINT_COORD(obj.end);
                        POINTS_PRINTLN(F("}"));
                        obj = findMaxSpan( obj, new_seg );
                        merged = true;
                        break;
                    }
                }

                if( !merged ) 
                {
                    for( OBJECT_LIST_ITERATOR_TYPE j = 0; j < MAP_DATA_SIZE_OBJECT_LIST; ++j ) 
                    {
                        if( !cMapData::object_list[j].active ) {
                            POINTS_PRINT( F( "{new segment: " ) );
                            POINTS_PRINT_COORD ( new_seg.begin );
                            POINTS_PRINT( F( "," ) );
                            POINTS_PRINT_COORD( new_seg.end );
                            POINTS_PRINTLN( F( "}" ) );

                            cMapData::object_list[j] = new_seg;
                            break;
                        }
                    }
                }
            }
            POINT_LIST_ITERATOR_TYPE unconsumed_points = 0;
            for (POINT_LIST_ITERATOR_TYPE idx = 0; idx < MAP_DATA_SIZE_POINT_LIST; idx++)
            {
                if (cMapData::point_list[idx].active && !cMapData::point_list[idx].consumed)
                {
                    unconsumed_points++;
                }
            }
            if (unconsumed_points == p_end_of_process_tracker)
            {
                p_state = 0;    // Return to base IDLE state
            }
            else {
                p_end_of_process_tracker = unconsumed_points;
                p_max_inliers = 0;
                p_state = 2;    // process remaining points
            }
                

            break;
        }
        
        default:
            RANSAC_PRINT( F("{Error: invalid state ") );
            RANSAC_PRINT( (int)p_state );
            RANSAC_PRINTLN( F( "}" ) );
            p_state = 0;
            break;                       
    }
    return 0; 
}

// -----------------------------------------------------------------------------
// Private Static Implementations
// -----------------------------------------------------------------------------
int32_t cRansac::distSq( const cMapData::COORD& p1, const cMapData::COORD& p2 )
{
    int32_t dx =( int32_t )( p2.x ) - p1.x;
    int32_t dy =( int32_t )( p2.y ) - p1.y;
    return ( dx * dx ) + ( dy * dy );
}

int32_t cRansac::pointToSegmentDistSq( const cMapData::COORD& p, const cMapData::COORD& a, const cMapData::COORD& b, bool& extA, bool& extB )
{
    extA = false; extB = false;
    int32_t ab_x =( int32_t )( b.x ) - a.x;
    int32_t ab_y =( int32_t )( b.y ) - a.y;
    int32_t ab_len_sq = ( ab_x * ab_x ) + ( ab_y * ab_y );

    if( ab_len_sq == 0 ) return distSq( p, a );

    int32_t ap_x =( int32_t )( p.x ) - a.x;
    int32_t ap_y =( int32_t )( p.y ) - a.y;
    int32_t dot = ( ap_x * ab_x ) + ( ap_y * ab_y );

    if( dot < 0 )
    {
        extA = true;
        return distSq( p, a );
    } else if( dot > ab_len_sq ) 
    {
        extB = true;
        return distSq( p, b );
    }

    int32_t cross = ( ab_x * ap_y ) - ( ab_y * ap_x );
    return ( cross * cross ) / ab_len_sq;
}

bool cRansac::isCollinear( const cMapData::LINE_SEGMENT& s1, const cMapData::LINE_SEGMENT& s2 )
{
    int32_t v1_x =( int32_t )( s1.end.x ) - s1.begin.x;
    int32_t v1_y =( int32_t )( s1.end.y ) - s1.begin.y;
    int32_t v2_x =( int32_t )( s2.end.x ) - s2.begin.x;
    int32_t v2_y =( int32_t )( s2.end.y ) - s2.begin.y;
    int32_t cross_lines = ( v1_x * v2_y ) - ( v1_y * v2_x );

    if( cross_lines * cross_lines > p_sq_thresh ) 
        return false;
    int32_t v3_x =( int32_t )( s2.begin.x ) - s1.begin.x;
    int32_t v3_y =( int32_t )( s2.begin.y ) - s1.begin.y;
    int32_t cross_track = ( v1_x * v3_y ) - ( v1_y * v3_x );

    return ( cross_track * cross_track ) <= p_sq_thresh;
}

cMapData::LINE_SEGMENT cRansac::findMaxSpan( const cMapData::LINE_SEGMENT& s1, const cMapData::LINE_SEGMENT& s2 )
{
    cMapData::COORD candidates[4] = { s1.begin, s1.end, s2.begin, s2.end };
    POINT_LIST_ITERATOR_TYPE max_i = 0, max_j = 1;
    int32_t max_d_sq = -1;
    for( POINT_LIST_ITERATOR_TYPE i = 0; i < 4; ++i ) 
    {
        for( POINT_LIST_ITERATOR_TYPE j = i + 1; j < 4; ++j ) 
        {
            int32_t d_sq = distSq( candidates[i], candidates[j] );
            if( d_sq > max_d_sq ) 
            {
                max_d_sq = d_sq;
                max_i = i;
                max_j = j;
            }
        }
    }
    cMapData::LINE_SEGMENT merged = s1;
    merged.begin = candidates[max_i];
    merged.end = candidates[max_j];
    return merged;
}

bool cRansac::validate_line_segment(const POINT_LIST_ITERATOR_TYPE a, const POINT_LIST_ITERATOR_TYPE b)
{
    //p_point_dst_list[MAP_DATA_SIZE_POINT_LIST]
    int32_t                     current_min, dst;
    POINT_LIST_ITERATOR_TYPE    current_min_iter = 0;
    bool exit_early;

    // if this is not a line segment, exit
    if (a == b
     || a >= MAP_DATA_SIZE_POINT_LIST
     || b >= MAP_DATA_SIZE_POINT_LIST )
    {
        return false;
    }

    p_point_dst_list[0] = a;
    cMapData::point_list[a].segmentPart = false;
    cMapData::point_list[b].segmentPart = true;
    // sort list based on distance from point 'a'
    for( POINT_LIST_ITERATOR_TYPE idx = 1; idx < MAP_DATA_SIZE_POINT_LIST; idx++ )
    {
        current_min = 0x7FFFFFFF;
        exit_early = true;
        for( POINT_LIST_ITERATOR_TYPE idy = 0; idy < MAP_DATA_SIZE_POINT_LIST; idy++ )
        {
            if( !cMapData::point_list[idy].segmentPart )
            {
                continue;
            }
            exit_early = false;
            if (a == idy)
            {
                continue;
            }
            dst = distSq( cMapData::point_list[ a ].pos, 
                          cMapData::point_list[ idy ].pos );
            if (dst < current_min)
            {
                current_min_iter = idy;
                current_min      = dst;
            }
        }
        if (exit_early)
        {
            break;
        }
        p_point_dst_list_size = idx;
        p_point_dst_list[idx] = current_min_iter;
        cMapData::point_list[current_min_iter].segmentPart = false;

    }
   for (POINT_LIST_ITERATOR_TYPE idx = 1; idx <= p_point_dst_list_size; idx++)
    {
        dst = distSq( cMapData::point_list[ p_point_dst_list[idx-1] ].pos ,
                      cMapData::point_list[ p_point_dst_list[idx]   ].pos );
        if (dst > p_sq_thresh)
        {
            return false;
        }
    }
    
    return true;
}
