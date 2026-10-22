#ifndef RANSAC_H
#define RANSAC_H

#include "../config.h"
#include "MapData.h"

/* RANdom Sample Consensus algorithm optimized for the 8-bit ATMega328P */
class cRansac {
    public:
        // Delete constructors to prevent instantiation of a pure static class
        cRansac() = delete;

        /* Initializes the static state configuration */
        static void Setup(int16_t distance_threshold);

        static bool startProcessing();

        /* Returns the raw state number to allow flexible external state processing 
            if the state is not zero, the class is busy.
            if the state is zero, the class is idle */

        static uint8_t getState() { return p_state; }

        static uint32_t loop();

        /* Calculates the squared Euclidean distance between two coordinates. 
           Passed by const reference to avoid pulling copies onto the limited AVR stack. */
        static int32_t distSq(const cMapData::COORD& p1, const cMapData::COORD& p2);

        /* Finds the shortest squared distance from a standalone point p to a line segment defined by endpoints a and b.
        ** It also reports whether the closest point lies beyond the segment's boundaries.
            1. It projects point p onto the infinite line passing through a and b.
            2. If the projection falls between a and b, it returns the perpendicular squared distance. extA=false, extB=false
            3. If the projection falls outside the line segment near endpoint a, it sets extA = true and returns the squared distance from p directly to a.
            4. If the projection falls outside near endpoint b, it sets extB = true and returns the squared distance from p directly to b.
        */
        static int32_t pointToSegmentDistSq(const cMapData::COORD& p, const cMapData::COORD& a, const cMapData::COORD& b, bool& extA, bool& extB);

        /* Determines if two line segments lie along the exact same infinite straight line */
        static bool isCollinear(const cMapData::LINE_SEGMENT& s1, const cMapData::LINE_SEGMENT& s2);

        /* Takes two overlapping or collinear line segments and merges them into a single, comprehensive line segment that covers the maximum physical stretch.
        */
        static cMapData::LINE_SEGMENT findMaxSpan(const cMapData::LINE_SEGMENT& s1, const cMapData::LINE_SEGMENT& s2);

        /* validate a line segment doen't violate the distance between points parameter */
        static bool validate_line_segment( const POINT_LIST_ITERATOR_TYPE a, const POINT_LIST_ITERATOR_TYPE b );


    private:
        static int32_t p_sq_thresh;
        static uint8_t p_state; 

        // Iteration Trackers (Automatically scales if map array limits are configured larger)
        static POINT_LIST_ITERATOR_TYPE     p_iter_seg_start;
        static OBJECT_LIST_ITERATOR_TYPE    p_iter_object; 
        static POINT_LIST_ITERATOR_TYPE     p_iter_seg_end;
        static POINT_LIST_ITERATOR_TYPE     p_iter_test_point;
        
        // Closest Object Trackers for Iterative Pre-Processing
        static OBJECT_LIST_ITERATOR_TYPE    p_best_obj_idx;
        static int32_t                      p_min_obj_dst;
        static bool                         p_best_extA;
        static bool                         p_best_extB;

        // Winning Hypothesis Buffers
        static POINT_LIST_ITERATOR_TYPE     p_best_p1_idx;
        static POINT_LIST_ITERATOR_TYPE     p_best_p2_idx;
        static uint16_t                     p_max_inliers;
        static uint16_t                     p_current_inliers;
        static uint32_t                     p_point_dst_list[MAP_DATA_SIZE_POINT_LIST];
        static POINT_LIST_ITERATOR_TYPE     p_point_dst_list_size;
        static POINT_LIST_ITERATOR_TYPE     p_end_of_process_tracker;

};

#endif // RANSAC_H
