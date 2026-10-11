#ifndef RANSAC_H
#define RANSAC_H

#include "../config.h"
#include "MapData.h"

// Preprocessor Type Selectors: Optimizes register size cleanly before compilation
#if MAP_DATA_SIZE_POINT_LIST <= 255
    #define POINT_LIST_ITERATOR_TYPE uint8_t
#elif MAP_DATA_SIZE_POINT_LIST <= 65535
    #define POINT_LIST_ITERATOR_TYPE uint16_t
#endif

#if MAP_DATA_SIZE_OBJECT_LIST <= 255
    #define OBJECT_LIST_ITERATOR_TYPE uint8_t
#elif MAP_DATA_SIZE_OBJECT_LIST <= 65535
    #define OBJECT_LIST_ITERATOR_TYPE uint16_t
#endif

/* RANdom Sample Consensus algorithm optimized for the 8-bit ATMega328P */
class cRansac {
    public:
        // Delete constructors to prevent instantiation of a pure static class
        cRansac() = delete;

        /* Initializes the static state configuration */
        static void Setup(int16_t distance_threshold);

        static bool startProcessing();

        /* Returns the raw state number to allow flexible external state processing */
        static uint8_t getState() { return p_state; }

        static uint32_t loop();

    private:
        static int32_t p_sq_thresh;
        static uint8_t p_state; 

        // Iteration Trackers (Automatically scales if map array limits are configured larger)
        static POINT_LIST_ITERATOR_TYPE p_i;
        static OBJECT_LIST_ITERATOR_TYPE p_j; 
        static POINT_LIST_ITERATOR_TYPE p_k;
        
        // Closest Object Trackers for Iterative Pre-Processing
        static OBJECT_LIST_ITERATOR_TYPE p_best_obj_idx;
        static int32_t p_min_obj_dSq;
        static bool p_best_extA;
        static bool p_best_extB;

        // Winning Hypothesis Buffers
        static POINT_LIST_ITERATOR_TYPE p_best_p1_idx;
        static POINT_LIST_ITERATOR_TYPE p_best_p2_idx;
        static uint16_t p_max_inliers;

        /* Calculates the squared Euclidean distance between two coordinates. 
           Passed by const reference to avoid pulling copies onto the limited AVR stack. */
        static int32_t distSq(const MapData::COORD& p1, const MapData::COORD& p2);

        /* Finds the shortest squared distance from a standalone point p to a line segment defined by endpoints a and b.
        ** It also reports whether the closest point lies beyond the segment's boundaries.
            1. It projects point p onto the infinite line passing through a and b.
            2. If the projection falls between a and b, it returns the perpendicular squared distance. extA=false, extB=false
            3. If the projection falls outside the line segment near endpoint a, it sets extA = true and returns the squared distance from p directly to a.
            4. If the projection falls outside near endpoint b, it sets extB = true and returns the squared distance from p directly to b.
        */
        static int32_t pointToSegmentDistSq(const MapData::COORD& p, const MapData::COORD& a, const MapData::COORD& b, bool& extA, bool& extB);

        /* Determines if two line segments lie along the exact same infinite straight line */
        static bool isCollinear(const MapData::LINE_SEGMENT& s1, const MapData::LINE_SEGMENT& s2);

        /* Takes two overlapping or collinear line segments and merges them into a single, comprehensive line segment that covers the maximum physical stretch.
        */
        static MapData::LINE_SEGMENT findMaxSpan(const MapData::LINE_SEGMENT& s1, const MapData::LINE_SEGMENT& s2);
};

#endif // RANSAC_H
