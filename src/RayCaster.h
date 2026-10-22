#ifndef RAYCASTER_H
#define RAYCASTER_H

    #include "../config.h"
    #include <stdint.h>
    #include "FixedPointReal.h"
    #include "MapData.h"

    class cRayCaster
    {
        public:
            cRayCaster() = delete;
            ~cRayCaster();

            static void     setup();
            static uint32_t loop();
            static bool     working();

            /* Request a line-of-sight check between two points.
             * Returns instantly. Use working() and getResult() to harvest the answer.
             */
            static void     requestIntersectionCheck(cMapData::COORD start, cMapData::COORD end);
            
            /* Fetch the completion verdict */
            static bool     isBlocked() { return p_is_blocked; }
            
            /* Core vector algebra intersection test between two 2D line segments */
            static bool     testSegmentIntersection(
                                FixedPointReal p0_x, FixedPointReal p0_y, 
                                FixedPointReal p1_x, FixedPointReal p1_y,
                                FixedPointReal p2_x, FixedPointReal p2_y, 
                                FixedPointReal p3_x, FixedPointReal p3_y);


        private:
            static uint8_t  p_state;          // State machine control index
            static uint8_t  p_object_index;   // Persistent tracking loop index
            static bool     p_is_blocked;     // Active result flag
            
            static cMapData::COORD p_ray_start; // Stored ray properties
            static cMapData::COORD p_ray_end;

    };

#endif // RAYCASTER_H