#ifndef WAYPOINTGENERATOR_H
#define WAYPOINTGENERATOR_H

    #include "../config.h"
    #include <stdint.h>
    #include "FixedPointReal.h"
    #include "MapData.h"

    class cWaypointGenerator
    {
        public:
            cWaypointGenerator() = delete;
            ~cWaypointGenerator();

            static void     setup();
            static void     startProcessing();
            static uint32_t loop();
            static bool     working();
            
        private:
            static uint8_t p_state;                             // state machine state
            static OBJECT_LIST_ITERATOR_TYPE p_object_index;    // which object in object_list we are processing
            static OBJECT_LIST_ITERATOR_TYPE p_write_index;     // next slot to write in waypoint_list

            /* Find an available waypoint slot starting at index.
             * Empty slots are used first; consumed slots are reused (FIFO eviction).
             * Links the newly allocated slot to its parent object identifier.
             * Returns the next index to try, or the same index if list is full.
             */
            static uint8_t addWaypoint(int16_t x, int16_t y, OBJECT_LIST_ITERATOR_TYPE parent, uint8_t index);
    };

#endif // WAYPOINTGENERATOR_H
