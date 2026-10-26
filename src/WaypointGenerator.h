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
            enum eState : uint8_t
            {
                STATE_IDLE = 0,             // Awaiting new objects
                STATE_RESET,                // Reset statemachine for a new run.
                STATE_ADD_OBJECT_ENDPOINTS, // Add waypoints to end of objects.
                STATE_ADD_NAV_POINTS        // Add nav points
            };

            static uint8_t p_state;                             // state machine state
            static OBJECT_LIST_ITERATOR_TYPE p_object_index;    // which object in object_list we are processing
            static OBJECT_LIST_ITERATOR_TYPE p_write_index;     // next slot to write in waypoint_list

            /* Find an available waypoint slot starting at index.
             * Empty slots are used first; consumed slots are reused (FIFO eviction).
             * Links the newly allocated slot to its parent object identifier.
             * nav_point: true stamps the slot as a dynamic look-ahead candidate and
             *            leaves parent_object unused (has_parent stays cleared).
             * Returns the next index to try, or the same index if list is full.
             */
            static uint8_t addWaypoint(int16_t x, int16_t y, OBJECT_LIST_ITERATOR_TYPE parent, uint8_t index, bool nav_point = false);
    };

#endif // WAYPOINTGENERATOR_H
