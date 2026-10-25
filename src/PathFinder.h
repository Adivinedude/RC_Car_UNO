#ifndef PATHFINDER_H
#define PATHFINDER_H

    #include "../config.h"
    #include <stdint.h>
    #include <limits.h>
    #include "FixedPointReal.h"
    #include "MapData.h"
    #include "Command_Handler.h"

    class cPathFinder
    {
        public:
            cPathFinder() = delete;
            ~cPathFinder();

            static void     setup();
            static uint32_t loop();
            static bool     working();

            /* Request a greedy waypoint search path calculation.
             * Returns instantly. Use working() to check status.
             */
            static void     startSearch(int16_t target_x, int16_t target_y);
            
            /* Fetch the calculated target trajectory coordinates */
            static bool     hasFoundPath()  { return p_path_found; }

            // Expose the prebuilt command structure payload directly
            static s_command_struct getPrebuiltPacket() { return p_prebuilt_pkt; }

            static uint8_t  getBestNodeIndex() { return p_best_node_index; }

        private:
            enum eState : uint8_t
            {
                STATE_IDLE = 0,
                STATE_INIT_SEARCH,
                STATE_EVALUATE_NODE,
                STATE_WAIT_FOR_RAYCAST,
                STATE_EVALUATE_GLOBAL_FALLBACK,
                STATE_SELECT_WINNER
            };

            static uint8_t  p_state;            // State machine controller index
            static uint8_t  p_wp_index;         // Trailing index for waypoint_list looping
            static bool     p_path_found;       // Successful path detection flag
            
            static int16_t  p_target_x;         // Stored milestone target parameters
            static int16_t  p_target_y;
            
            static FixedPointReal   p_min_distance; // Tracks the closest Cartesian distance found
            static cMapData::COORD  p_best_node;    // Winning coordinate tracking block
            static uint8_t          p_best_node_index;
            static s_command_struct p_prebuilt_pkt; 
    };

#endif // PATHFINDER_H
