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

            static void     startSearch(int16_t target_x, int16_t target_y);
            static bool     hasFoundPath()  { return p_path_found; }

            static s_command_struct getPrebuiltPacket() { return p_prebuilt_pkt; }
            static uint8_t  getBestNodeIndex() { return p_committed_waypoint; }

            static bool     isPathCommitted() { return p_committed_waypoint != 0xFF; }
            static void     clearCommit()     { p_committed_waypoint = 0xFF; }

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

            static uint8_t  p_state;            
            static uint8_t  p_wp_index;         
            static bool     p_path_found;       
            
            static int16_t  p_target_x;         
            static int16_t  p_target_y;
            
            static FixedPointReal   p_min_distance; 
            static cMapData::COORD  p_best_node;    
            static uint8_t          p_best_node_index;   // Transient list search pointer
            static uint8_t          p_committed_waypoint; // NEW: Persistent path tracking lock
            static s_command_struct p_prebuilt_pkt; 
    };

#endif // PATHFINDER_H
