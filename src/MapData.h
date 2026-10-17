#ifndef cMapData_H
#define cMapData_H
    #include "../config.h"
    #include <stdint.h>
    
    // Explicit 8-bit integer type selections for register efficiency
    typedef uint8_t POINT_LIST_ITERATOR_TYPE;
    typedef uint8_t OBJECT_LIST_ITERATOR_TYPE;

    class cMapData
    {
        public:
            struct COORD
            {
                int16_t x;
                int16_t y;
            };

            struct status_flags
            {
                union
                {
                    uint8_t flag_bits;  // Not all forms of the union use all flag_bits
                    struct 
                    {
                        uint8_t active      : 1;    // Every form of union will use active bit to signal data is valid.
                        uint8_t waypoint    : 1;    // only line_segment uses this
                        uint8_t consumed    : 1;    // only waypoint uses this
                        uint8_t segmentPart : 1;    // only waypoint uses 
                        uint8_t has_parent  : 1;    // 1 = Waypoint is linked to a specific parent object
                        uint8_t is_nav_point: 1;    // 1 = Dynamic look-ahead spatial point candidate
                        uint8_t reserved    : 2;    // Reduced from 3 to 2 bits to preserve 1-byte footprint
                    };
                };
            };

            struct WAYPOINT : public status_flags
            {
                COORD pos;
                OBJECT_LIST_ITERATOR_TYPE parent_object; // Explicit parent tracking identifier link
            };  

            struct LINE_SEGMENT : public status_flags
            {
                COORD begin;
                COORD end;
            };

            static WAYPOINT     point_list      [MAP_DATA_SIZE_POINT_LIST];
            static LINE_SEGMENT object_list     [MAP_DATA_SIZE_OBJECT_LIST];
            static WAYPOINT     waypoint_list   [MAP_DATA_SIZE_WAYPOINT_LIST];
    };

    inline bool operator!=(const cMapData::COORD& lhs, const cMapData::COORD& rhs) {
        return lhs.x != rhs.x || lhs.y != rhs.y;
    }
#endif
