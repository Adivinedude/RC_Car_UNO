 #ifndef cMapData_H
 #define cMapData_H
    #include "../config.h"
    #include <stdint.h>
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
                    uint8_t flag_bits;
                    struct 
                    {
                        uint8_t active      : 1;
                        uint8_t waypoint    : 1;
                        uint8_t consumed    : 1;
                        uint8_t segmentPart : 1;
                        uint8_t reserved    : 4;
                    };
                };
            };

            struct WAYPOINT : public status_flags
            {
                COORD pos;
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