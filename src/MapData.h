 #ifndef MAPDATA_H
 #define MAPDATA_H
 #include "../config.h"

    class MapData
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
                        uint8_t explored    : 1;
                        uint8_t consumed    : 1;
                        uint8_t reserved    : 5;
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

#endif