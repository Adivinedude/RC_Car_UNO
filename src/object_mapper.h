#ifndef OBJECT_MAPPER_H
#define OBJECT_MAPPER_H
#include "../config.h"
#include "FixedPointReal_4.h"
#include "Command_Handler.h"

    class cObject_Mapper
    {
        public:
            struct sCOORD
            {
                int16_t x;
                int16_t y;
            };

            struct sOBJECT_DATA
            {
                sCOORD      pos;
                uint16_t    radius;
                uint8_t     angle;
            };

            struct sWAYPOINT_DATA
            {
                sCOORD pos;
                union 
                {
                    uint8_t flag_bits;
                    struct 
                    {
                        uint8_t active : 1;
                        uint8_t explored : 1;
                        uint8_t reserved : 6;
                    };
                };
            };    

            // static void StartScan();
            static uint32_t loop();
            static void     ReportUSMeasurement( FixedPointReal_4 &d );
        private:
            static sWAYPOINT_DATA   point_list      [OBJ_MAPPER_SIZE_POINT_LIST];
            static sOBJECT_DATA     object_list     [OBJ_MAPPER_SIZE_OBJECT_LIST];
            static sWAYPOINT_DATA   waypoint_list   [OBJ_MAPPER_SIZE_WAYPOINT_LIST];
            static uint8_t          p_angle;
            static uint8_t          p_state;

            static void detectObject( uint16_t & angle );

    };


#endif