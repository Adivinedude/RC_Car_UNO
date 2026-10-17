#ifndef USSCAN_H
#define USSCAN_H
    #include "../config.h"
    #include "FixedPointReal.h"

        class cUSScan
        {
            public:            
                static void     StartScan();
                static bool     working();
                static uint32_t loop();
                static void     ReportUSMeasurement( FixedPointReal &d );
            private:
                static uint16_t         p_servo_angle;
                static uint16_t         p_scan_angle;
                static uint8_t          p_state;

                static void startMeasurement( const uint16_t angle );

        };
#endif