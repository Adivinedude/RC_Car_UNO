#ifndef ULTRASONIC_HANDLER_H
#define ULTRASONIC_HANDLER_H
    #include "FixedPointReal_4.h"

    #define US_COARSE_RES_TICKS 583

    class cUltraSonic_Handler
    {
        public:
            cUltraSonic_Handler()=delete;
            struct sUS_Report
            {
                uint8_t status;
                FixedPointReal_4 distance;
            };
            enum STATUS_FLAG
            {
                COMPLETE        = 1,               
                TIMEOUT         = 2
            };

            static void     setup();
            static uint32_t loop();

            static void     StartMeasurment();
            static sUS_Report measurment;
        private:
            static uint8_t  p_state;
    };

#endif