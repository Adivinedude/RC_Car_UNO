#ifndef ULTRASONIC_HANDLER_H
#define ULTRASONIC_HANDLER_H
    #include "../config.h"
    #include "FixedPointReal_4.h"


    class cUltraSonic_Handler
    {
        public:
            cUltraSonic_Handler()=delete;
            struct sUS_Report
            {
                uint8_t status;
                FixedPointReal_4 distance;
            };
            enum STATUS
            {
                DONE    = 0x01,               
                TIMEOUT = 0x02,
                LATE    = 0x04
            };

            static void     setup();
            static uint32_t loop();

            static void     StartMeasurment();
            static sUS_Report measurment;
        private:
            static uint8_t  p_state;
    };

#endif