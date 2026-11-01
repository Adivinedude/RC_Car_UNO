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
                enum eState : uint8_t
                {
                    STATE_IDLE = 0,             // Awaiting a scan request
                    STATE_INIT_SCAN,            // Reset angle indexes and clear point tracking registers
                    STATE_MOVE_SERVO,           // Positions the physical servo assembly to target index
                    STATE_TRIGGER_PING,         // Executes ping trigger following servo settlement window
                    STATE_WAIT_FOR_PING,        // Yields execution thread for incoming sensor burst callback
                    STATE_PROCESS_DATA          // Restores center focus and flags feature processing models
                };

                static uint16_t         p_servo_angle;
                static uint16_t         p_scan_angle;
                static uint8_t          p_state;
        };
#endif
