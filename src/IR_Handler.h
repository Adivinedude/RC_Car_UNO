#ifndef IR_HANDLER_H
#define IR_HANDLER_H
    #include "FixedPointReal_4.h"
    #include "Command_Handler.h"
    #include "Fixed_fifo.h"

    enum IR_BUTTONS 
    {
        IR_UP     = 0x46,   IR_LEFT  = 0x44,   IR_OK    = 0x40,
        IR_RIGHT  = 0x43,   IR_DOWN  = 0x15,   IR_1     = 0x16,
        IR_2      = 0x19,   IR_3     = 0x0D,   IR_4     = 0x0C,
        IR_5      = 0x18,   IR_6     = 0x5E,   IR_7     = 0x08,
        IR_8      = 0x1C,   IR_9     = 0x5A,   IR_0     = 0x52,
        IR_STAR   = 0x42,   IR_POUND = 0x4A
    };

    class cIR_Handler
    {
        public:
            cIR_Handler()=delete;

            static void setup();
            static uint32_t loop();

        private:
            static FixedPointReal_4    p_Speed;
            static FixedPointReal_4    p_Distance;
            static uint16_t            p_BCD;
            static uint8_t             p_State;  
            static uint32_t            p_ResetTimer;   

            // --- BARE-METAL TRANSITION TRACKERS ---
            static uint32_t            p_LastEdgeTime;   // Stores time_ticks of last falling edge
            static uint32_t            p_BitAccumulator;  // Collects streaming data bits
            static uint8_t             p_BitCount;        // Track bit counter (0 to 32)
            static bool                p_PinLastState;    // Keeps track of the last pin sample
    };

#endif
