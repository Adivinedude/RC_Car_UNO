#ifndef SERIAL_HANDLER_H
#define SERIAL_HANDLER_H
#include "HardwareSerial.h"

    #include "FixedPointReal.h"
    #include "Command_Handler.h"
    #include "Fixed_fifo.h"
    #include "Servo_Driver.h"
    #define RX_BUFFER_SIZE 64

    enum TOKEN_INDEX_ENUM
    {           
        T_ID    = 0,
        T_N,
        T_D1,
        T_D2,
        T_D3,
        TOKEN_INDEX_SIZE
    };
    
    class cSerial_Handler
    {
        public:
            friend class cCommand_Handler;
            cSerial_Handler()=delete;

            static void     setup();
            static uint32_t loop();
            static void     PrintBuffer( const void* p, uint8_t length );
            static void     send_ok();
            static void     send_message( const __FlashStringHelper * );
            static void     send_message( const uint16_t m );

        private:
            // static FixedPointReal     p_speed;
            // static FixedPointReal     p_distance;   
            // static bool                 p_selection;
            static uint8_t              p_state;
            static uint8_t              p_rx_buffer[RX_BUFFER_SIZE];

            static uint8_t              p_buffer_head;
            static unsigned char*       token_pointers[TOKEN_INDEX_SIZE];

        
            static void                 N_1( const uint16_t &, const uint16_t &, const uint16_t & );
            static void                 N_2();
            static void                 N_3( const uint16_t &, const uint16_t & );
            static void                 N_4( const uint16_t &, const uint16_t & );
            static void                 N_6( const uint16_t &, const uint16_t &, const uint16_t & );
            static void                 N_7();
        public:
            // N_5: D1 and src are read-only; D2 is clamped (modified) inside the function.
            static void                 N_5(  const uint16_t &, uint16_t &, const uint8_t & = SRC_SERIAL);
            static void                 N_21( const uint16_t &, const uint8_t & = SRC_SERIAL );
        private:

            static void                 N_102( const uint16_t &, const uint16_t & );
            static void                 N_106( const uint16_t & );
    };

#endif