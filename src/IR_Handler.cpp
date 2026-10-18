#include "..\config.h"
#include "IR_Handler.h"
#include "Command_Handler.h"
#include "HardwareSerial.h"
#include <avr/pgmspace.h> 
#include <avr/interrupt.h>
#include <util/atomic.h>

extern uint32_t time_ticks;

// Pin 9 is PORTB Bit 1 on the ATmega328P
#define IS_IR_PIN_LOW() (!(PINB & (1 << PINB1)))

// Hardware timing declarations mapped to your 0.5us time_ticks engine
#define TIMEOUT_5_SECONDS   10000000UL // 5,000,000us / 0.5us per tick
#define REPEAT_THRESHOLD    21000UL    // 10.5ms threshold to detect repeat pulses (21000 * 0.5us)
#define PREAMBLE_THRESHOLD  25000UL    // 12.5ms threshold to detect new packets (25000 * 0.5us)
#define LOGICAL_MIDPOINT    3375UL     // 3375us between data 0 and data 1 midpoint
#define STREAM_TIMEOUT      60000UL    // 30ms timeout for stuck bitstreams

FixedPointReal  cIR_Handler::p_Speed        = FPR_RAW(250);
FixedPointReal  cIR_Handler::p_Distance     = FPR_RAW(304.8);
uint16_t        cIR_Handler::p_BCD          = 0;
uint8_t         cIR_Handler::p_State        = 0;
uint32_t        cIR_Handler::p_ResetTimer   = 0;

// State Machine Instantiations - Properly volatile for cross-thread access
volatile uint32_t cIR_Handler::p_LastEdgeTime     = 0;
volatile uint32_t cIR_Handler::p_BitAccumulator   = 0;
volatile uint8_t  cIR_Handler::p_BitCount         = 0;
bool              cIR_Handler::p_PinLastState     = true; // Starts HIGH (idle)
volatile bool     cIR_Handler::p_process_command_packet = false;
volatile uint32_t cIR_Handler::p_raw_ir_command   = 0;

void cIR_Handler::setup()
{
    // Configure Pin 9 (PORTB, Bit 1) explicitly as an Input with Pull-up enabled
    DDRB &= ~(1 << DDB1);
    PORTB |= (1 << PORTB1);

    PCICR |= _BV(PCIE0);    // Enable Pin Change Interrupts for PCIE0 group (Pins 8 to 13)
    PCMSK0 |= _BV(PCINT1);  // Enable Pin Change Interrupts for PIN 9
}

enum FastLookCmd {
    FLC_NONE    = 0x00,
    FLC_NUM     = 0x10, 
    FLC_CMD     = 0x20  
};

const uint8_t IR_LOOKUP_TABLE[] PROGMEM = {
    /* 0x08 */ FLC_NUM | 7, 
    /* 0x09 */ FLC_NONE, FLC_NONE, FLC_NONE,
    /* 0x0C */ FLC_NUM | 4, 
    /* 0x0D */ FLC_NUM | 3, 
    /* 0x0E */ FLC_NONE, FLC_NONE,
    /* 0x10 */ FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE,
    /* 0x15 */ FLC_CMD | 3, // IR_DOWN
    /* 0x16 */ FLC_NUM | 1, // IR_1
    /* 0x17 */ FLC_NONE,
    /* 0x18 */ FLC_NUM | 5, // IR_5
    /* 0x19 */ FLC_NUM | 2, // IR_2
    /* 0x1A */ FLC_NONE, FLC_NONE,
    /* 0x1C */ FLC_NUM | 8, // IR_8
    /* 0x1D */ FLC_NONE, FLC_NONE, FLC_NONE,
    /* 0x20 */ FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE,
    /* 0x28 */ FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE,
    /* 0x30 */ FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE,
    /* 0x38 */ FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE,
    /* 0x40 */ FLC_CMD | 4, // IR_OK   
    /* 0x41 */ FLC_NONE,
    /* 0x42 */ FLC_CMD | 5, // IR_STAR 
    /* 0x43 */ FLC_CMD | 2, // IR_RIGHT
    /* 0x44 */ FLC_CMD | 1, // IR_LEFT 
    /* 0x45 */ FLC_NONE,
    /* 0x46 */ FLC_CMD | 0, // IR_UP   
    /* 0x47 */ FLC_NONE, FLC_NONE, FLC_NONE,
    /* 0x4A */ FLC_CMD | 6, // IR_POUND
    /* 0x4B */ FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE,
    /* 0x50 */ FLC_NONE, FLC_NONE,
    /* 0x52 */ FLC_NUM | 0, // IR_0
    /* 0x53 */ FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE, FLC_NONE,
    /* 0x5A */ FLC_NUM | 9, // IR_9
    /* 0x5B */ FLC_NONE, FLC_NONE, FLC_NONE,
    /* 0x5E */ FLC_NUM | 6  // IR_6
};

        // IR_PRINT( F( "Processing IR: 0x" ) );
        // IR_PRINTX( p_raw_ir_command, HEX );
        // IR_PRINTLN( F( "" ) );

uint32_t cIR_Handler::loop()
{
    // Background thread timeout reset if stream stalls
    if (p_State != 0 && (time_ticks - p_LastEdgeTime > STREAM_TIMEOUT))
    {
        p_State = 0;
    }

    if (p_process_command_packet)
    {
        // 1. Atomic Snapshot Protection
        uint8_t sreg_backup = SREG;
        uint32_t packet_snapshot;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        {
            packet_snapshot = p_raw_ir_command;
        }
        p_process_command_packet = false; // Reset early to free the ISR slot
        SREG = sreg_backup;

        IR_PRINT( F( "Processing IR: 0x" ) );
        IR_PRINTX( packet_snapshot, HEX );
        IR_PRINTLN( F( "" ) );

        uint8_t cmd = 0;
        bool is_valid_packet = false;

        // 2. Adaptive Stream Decoder (Differentiates between Full 32-bit and Repeat Codes)
        if ((packet_snapshot & 0xFFFFFF00) == 0)
        {
            // This is a verified REPEAT code! (Only the raw 8-bit command is set)
            cmd = (uint8_t)packet_snapshot;
            is_valid_packet = true;
            
            IR_PRINT( F( "IR Repeat Verified: 0x" ) );
            IR_PRINTX( cmd, HEX );
            IR_PRINTLN( F( "" ) );
        }
        else
        {
            // Unpack the bytes from standard LSB-first transmission order
            uint8_t address      = (packet_snapshot >> 0)  & 0xFF;
            uint8_t standard_cmd = (packet_snapshot >> 16) & 0xFF;
            uint8_t cmd_inverted = (packet_snapshot >> 24) & 0xFF;
        
            IR_PRINT( F( "IR addr: 0x" ) );
            IR_PRINTX( address, HEX );
            IR_PRINTLN( F( "" ) );

            // CRITICAL CHECK: Ensure Command matches its logical inverse
            if (standard_cmd == (uint8_t)(~cmd_inverted)) 
            {
                cmd = standard_cmd;
                is_valid_packet = true;

                IR_PRINT( F( "IR verified: 0x" ) );
                IR_PRINTX( cmd, HEX );
                IR_PRINTLN( F( "" ) );
            }
        }

        // 3. Execution Pipeline
        if (is_valid_packet) 
        {
            if (cmd >= 0x08 && cmd <= 0x5E)
            {
                IR_PRINTLN( F( "IR Lookup table" ) );
                uint8_t lookup_index = cmd - 0x08;

                if (lookup_index < sizeof(IR_LOOKUP_TABLE))
                {
                    uint8_t FLC_Value = pgm_read_byte(&IR_LOOKUP_TABLE[lookup_index]);
                    uint8_t FLC_Type  = FLC_Value & 0xF0;
                    uint8_t value     = FLC_Value & 0x0F;

                    uint32_t IsNumerical = (FLC_Type == FLC_NUM) ? 0xFFFFFFFF : 0x00000000;

                    // Branchless assignment tracking
                    p_BCD = (p_BCD << (4 & IsNumerical)); 
                    p_BCD |= (value & IsNumerical);       
                    
                    p_ResetTimer = (p_ResetTimer & ~IsNumerical) | (time_ticks & IsNumerical);

                    if (FLC_Type == FLC_CMD) 
                    {
                        IR_PRINT( F( "IR FLC_CMD: " ) );
                        IR_PRINTX( value, HEX );
                        IR_PRINTLN( F( "" ) );

                        s_command_struct ir_pkt;
                        ir_pkt.source_id = SRC_IR;

                        switch(value) 
                        {
                            case 0: ir_pkt.cmd = DRIVE_FORWARD; break;
                            case 1: ir_pkt.cmd = DRIVE_LEFT_SPIN; break;
                            case 2: ir_pkt.cmd = DRIVE_RIGHT_SPIN; break;
                            case 3: ir_pkt.cmd = DRIVE_BACKWARD; break;
                            case 4: ir_pkt.cmd = DRIVE_PAUSE; break;
                        }
                        
                        // Only try pushing to your queue for explicit physical execution flags (0 to 4)
                        if (value <= 4)
                        {
                            ir_pkt.drive.distance = p_Distance;
                            ir_pkt.drive.speed = p_Speed;
                            cCommand_Handler::push(ir_pkt);
                        }
                        else if (value == 5) // IR_STAR
                        {
                            IR_PRINTLN( F( "IR *" ) );

                            p_Distance = (FixedPointReal)(((p_BCD >> 12) & 0x0F) * 1000 + ((p_BCD >> 8) & 0x0F) * 100 
                                        + ((p_BCD >> 4) & 0x0F) * 10 + (p_BCD & 0x0F));
                            p_BCD = 0;
                        }
                        else if (value == 6) // IR_POUND
                        {
                            IR_PRINTLN( F( "IR #" ) );
                            p_Speed = (FixedPointReal)(((p_BCD >> 12) & 0x0F) * 1000 + ((p_BCD >> 8) & 0x0F) * 100 
                                           + ((p_BCD >> 4) & 0x0F) * 10 + (p_BCD & 0x0F));
                            p_BCD = 0;
                        }
                    }
                }
            }
        }
    }

    if (p_BCD != 0 && (time_ticks - p_ResetTimer > TIMEOUT_5_SECONDS)) 
    {
        p_ResetTimer = time_ticks;
        p_BCD = 0;
    }

    return 0;
}

void cIR_Handler::PinChangeInterrupt()
{
    // 1. Core Pin Edge Sampling
    bool pin_is_low = IS_IR_PIN_LOW();
    bool falling_edge = (pin_is_low && !p_PinLastState);
    p_PinLastState = pin_is_low;

    if (!falling_edge) return;

    // 2. Pure Falling-Edge Timing Calculation
    uint32_t current_time = time_ticks;
    uint32_t delta = current_time - p_LastEdgeTime;
    p_LastEdgeTime = current_time; 

    // 3. Compacted Mathematical Pipeline
    if (delta >= PREAMBLE_THRESHOLD) 
    {
        p_BitCount = 0;
        p_BitAccumulator = 0;
        p_State = 2; // Move into active 32-bit streaming mode
    }
    else if (delta >= REPEAT_THRESHOLD && p_State == 0)
    {
        // REPEAT DETECTED: Reuse the last successful command packet
        // We only trigger this if p_State == 0 (idle) to avoid noise during active streams
        p_process_command_packet = true; 
        // p_raw_ir_command retains its previous value, signaling loop() to execute it again
    }
    else if (p_State == 2) 
    {
        p_BitAccumulator = (p_BitAccumulator >> 1) | ((uint32_t)(delta > LOGICAL_MIDPOINT) << 31);
        
        if (++p_BitCount >= 32) 
        {
            // Extract the 8-bit command byte directly inside the ISR
            p_raw_ir_command = (uint8_t)((p_BitAccumulator >> 16) & 0xFF);
            p_process_command_packet = true;
            p_State = 0; // Return to idle
        }
    }
}
