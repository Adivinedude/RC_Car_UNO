#include "..\config.h"
#include "IR_Handler.h"
#include "Command_Handler.h"
#include "HardwareSerial.h"
#include <avr/pgmspace.h> 

extern uint32_t time_ticks;

// Pin 9 is PORTB Bit 1 on the ATmega328P
#define IS_IR_PIN_LOW() (!(PINB & (1 << PINB1)))

// Hardware timing declarations mapped to your 0.5us time_ticks engine
#define TIMEOUT_5_SECONDS      10000000UL // 5,000,000us / 0.5us per tick
#define PREAMBLE_THRESHOLD     25000UL    // 12.5ms safety window to detect start pulse
#define LOGICAL_MIDPOINT       3375UL     // 1,687.5us midpoint between data 0 and data 1

FixedPointReal    cIR_Handler::p_Speed          = FPR_RAW(250);
FixedPointReal    cIR_Handler::p_Distance       = FPR_RAW(304.8);
uint16_t            cIR_Handler::p_BCD            = 0;
uint8_t             cIR_Handler::p_State          = 0;
uint32_t            cIR_Handler::p_ResetTimer     = 0;

// State Machine Instantiations
uint32_t            cIR_Handler::p_LastEdgeTime   = 0;
uint32_t            cIR_Handler::p_BitAccumulator  = 0;
uint8_t             cIR_Handler::p_BitCount        = 0;
bool                cIR_Handler::p_PinLastState    = true; // Starts HIGH (idle)

void cIR_Handler::setup()
{
    // Configure Pin 9 (PORTB, Bit 1) explicitly as an Input with Pull-up enabled
    DDRB &= ~(1 << DDB1);
    PORTB |= (1 << PORTB1);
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

uint32_t cIR_Handler::loop()
{

    // 1. Sample current physical state of the hardware pin
    bool pin_is_low = IS_IR_PIN_LOW();
    bool falling_edge_detected = (pin_is_low && !p_PinLastState);
    p_PinLastState = pin_is_low;

    bool process_command_packet = false;
    uint8_t raw_ir_command = 0;

    // 2. Execute Async Edge-State Machine
    switch (p_State)
    {
        case 0: // --- STATE 0: Idle Polling ---
            if (falling_edge_detected)
            {
                p_LastEdgeTime = time_ticks;
                p_State = 1; // Move to preamble validation stage
                return 100;    // Yield instantly to evaluate next transition step
            }
            return YIELD_TO_OTHER_TASK(6000); // Sleep for 3ms (6,000 ticks) during idle times to protect CPU

        case 1: // --- STATE 1: Preamble Evaluation ---
            if (falling_edge_detected)
            {
                uint32_t delta = time_ticks - p_LastEdgeTime;
                p_LastEdgeTime = time_ticks;

                // Validate if duration matches the 13.5ms NEC Preamble window (~27,000 ticks)
                if (delta >= PREAMBLE_THRESHOLD)
                {
                    p_BitAccumulator = 0;
                    p_BitCount = 0;
                    p_State = 2; // Progress to bit parsing stream
                }
                else
                {
                    p_State = 0; // Invalid glitch, drop back to idle
                }
                return 0;
            }
            return 1200; // Poll aggressively every 600us (1,200 ticks) during captures

        case 2: // --- STATE 2: Bitstream Parsing ---
            if (falling_edge_detected)
            {
                uint32_t delta = time_ticks - p_LastEdgeTime;
                p_LastEdgeTime = time_ticks;

                // Shift bit into data stream based on edge midpoint check
                p_BitAccumulator >>= 1;
                if (delta > LOGICAL_MIDPOINT)
                {
                    p_BitAccumulator |= 0x80000000; // Logical '1'
                }
                // Else retains logical '0' from right shifting

                p_BitCount++;
                if (p_BitCount >= 32)
                {
                    // Full 32-bit packet decoded! Extract the dynamic 3rd data byte
                    raw_ir_command = (uint8_t)((p_BitAccumulator >> 16) & 0xFF);
                    process_command_packet = true;
                    p_State = 0; // Return state tracking back to base idle mode
                }
                return 0;
            }

            // Fallback timeout protection: if data stream hangs, force reset
            if (time_ticks - p_LastEdgeTime > 60000UL) 
            {
                p_State = 0;
                return 6000;
            }
            return 1200;
    }

    // 3. Decod Packet through
    if (process_command_packet)
    {
        uint8_t lookup_index = raw_ir_command - 8;

        if (lookup_index < sizeof(IR_LOOKUP_TABLE) - 1)
        {
            uint8_t FLC_Value = pgm_read_byte(&IR_LOOKUP_TABLE[lookup_index]);
            uint8_t FLC_Type  = FLC_Value & 0xF0;
            uint8_t value     = FLC_Value & 0x0F;

            uint32_t IsNumerical = (FLC_Type == FLC_NUM) ? 0xFFFFFFFF : 0x00000000;

            p_BCD = (p_BCD << (4 & IsNumerical)); 
            p_BCD += (value & IsNumerical);       
            
            p_ResetTimer = (p_ResetTimer & ~IsNumerical) | (time_ticks & IsNumerical);

            if (FLC_Type == FLC_CMD) 
            {
                s_command_struct ir_pkt;
                ir_pkt.source_id = SRC_IR;

                switch(value) 
                {
                    case 0: // IR_UP
                        ir_pkt.cmd = DRIVE_FORWARD;
                        ir_pkt.drive.distance = p_Distance;
                        ir_pkt.drive.speed = p_Speed;
                        cCommand_Handler::push( ir_pkt );
                        break;
                    case 1: // IR_LEFT
                        ir_pkt.cmd = DRIVE_LEFT_SPIN;
                        ir_pkt.drive.distance = p_Distance; // p_Distance is a placeholder for Degree's to spin
                        ir_pkt.drive.speed = p_Speed;
                        cCommand_Handler::push( ir_pkt );
                        break;
                    case 2: // IR_RIGHT
                        ir_pkt.cmd = DRIVE_RIGHT_SPIN;
                        ir_pkt.drive.distance = p_Distance; // p_Distance is a placeholder for Degree's to spin
                        ir_pkt.drive.speed = p_Speed;
                        cCommand_Handler::push( ir_pkt );
                        break;
                    case 3: // IR_DOWN
                        ir_pkt.cmd = DRIVE_BACKWARD;
                        ir_pkt.drive.distance = p_Distance;
                        ir_pkt.drive.speed = p_Speed;
                        cCommand_Handler::push( ir_pkt );
                        break;
                    case 4: // IR_OK
                        ir_pkt.cmd = DRIVE_PAUSE;
                        cCommand_Handler::push( ir_pkt );
                        break;
                    case 5: // IR_STAR: Convert BCD to distance
                        p_Distance = (FixedPointReal)(((p_BCD >> 12) & 0x0F) * 1000 + ((p_BCD >> 8) & 0x0F) * 100 
                                    + ((p_BCD >> 4) & 0x0F) * 10 + (p_BCD & 0x0F));
                        p_BCD = 0;
                        break;
                    case 6: // IR_POUND: Convert BCD to speed
                        p_Speed = (FixedPointReal)(((p_BCD >> 12) & 0x0F) * 1000 + ((p_BCD >> 8) & 0x0F) * 100 
                                       + ((p_BCD >> 4) & 0x0F) * 10 + (p_BCD & 0x0F));
                        p_BCD = 0;
                        break;
                }
            }
        }
    }

    // 4. BCD input timeout tracking utilizing time_ticks
    if (p_BCD != 0 && (time_ticks - p_ResetTimer > TIMEOUT_5_SECONDS)) 
    {
        p_ResetTimer = time_ticks;
        p_BCD = 0;
    }

    return (p_State == 0) ? 6000 : 1200;
}
