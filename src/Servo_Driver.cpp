#include "../config.h"
#include "Servo_Driver.h"

volatile uint8_t cServo_Driver::pulse_compare_value = SERVO_INITIAL_POSITION; 
uint8_t cServo_Driver::p_target_value = SERVO_INITIAL_POSITION;

void cServo_Driver::setup()
{
    // 1. Configure Pin 11 (PORTB, Bit 3 / OC2A) as an Output
    DDRB |= (1 << DDB3);
    PORTB &= ~(1 << PORTB3); // Start LOW

    // 2. Clear Timer2 registers to enforce absolute Normal Mode (WGM22:0 = 0)
    TCCR2A = 0;
    TCCR2B = 0;
    TCNT2  = 0;
    
    // 3. Configure OC2A to clear the pin on hardware Compare Match (Non-Inverting)
    TCCR2A |= (1 << COM2A1);
    
    // 4. Activate the 256 Prescaler clock source immediately (CS22=1, CS21=1, CS20=0)
    TCCR2B |= (1 << CS22) | (1 << CS21); 
    
}

uint32_t cServo_Driver::loop()
{
    int16_t delta;
    // apply min,max limits
    if( p_target_value < 31)
    {
        p_target_value = 31;
    }
    if( p_target_value > 156 )
    {
        p_target_value = 156;
    }
    // set rate of change
    delta = (int16_t)p_target_value - pulse_compare_value;
    if (delta > 5)
    {
        pulse_compare_value += 5;
    } else if (delta < -5) {
        pulse_compare_value -= 5;
    } else {
        pulse_compare_value = p_target_value;
    }

    // Step A: Disconnect hardware timer custody to let software manipulate the pin
    TCCR2A &= ~(1 << COM2A1);

    // Step B: Stage our pre-scaled target width and force the counter to zero
    OCR2A = pulse_compare_value;
    TCNT2 = 0;

    // --- FIX: Force the internal timer hardware state to HIGH ---
    // 1. Temporarily configure OC2A to SET the pin on compare match
    TCCR2A |= (1 << COM2A1) | (1 << COM2A0); 
    // 2. Force a hardware compare event immediately using FOC2A
    TCCR2B |= (1 << FOC2A);                  

    // Step C: Re-attach hardware custody gates for "Clear on Compare Match"
    // Change mode from "Set on Match" (11) back to "Clear on Match" (10)
    TCCR2A &= ~(1 << COM2A0); 
    // Return 40,000 scheduler ticks (representing 20ms in your 0.5us time scale)
    return 40000;
}

void cServo_Driver::SetPosition(uint8_t &val)
{
    // Map 0-255 input down into 156 - 31
    uint8_t scaled_ticks = static_cast<uint8_t>((FixedPointReal)val * FPR_RAW(125.0 / 255.0));
    
    // p_target_value = 156 - scaled_ticks;   
    p_target_value = scaled_ticks + 31;     
}

void cServo_Driver::Move( uint8_t &cmd )
{
    switch( cmd )
    {
        case 3:
            p_target_value += 21;
            break;
        case 4:
            p_target_value -= 21;
            break;
    }
}