#include "UltraSonic_Handler.h"
#include "PollingScheduler.h"
#include <avr/interrupt.h>
#include "HardwareSerial.h"

uint8_t cUltraSonic_Handler::p_state = 0;
cUltraSonic_Handler::sUS_Report cUltraSonic_Handler::measurement = {0, 0};
uint16_t cUltraSonic_Handler::start_time = 0;
uint16_t cUltraSonic_Handler::stop_time = 0;

void cUltraSonic_Handler::setup()
{
    US_PRINTLN( F( "USsetup()" ) );
    p_state = 0;
    DDRB  |=  (1<<PB5);     // pinMode(13, OUTPUT)  // trigger
    PORTB &= ~(1<<PB5);     // SET pin 12 LOW       // trigger: OFF
    DDRB  &= ~(1<<PB4);     // pinMode(12, INPUT);  // echo

    PCICR |= _BV(PCIE0);    // Enable Pin Change Interrupts for the PCIE0 group (Pins 8 to 13)
    PCMSK0 &= ~_BV(PCINT4); // Disable Pin Change Interrupts for PIN 12
}

uint32_t cUltraSonic_Handler::loop() 
{
    switch (p_state) {
        case 0: // idle, waiting on command
            return YIELD_TO_OTHER_TASK(0);

        case 1: // start pulse - SET the TRIGGER pin HIGH to start the pulse.
            US_PRINTLN( F( "US state 1" ) );
            // trigger the pulse
            PORTB |= (1 << PB5);    // SET the TRIGGER pin HIGH
            start_time = TCNT1;     // Reuse start_time for the trigger hold window

            // WAIT for the hold time to expire
            while( (uint16_t) ( TCNT1 - start_time ) < ULTRASONIC_TRIGGER_HOLD ) {} 

            start_time  = 0;            // reset time stamp
            stop_time   = 0;            // reset time stamp
            PORTB  &=  ~(1 << PB5);     // SET the TRIGGER pin LOW

            // Clear any pending interrupt flags
            PCIFR |= _BV(PCIF0);       
            PCMSK0 |= _BV(PCINT4);      // Enable Pin Change Interrupts for PIN 12
            p_state++;                  // advance to the next state

            return ULTRASONIC_ECHO_TIMEOUT;

        case 2: // measurement timeout has expired
            measurement.status = STATUS::DONE;
            
            // If the bit is 0, the ISR successfully ran, captured the echo, and disabled itself.
            if( (PCMSK0 & _BV(PCINT4)) == 0 ) 
            {
                US_PRINTLN( F( "US state 2" ) );
                measurement.distance = ( (FixedPointReal)( (stop_time - start_time ) ) * FPR_RAW(0.08575) ).toMeters(); // meters
            } else {
                US_PRINTLN( F( "US state 2 failed" ) );
                measurement.status |= STATUS::TIMEOUT; // set error flag
            }
            PCMSK0 &= ~_BV(PCINT4); // Disable pin change interrupts if timeout hit
            p_state = 0;
            US_PRINT( F( "US time: " ) );
            US_PRINTLN( start_time );
            US_PRINT( F( "US time: " ) );
            US_PRINTLN( stop_time );
            return YIELD_TO_OTHER_TASK( (ULTRASONIC_COOLOFF_PERIOD - ULTRASONIC_ECHO_TIMEOUT) );
        default:
            p_state = 0;
    }
    return 0;
}

void cUltraSonic_Handler::Startmeasurement()
{
    US_PRINTLN( F( "US start" ) );
    p_state = 1;
    measurement = {0,0};
}

void cUltraSonic_Handler::PinChangeIntrrupt()
{
    // This executes instantly whenever Pin 12 changes state (HIGH or LOW).
    if ( PINB & (1<<PB4) ) 
    {
        start_time = TCNT1;     // Record the pulse start time
    } else {
        if( start_time )
        {
            stop_time = TCNT1;      // Record the pulse stop time
            PCMSK0 &= ~_BV(PCINT4); // Disable Pin Change Interrupts for PIN 12
        }
    }
}