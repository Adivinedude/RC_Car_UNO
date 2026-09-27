#include "UltraSonic_Handler.h"
#include "PollingScheduler.h"
#include <util/atomic.h>

uint8_t cUltraSonic_Handler::p_state = 0;
cUltraSonic_Handler::sUS_Report cUltraSonic_Handler::measurment = {0, 0};

void cUltraSonic_Handler::setup()
{
    p_state = 0;
    DDRB |= (1<<PB5);   // pinMode(13, OUTPUT)
    DDRB &= ~(1<<PB4);  // pinMode(12, INPUT);
}

uint32_t cUltraSonic_Handler::loop() {
    static uint16_t last_loop_time, fire_time, echo_time;
    uint16_t timeout_time;

    // Protecting the critical state-tracking mechanics from interrupt latency
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) 
    {
        switch (p_state) {
            case 0: // idle, waiting on command
                return 0; // YIELD to other task

            case 1: // start measurment - SET the TRIGGER pin HIGH to start the first pulse.
            case 4: // start measurment - SET the TRIGGER pin HIGH to start the first pulse.
                PORTB |= (1 << PB5); // SET the TRIGGER pin HIGH
                fire_time = TCNT1;   // STORE the current time
                
                // Only initialize values on the first pulse (state 1)
                if (p_state == 1) {
                    echo_time = 0; // initialize remaining values
                    last_loop_time = 0;
                    measurment = {0, 0};
                }
                p_state++; // advance to the next state
                [[fallthrough]]; // fall through into state 2/5 so we don't miss the pin transition.

            case 2: // SET the TRIGGER pin LOW once we detect the ECHO pin has went high.
            case 5: // SET the TRIGGER pin LOW once we detect the ECHO pin has went high.
            /*BUG BUG BUG */
                timeout_time = TCNT1 + 1000; // Pre-calculated absolute expiration to reduce instructions
                do {
                    if (PINB & (1 << PB4)) // check if the ECHO pin is HIGH
                    {
                        fire_time = TCNT1;   // STORE the moment the ECHO pin went HIGH
                        PORTB &= ~(1 << PB5); // SET the TRIGGER pin LOW
                        
                        // If we just finished the first trigger pulse sequence
                        if (p_state == 2) {
                            last_loop_time = fire_time; // STORE the initial loop start time.
                            p_state = 3; // advance to the next state.
                            return US_COARSE_RES_TICKS; // WAIT defined coarse resolution before polling again.
                        }
                        
                        // Otherwise, we are processing the second trigger pulse sequence (state 5)
                        p_state = 6; // advance to the next state.
                        
                        // Account for sampling delay using our macro to scale offsets dynamically
                        uint16_t total_offset = US_COARSE_RES_TICKS + 175 + 100;
                        
                        // Handle the case where echo time can be less than our calculated delay offset
                        if (echo_time > total_offset) {
                            return echo_time - total_offset;
                        } else {
                            // Jumps cleanly to case 6 without giving up CPU time or nesting loops
                            goto jump_to_case_6; 
                        }
                    }
                /* BUG BUG BUG */ // There is no guarantee that the loop will see every tick of TCNT1. it can easily miss the timeout_time.
                } while (TCNT1 != timeout_time);

                measurment.status = STATUS_FLAG::TIMEOUT; // error flag
                p_state = 0; // Reset state machine
                return 0; // YIELD to other task

            case 3: // check for the HIGH/LOW transition on the ECHO pin every coarse iteration
                if (!(PINB & (1 << PB4))) // CHECK if the ECHO pin has went LOW
                {
                    echo_time = TCNT1 - fire_time; // STORE the accurate duration the ECHO pin was HIGH.
                    p_state = 4; // advance to the next state.
                    return 60000; // wait 30ms before firing another pulse to allow multiple echo to dissipate.
                }
                last_loop_time = TCNT1; // STORE the current time.
                
                // If the echo has not returned within the time allowed, Set the timeout error flag.
                if ((uint16_t)(TCNT1 - fire_time) > 11662) {
                    p_state = 0; // Reset state machine
                    measurment.status = STATUS_FLAG::TIMEOUT; // error flag
                }
                return US_COARSE_RES_TICKS;

            case 6: // check for the HIGH/LOW transition on the ECHO pin
            jump_to_case_6: 
                // Last_loop_time will now be used as the timeout value for the HIGH/LOW transition of the ECHO pin
                last_loop_time = echo_time + 275; 
                do {
                    if (!(PINB & (1 << PB4))) // CHECK if the ECHO pin has went LOW
                    {
                        // Calculation how long the ECHO pin was HIGH.
                        measurment.distance = (FixedPointReal_4((uint16_t)(TCNT1 - fire_time)) * FP4_RAW(0.1715)) / 2;
                        p_state = 0; // Reset the state machine
                        return 0; // YIELD to other task
                    }
                } while ((uint16_t)(TCNT1 - fire_time) < last_loop_time);

                p_state = 0; // Reset state machine
                measurment.status = STATUS_FLAG::TIMEOUT; // error flag
                return 0; // YIELD to other task

            default:
                p_state = 0;
        }
    }
    return 0;
}

void cUltraSonic_Handler::StartMeasurment()
{
    p_state = 1;
}