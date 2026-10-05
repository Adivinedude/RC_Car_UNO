#include "UltraSonic_Handler.h"
#include "PollingScheduler.h"
#include "HardwareSerial.h"

uint8_t cUltraSonic_Handler::p_state = 0;
cUltraSonic_Handler::sUS_Report cUltraSonic_Handler::measurment = {0, 0};

void cUltraSonic_Handler::setup()
{
    US_PRINTLN( F( "USsetup()" ) );
    p_state = 0;
    DDRB  |=  (1<<PB5); // pinMode(13, OUTPUT)  // trigger
    PORTB &= ~(1<<PB5); // SET pin 13 LOW       // trigger: OFF

    DDRB  &= ~(1<<PB4); // pinMode(12, INPUT);  // echo
}

uint32_t cUltraSonic_Handler::loop() {
    static uint16_t start_of_window,            // Time stamp for begining polling window
                    end_of_window,              // Time stamp for end of polling window
                    window_length,              // Total duration to wait before high speed polling
                    start_of_timeout_period,    // Time stamp used for pin change timeouts
                    fire_time,                  // Time stamp for when the echo pin goes from LOW to HIGH
                    echo_time,                  // Time stamp for when the echo pin goes from HIGH to LOW
                    t0;                         // Time to sleep before the high speed poller starts

    switch (p_state) {
        case 0: // idle, waiting on command
            return 0; // YIELD to other task

        case 1: // start pulse - SET the TRIGGER pin HIGH to start the pulse.
        case 4: 
            US_PRINT( F( "US state " ) );
            US_PRINTLN( p_state );
            if( p_state == 1 ) 
            {
            // State 1
                start_of_window = 0;    // Initalize time stamps
                end_of_window   = 0;    
                window_length   = 0;
                fire_time       = 0;
                echo_time       = 0; 
                t0              = 0;        
                measurment = {0, 0};    // reset the final output
            } else {
            // State 4
                fire_time = 0;
                echo_time = 0;
            }

            // trigger the pulse
            PORTB |= (1 << PB5);                // SET the TRIGGER pin HIGH
            start_of_timeout_period = TCNT1;    // Reset the timeout period

            // WAIT for the hold time to expire
            while( (uint16_t) ( TCNT1 - start_of_timeout_period ) < ULTRASONIC_TRIGGER_HOLD ) { }    
            PORTB  &=  ~(1 << PB5);             // SET the TRIGGER pin LOW
            start_of_timeout_period = TCNT1;    // Reset the timeout period
            
            p_state++; // advance to the next state
            // [[fallthrough]]
            return ULTRASONIC_TRIGGER_DEADBAND;
        case 2: // start measurement - monitor the echo pin for LOW to HIGH transision.
        case 5:
            US_PRINT( F( "US state " ) );
            US_PRINTLN( p_state );

            // This will only timeout with a hardware failue. I.E. echo pin never goes high
            while( (uint16_t)( TCNT1 - start_of_timeout_period ) < ULTRASONIC_TIMEOUT_PIN_CHANGE )
            {
                if (PINB & (1 << PB4) ) // check if the ECHO pin is HIGH
                {
                    US_PRINT( F( "US echo pin HIGH " ) );
                    USL_PRINTLN( (uint16_t)( TCNT1 - start_of_timeout_period ) / 2 );
                    fire_time = TCNT1;                  // STORE the moment the pin went high
                    start_of_timeout_period = TCNT1;    // Reset the timeout period
                    if (p_state == 2) {
                    // State 2
                        start_of_window = TCNT1;    // STORE the initial loop start time.
                        p_state = 3;                // advance to the next state.
                        US_PRINTLN( F( "US state 3" ) );
                        return ULTRASONIC_COARSE_RESOLUTION; // WAIT defined coarse resolution before polling again.
                    } else {
                    // State 5
                        p_state = 6; // advance to the next state.

                        // Then because we shifted the window foward, we need to widen it so cover the new width.
                        window_length += ULTRASONIC_WINDOW_START_ADJ;

                        // And finally, because we don't know the direction of travel, we have to assum the worst
                        // case, and account for a late echo
                        window_length += ULTRASONIC_WINDOW_END_ADJ;

                        // Handle the case where echo time can be less than our calculated start adjustment.
                        if ( (uint16_t)( end_of_window - start_of_window ) <= ULTRASONIC_WINDOW_START_ADJ ) {
                            goto jump_to_case_6; // Jumps cleanly to case 6 without sleeping
                        } else {
                            // Adjust the start time of the high speed polling routine.
                            // Because we do not know if we are moving foward or backwards, we will assume the worst
                            // case, and account for an earlier echo.
                            t0 = (uint16_t)( window_length - ULTRASONIC_WINDOW_START_ADJ );
                            return t0;  // sleep for the calculated time
                        }
                    }
                }
            };
           
            USL_PRINT( F( "US TIMEOUT " ) );
            USL_PRINTLN( p_state );
            measurment.status = STATUS::DONE | STATUS::TIMEOUT; // error flag
            p_state = 0; // Reset state machine
            return ULTRASONIC_COOLOFF_PERIOD; // Enforce delay before next measurment

        case 3: // Start Low Speed Polling. check for the HIGH/LOW transition on the ECHO pin
            US_PRINT( F( "." ) );
            if( !( PINB & ( 1 << PB4 ) ) ) // CHECK if the ECHO pin has went LOW
            {   
                // STORE the inaccurate duration the ECHO pin was HIGH. 
                // Only used for debug, compiler will optmize away
                echo_time = TCNT1 - fire_time; 
                window_length = end_of_window - start_of_window;
                USL_PRINT( F( "US3 echo (uS): ") );
                USL_PRINTLN( echo_time / 2 );
                p_state = 4; // advance to the next state.
                return ULTRASONIC_COOLOFF_PERIOD; // wait COOLOFF_PERIOD before firing another pulse to allow multiple echo to dissipate.
            }
            end_of_window = TCNT1; // STORE the current time.
            
            // If the echo has not returned within the time allowed, Set the timeout error flag.
            if( (uint16_t)( TCNT1 - start_of_timeout_period ) > ULTRASONIC_TIMEOUT_ECHO) {
                p_state = 0; // Reset state machine
                measurment.status = STATUS::DONE | STATUS::TIMEOUT; // error flag
                return ULTRASONIC_COOLOFF_PERIOD;
            }
            return ULTRASONIC_COARSE_RESOLUTION;

        case 6: // Start High Speed Polling, check for the HIGH/LOW transition on the ECHO pin
        jump_to_case_6: 
            US_PRINTLN( F( "US state 6" ) );
            while( (uint16_t)( TCNT1 - start_of_timeout_period ) < window_length )
            {
                if (!(PINB & (1 << PB4))) // CHECK if the ECHO pin has went LOW
                {
                    // Calculation how long the ECHO pin was HIGH.
                    echo_time = TCNT1 - fire_time;
                    echo_time /= 2;
                    measurment.distance = ((FixedPointReal_4)(echo_time)) * FP4_RAW(0.1715);
                    USL_PRINT( F( "US6 echo (uS):" ) );
                    USL_PRINTLN( echo_time );
                    USL_PRINT( F( "d:" ) );
                    USL_PRINT_FR4( measurment.distance );
                    USL_PRINTLN( F( "" ) );
                    measurment.status = STATUS::DONE;
                    p_state = 0; // Reset the state machine
                    return ULTRASONIC_COOLOFF_PERIOD; // YIELD to other task
                }
            };
            // The echo pin did not drop low during the expected window.
            // This is not a fatal error, but still an error. 
            measurment.status |= STATUS::LATE;              // Flag the condition
            window_length = ULTRASONIC_COARSE_RESOLUTION;   // Drop out of high resolution mode.
            start_of_timeout_period = TCNT1;
            
            if( (uint16_t)( TCNT1 - fire_time ) > ULTRASONIC_TIMEOUT_ECHO )
            {
                USL_PRINT( F( "US TIMEOUT 6" ) );
                p_state = 0; // Reset state machine
                measurment.status = STATUS::DONE | STATUS::TIMEOUT;
                return ULTRASONIC_COOLOFF_PERIOD; // YIELD to other task
            }
            return 0;   // YIELD to other task
        default:
            p_state = 0;
    }
    return 0;
}

void cUltraSonic_Handler::StartMeasurment()
{
    p_state = 1;
    measurment = {0,0};
}