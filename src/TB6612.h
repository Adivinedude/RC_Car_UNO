#ifndef TB6612_h
#define TB6612_h
    #include "../config.h"
    #include <avr/io.h> // Pulls in raw register addresses

    #ifdef DEBUG_TB6612
        #include "HardwareSerial.h"
    #endif

    #define LEFT_WHEELS false
    #define RIGHT_WHEELS true
    enum eDRIVE_COMMANDS 
    {
        DRIVE_IDLE = 0,
        DRIVE_STOP,
        DRIVE_PAUSE,
        DRIVE_RESUME,
        DRIVE_FORWARD, 
        DRIVE_BACKWARD,
        DRIVE_LEFT_SPIN,
        DRIVE_RIGHT_SPIN,

        DRIVE_LEFT_FOWARD,
        DRIVE_LEFT_BACKWARD,
        DRIVE_RIGHT_FOWARD,
        DRIVE_RIGHT_BACKWARD,

        DRIVE_LEFT_SPEED,
        DRIVE_RIGHT_SPEED,

        DRIVE_LEFT_TURN,
        DRIVE_RIGHT_TURN,
        DRIVE_EOL
    };

    struct cTB6612 {

        cTB6612() = delete;
        inline static void setup()
        { 
            TB_PRINTLN( F( "TBSETUP" ) );
            // PIN_STBY 3, PIN_PWMA 5, PIN_PWMB 6, PIN_AIN1 7, PIN_BIN1 8 set to OUTPUT
            DDRD |= ( (1<<PD3) | (1<<PD5) | (1<<PD6) | (1<<PD7) ); 
            DDRB |=   (1<<PB0);

            // 2. Enable BOTH COM0A1 (Pin 6) and COM0B1 (Pin 5) in Non-Inverting Fast PWM Mode
            TCCR0A = (1 << WGM01) | (1 << WGM00);

            // 3. Set the shared Prescaler to 64
            TCCR0B = (1 << CS01) | (1 << CS00);
            OCR0A = 0;
            OCR0B = 0;

            Stop();
        }

        inline static void SetSpeedLeft ( unsigned char speed )
        {
            TB_PRINT( F( "TBSetSL: " ) );
            TB_PRINTLN( speed );

            // analogWrite( PIN_PWMB, speed );
            // PIN_PWMB 6
            OCR0A = speed; // Pin 6 (PWMB)

            if (speed == 0) {
                // Drop pin immediately to bypass the 1-clock hardware Fast PWM spike
                TCCR0A &= ~(1 << COM0A1);
                PORTD  &= ~(1 << PD6);
            } else {
                // Re-attach timer cleanly to the output pin
                TCCR0A |= (1 << COM0A1);
            }
        }

        inline static void SetSpeedRight( unsigned char speed )
        {
            TB_PRINT( F( "TBSetSR: " ) );
            TB_PRINTLN( speed );

            // analogWrite( PIN_PWMA, speed );
            // PIN_PWMA 5
            OCR0B = speed; // Pin 5 (PWMA)

            if (speed == 0) {
                // Drop pin immediately to bypass the 1-clock hardware Fast PWM spike
                TCCR0A &= ~(1 << COM0B1);
                PORTD  &= ~(1 << PD5);
            } else {
                // Re-attach timer cleanly to the output pin
                TCCR0A |= (1 << COM0B1);
            }
        }
        inline static void SetDirectionLeftFoward()    { PORTB |= (1 << PB0);  /* Sets Pin 8 HIGH */    TB_PRINTLN( F( "TBSetDLF" ) ); }
        inline static void SetDirectionLeftBackward()  { PORTB &= ~(1 << PB0); /* Clears Pin 8 LOW */   TB_PRINTLN( F( "TBSetDLB" ) ); }
        inline static void SetDirectionRightFoward()   { PORTD |= (1 << PD7);  /* Sets Pin 7 HIGH */    TB_PRINTLN( F( "TBSetDRF" ) ); }
        inline static void SetDirectionRightBackward() { PORTD &= ~(1 << PD7); /* Clears Pin 7 LOW */   TB_PRINTLN( F( "TBSetDRB" ) ); }
        inline static void Start()
        {  
            TB_PRINTLN( F( "TBStart" ) );
            #ifndef DISABLE_DRIVE 
                PORTD |= (1<<PD3);    /* Sets Pin 3 HIGH */ 
            #endif
            Resume();
        }
        inline static void Stop()
        { 
            TB_PRINTLN( F( "TBStop" ) );
            PORTD &= ~(1<<PD3); /* SET Pin 3 LOW & stop PWMs*/
            Pause();  
        } 
        inline static void Pause()
        {
            TB_PRINTLN( F( "TBPause" ) );
            // Disconnect timers and force the PWM pins LOW
            TCCR0A &= ~( _BV(COM0A1) | _BV(COM0B1) ); 
            PORTD &= ~( _BV(PD5) | _BV(PD6) );
            // DDRD &= ~( _BV(PD5) | _BV(PD6) ); // set output pins as inputs
        }
        inline static void Resume()
        {
            TB_PRINTLN( F( "TBResume" ) );
            // Reconnect timers to immediately resume the previous analogWrite() speeds
            if (OCR0A > 0) {
                TCCR0A |= (1 << COM0A1);
            }
            if (OCR0B > 0) {
                TCCR0A |= (1 << COM0B1);
            }
        }
        void static cmd( unsigned char command, unsigned char PWM_L, unsigned char PWM_R )
        {
            //ToDo: optmize with a lookup table to function pointers.
            switch( command )
            {
                case DRIVE_FORWARD:
                    SetDirectionLeftFoward();
                    SetSpeedLeft( PWM_L );
                    SetDirectionRightFoward();
                    SetSpeedRight( PWM_R );
                    Start();
                    break;
                case DRIVE_BACKWARD:
                    SetDirectionLeftBackward();
                    SetSpeedLeft( PWM_L );
                    SetDirectionRightBackward();
                    SetSpeedRight( PWM_R );
                    Start();
                    break;
                case DRIVE_RIGHT_SPIN:
                    SetDirectionLeftFoward();
                    SetSpeedLeft( PWM_L );
                    SetDirectionRightBackward();
                    SetSpeedRight( PWM_R );
                    Start();
                    break;
                case DRIVE_LEFT_SPIN:
                    SetDirectionLeftBackward();
                    SetSpeedLeft( PWM_L );
                    SetDirectionRightFoward();
                    SetSpeedRight( PWM_R );
                    Start();
                    break; 
                case DRIVE_RESUME:
                    Resume();  
                    break;   
                case DRIVE_PAUSE:
                    Pause();
                    break;
                case DRIVE_LEFT_FOWARD:
                    SetDirectionLeftFoward();
                    SetSpeedLeft( PWM_L );
                    Start();
                    break;
                case DRIVE_LEFT_BACKWARD:
                    SetDirectionLeftBackward();
                    SetSpeedLeft( PWM_L );
                    Start();
                    break;
                case DRIVE_RIGHT_FOWARD:
                    SetDirectionRightFoward();
                    SetSpeedRight( PWM_R );
                    Start();
                    break;
                case DRIVE_RIGHT_BACKWARD:
                    SetDirectionRightBackward();
                    SetSpeedRight( PWM_R );
                    Start();
                    break;
                case DRIVE_LEFT_SPEED:
                    SetSpeedLeft( PWM_L );
                    Start();
                    break;
                case DRIVE_RIGHT_SPEED:
                    SetSpeedRight( PWM_R );
                    Start();
                    break;
                case DRIVE_LEFT_TURN:
                    SetSpeedLeft(  PWM_L / 2 );    // divide speed by 2
                    SetSpeedRight( PWM_R );
                    Start();
                    break;
                case DRIVE_RIGHT_TURN:
                    SetSpeedLeft(  PWM_L );
                    SetSpeedRight( PWM_R / 2 );    // divide speed by 2
                    Start();
                    break;
                default:
                    Stop(); 
            };
        }
    };
#endif