#include "../config.h"
#include "Serial_Handler.h"
#include "TB6612.h"
#include "Command_Handler.h"
#include "useful_functions.h"
#include "PollingScheduler.h"
#include "USScan.h"
#include "AutoPilot.h"
#include <avr/pgmspace.h> 

#ifdef RANDOM_IR_INPUT
    uint32_t random_input_timer = 0;
#endif

extern uint32_t led_color;

// FixedPointReal    cSerial_Handler::p_speed        = FPR_RAW(250);
// FixedPointReal    cSerial_Handler::p_distance     = FPR_RAW(300);
// bool                cSerial_Handler::p_selection    = 0;

uint8_t             cSerial_Handler::p_rx_buffer[64];
uint8_t             cSerial_Handler::p_buffer_head;
uint8_t             cSerial_Handler::p_state        = 0;
unsigned char*      cSerial_Handler::token_pointers[TOKEN_INDEX_SIZE];

void cSerial_Handler::setup()
{
    p_state = 0;
}

uint32_t cSerial_Handler::loop()
{
    
    uint8_t c;
    static uint16_t N;
    static uint16_t D1;
    static uint16_t D2;
    static uint16_t D3;
    static uint32_t timeout = 0;

    switch( p_state )
    {
        case 0: // clear Serial rx data buffer.
            SH_PRINTLN( F( "Stage 0" ) );
            p_buffer_head = 0;
            p_state++;
            timeout = 0;
            return YIELD_TO_OTHER_TASK(0);   
        case 1: // wait for first data
            if( Serial.available() )
            {
                timeout = time_ticks;
                c = Serial.read();
                // If this is the char we want, advance to the next state.
                if( c == '{' )
                {
                    SH_PRINTLN( F( "Stage 1" ) );
                    p_state++;
                    token_pointers[0] = 0;
                    token_pointers[1] = 0;
                    token_pointers[2] = 0;
                    token_pointers[3] = 0;
                    token_pointers[4] = 0;
                }
                return SERIAL_RECV_WAIT;    
            }
            return YIELD_TO_OTHER_TASK(SERIAL_POLL_WAIT);    

        case 2: // wait for last of the data, or buffer full error, or a timeout error
            if( time_ticks - timeout > SERIAL_TIMEOUT )
            {
                SH_PRINTLN( F("Timeout") );
                p_state = 0;
            }

            if( Serial.available() )
            {
                c = Serial.read();
                switch( c )
                {
                    case '}':
                        SH_PRINTLN( F( "Stage 2" ) );
                        #ifdef SERIAL_HANDLER_ECHO_COMMANDS
                            {
                                uint8_t temp = p_buffer_head;
                                for( ;p_buffer_head < RX_BUFFER_SIZE; p_buffer_head++)
                                {
                                    p_rx_buffer[p_buffer_head] = 0;
                                }
                                SH_PRINT( F( "{" ) );
                                PrintBuffer( p_rx_buffer, RX_BUFFER_SIZE);
                                SH_PRINT( F( "}" ) )
                                p_buffer_head = temp;
                            }
                        #endif
                        p_state++;
                        return YIELD_TO_OTHER_TASK(0);   
                    case 0x0A:  // remove line feeds from the stream.
                        break;
                    case ',':   // translate delimiters to null terminators
                        c = 0;
                        [[fallthrough]];
                    default:
                        p_rx_buffer[p_buffer_head] = c;
                        p_buffer_head++;                        
                }
                    
                if( p_buffer_head == RX_BUFFER_SIZE )
                {
                    SH_PRINTLN( F( "RX_FULL" ) );
                    p_state = 0;
                }
            }
            return YIELD_TO_OTHER_TASK(SERIAL_RECV_WAIT);

        case 3: // Set Token value pointers
            SH_PRINT( F( "Stage 3: buf size: " ) );
            SH_PRINTLN( p_buffer_head )
            token_pointers[T_ID] = (unsigned char*) memmem_P( p_rx_buffer, p_buffer_head,  F("\"H\":") , 4);
            if( token_pointers[T_ID] )
                token_pointers[T_ID] += 4;
            p_state++;
            return YIELD_TO_OTHER_TASK(0);   
        case 4:
            SH_PRINTLN( F( "Stage 4" ) );
            token_pointers[T_N] = (unsigned char*) memmem_P( p_rx_buffer, p_buffer_head, F("\"N\":"), 4);
            if( token_pointers[T_N] )
                token_pointers[T_N] += 4;
            p_state++;
            return YIELD_TO_OTHER_TASK(0);   
        case 5:  
            SH_PRINTLN( F( "Stage 5" ) );          
            token_pointers[T_D1] = (unsigned char*) memmem_P( p_rx_buffer, p_buffer_head, F("\"D1\":"), 5);
            if( token_pointers[T_D1] )
                token_pointers[T_D1] += 5;
            p_state++;
            return YIELD_TO_OTHER_TASK(0);   
        case 6:  
            SH_PRINTLN( F( "Stage 6" ) );          
            token_pointers[T_D2] = (unsigned char*) memmem_P( p_rx_buffer, p_buffer_head, F("\"D2\":"), 5);
            if( token_pointers[T_D2] )
                token_pointers[T_D2] += 5;
            p_state++;
            return YIELD_TO_OTHER_TASK(0);   
        case 7:  
            SH_PRINTLN( F( "Stage 7" ) );          
            token_pointers[T_D3] = (unsigned char*) memmem_P( p_rx_buffer, p_buffer_head, F("\"D3\":"), 5);
            if( token_pointers[T_D3] )
                token_pointers[T_D3] += 5;
            p_state++;
            return YIELD_TO_OTHER_TASK(0);   
        case 8:          
            SH_PRINTLN( F( "Stage 8" ) );

            if( token_pointers[T_N] == 0 )
            {   
                SH_PRINTLN( F( "ERROR Stage 8") );
                p_state = 0;
                return YIELD_TO_OTHER_TASK(0);   
            }
            myatoi( N,  token_pointers[T_N]  );
            SH_PRINTLN( N );
            myatoi( D1, token_pointers[T_D1] );
            SH_PRINTLN( D1 );
            myatoi( D2, token_pointers[T_D2] );
            SH_PRINTLN( D2 );
            myatoi( D3, token_pointers[T_D3] );
            SH_PRINTLN( D3 );
            p_state++;
            return YIELD_TO_OTHER_TASK(0);   
        case 9:
            SH_PRINTLN( F( "Stage 9:" ) );
            SH_PRINTLN( N );
            switch( N )
            {
                case 1: // Select the motor to set the rotation direction and speed.
                    N_1( D1, D2, D3 );  
                    break;
                case 2:
                    N_2();
                    break;
                case 3: // Set the direction and speed of the car
                    N_3( D1, D2 );      
                    break;
                case 4: // Set the speed of the left and right motors separately.
                    N_4( D1, D2 );      
                    break;
                case 5: // Select the angle of the servo motor.
                    N_5( D1, D2 );      
                    break;
                case 6: // Set the autopilot target location. D1=x, D2=y, D3=optional speed.
                    N_6( D1, D2, D3 );  
                    break;
                case 7: // Force the autopilot into idle state (abort).
                    N_7();
                    break;
                case 21: // Check whether an obstacle is detected.
                    N_21( D1 );
                    break;
                case 22: // Check the value of the infrared sensor
                    break;
                case 23: // Check if the car leaves the ground
                case 110: // Clear all the functions being executed, and do not enter the standby mode
                    send_ok();
                    break;
                case 100: // Clear all functions being executed
                    {
                        s_command_struct stop_pkt;
                        stop_pkt.cmd = DRIVE_STOP;
                        stop_pkt.source_id = SRC_SERIAL;
                        cCommand_Handler::push( stop_pkt );
                    }
                    break;
                case 101: // Switch the car mode
                    break;
                
                case 102: // Make the car move in a certain direction at the default maximum speed.
                    N_102( D1, D2 );    
                    break;
                case 104: // Adjust the tracking sensitivity of the car.
                    break;
                case 106: // Move the servo in a direction, left,right
                    N_106( D1 );
                    break;
                default:
                    Serial.println( F("unknown command" ) );

            }
            [[fallthrough]];
        default:
            p_state = 0;
    }
    return YIELD_TO_OTHER_TASK(0);   
}

void cSerial_Handler::PrintBuffer( const void* p, uint8_t length ) {
    const uint8_t* buffer = (const uint8_t*)p;
    uint8_t null_counter = 0;
    
    for (uint8_t i = 0; i < length; i++) 
    {
        #ifdef SERIAL_HANDLER_BUFFER_PRINT_FULL
            Serial.print( F( "[" ) );
            if (i < 10) 
                Serial.print( F( "0" ) ); 
            Serial.print( i );
            Serial.print( F( "] " ) );
            Serial.print( F( "Hex: 0x" ) );
            if (buffer[i] < 0x10) 
                Serial.print( F( "0" ) ); 
            Serial.print( buffer[i], HEX );
            Serial.print( F( "  Char: '" ) );
        #endif
        if (buffer[i] >= 32 && buffer[i] <= 126) 
        {
            Serial.print( (char) buffer[i] );
            null_counter = 0;
        } else {
            if( null_counter == 0 )
            {
                Serial.print( F( "." ) ); 
                null_counter++;
            }
        }
        #ifdef SERIAL_HANDLER_BUFFER_PRINT_FULL
            Serial.println( F( "'" ) );
        #endif
    }
    Serial.println( F( "" ) );
}

void cSerial_Handler::send_message( const __FlashStringHelper * s )
{
    if( token_pointers[T_ID] )
    {
        Serial.print( '{' );
        Serial.print( (char*) token_pointers[T_ID] );
        Serial.print( s );
        Serial.print( '}' );
    }    
}

void cSerial_Handler::send_message( const uint16_t m )
{
    Serial.print( F( "{" ) );
    Serial.print( m );
    Serial.print( F( "}" ) );
}

void cSerial_Handler::send_ok()
{
    send_message( F("_OK") );
}
// Select the motor to set the rotation direction and speed. Jog function ( distance = 0 ).
void cSerial_Handler::N_1( const uint16_t &D1, const uint16_t &D2, const uint16_t &D3 )
{
    s_command_struct s;
    s.source_id = SRC_SERIAL;
    s.drive.distance = FPR_RAW(0); // Set to 0 to act as immediate jog mode
    s.drive.speed = (uint32_t)D2 * 4;

    switch( D1 )
    {
        case 0:     // all motors
            s.cmd = (D3 == 2) ? DRIVE_BACKWARD : DRIVE_FORWARD;
            break;
        case 1:     // left motors
            s.cmd = (D3 == 2) ? DRIVE_LEFT_BACKWARD : DRIVE_LEFT_FOWARD;
            break;
        case 2:     // right motors
            s.cmd = (D3 == 2) ? DRIVE_RIGHT_BACKWARD : DRIVE_RIGHT_FOWARD;
            break;
        default:
            return;
    }
    cCommand_Handler::push(s);
}

void cSerial_Handler::N_2()
{
    cUSScan::StartScan();
}

// Set the direction and speed of the car.
void cSerial_Handler::N_3( const uint16_t &D1, const uint16_t &D2 )
{
    if( D1 >= 1 && D1 <= 4 )
    {
        s_command_struct s;
        s.cmd = ( D1 == 1 ? DRIVE_LEFT_SPIN : 0 ) | ( D1 == 2 ? DRIVE_RIGHT_SPIN : 0 )

              | ( D1 == 3 ? DRIVE_FORWARD    : 0 ) | ( D1 == 4 ? DRIVE_BACKWARD   : 0 );
        s.source_id = SRC_SERIAL;
        s.drive.distance = FPR_RAW(0);
        s.drive.speed = (uint32_t)D2 * 4;

        cCommand_Handler::push(s);
    }
}

// Set the speed of the left and right motors separately.
void cSerial_Handler::N_4( const uint16_t &D1, const uint16_t &D2 )
{
    led_color = 0x010000FF;
    s_command_struct s;
    s.source_id = SRC_SERIAL;
    s.drive.distance = FPR_RAW(0);

    s.cmd = DRIVE_LEFT_SPEED;
    s.drive.speed = (uint32_t)D1 * 4;
    cCommand_Handler::push(s);

    s.cmd = DRIVE_RIGHT_SPEED;
    s.drive.speed = (uint32_t)D2 * 4;
    cCommand_Handler::push(s);
}

// Select the angle of the servo motor. ( D2 is in degrees )
void cSerial_Handler::N_5( const uint16_t &D1, uint16_t &D2, const uint8_t &src)
{
    if (D2 > 180) 
    {
        D2 = 180;
    }
    s_command_struct s;
    s.cmd = CMD_SERVO_JOG;
    s.source_id = src;
    s.servo_angle.id = (uint8_t)D1;
    s.servo_angle.angle = (uint8_t)D2;
    cCommand_Handler::push(s);
}

// Set the autopilot target location. D1 = x (mm), D2 = y (mm), D3 = optional speed (mm/sec).
void cSerial_Handler::N_6( const uint16_t &D1, const uint16_t &D2, const uint16_t &D3 )
{
    FixedPointReal speed = ( D3 > 75 ) ? FixedPointReal( D3 ) : FixedPointReal( 75 );
    cAutoPilot::setTarget( (int16_t)D1, (int16_t)D2, speed );
}

// Force the autopilot into the idle state (abort).
void cSerial_Handler::N_7()
{
    cAutoPilot::abort();
    cSerial_Handler::send_ok();
}

// Check whether an obstacle is detected.
void cSerial_Handler::N_21(const uint16_t &D1, const uint8_t & src) 
{
    s_command_struct s;
    s.cmd = CMD_ULTRASONIC_CHECK;
    s.source_id = src;
    s.sensor.type = (uint8_t)D1;
    // Passes 1 (obstacle check) or 2 (raw tracking)
    cCommand_Handler::push(s);
}

// Make the car move in a certain direction at a certain speed
void cSerial_Handler::N_102( const uint16_t &D1, const uint16_t &D2 ) 
{
    s_command_struct s;
    s.source_id = SRC_SERIAL;
    s.drive.distance = FPR_RAW(0);

    SH_PRINTLN( F("") );
    SH_PRINT( D2 );

    s.drive.speed = (uint32_t)D2 * 4;

    SH_PRINT( F(":") );
    SH_PRINT_FR4( s.drive.speed );
    SH_PRINTLN( F("") );
    
    switch (D1) {
        case 1: s.cmd = DRIVE_FORWARD;          break;
        case 2: s.cmd = DRIVE_BACKWARD;         break;
        case 3: s.cmd = DRIVE_LEFT_SPIN;        break;
        case 4: s.cmd = DRIVE_RIGHT_SPIN;       break;
        case 5: s.cmd = DRIVE_LEFT_FOWARD;      break;
        case 6: s.cmd = DRIVE_LEFT_BACKWARD;    break;
        case 7: s.cmd = DRIVE_RIGHT_FOWARD;     break;
        case 8: s.cmd = DRIVE_RIGHT_BACKWARD;   break;
        default:
            led_color = 0x01FF0000;
            s.cmd = DRIVE_STOP;
            s.drive.speed = 0;
    }
    cCommand_Handler::push(s);
}

// Move the servo left or right by 45 degrees
void cSerial_Handler::N_106( const uint16_t &D1 ) {
    if( D1 == 3 || D1 == 4 )
    {
        s_command_struct s;
        s.cmd = CMD_SERVO_MOVE;
        s.source_id = SRC_SERIAL;
        s.servo_cmd.cmd = D1;
        cCommand_Handler::push(s); 
    }   
}