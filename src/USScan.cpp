#include "USScan.h"
#include "Command_Handler.h"
#include "Serial_Handler.h"
#include "LocationTracker.h"
#include "MapData.h"
#include "RANSAC.h"

uint16_t    cUSScan::p_servo_angle = 0;
uint16_t    cUSScan::p_scan_angle = 0;
uint8_t     cUSScan::p_state = cUSScan::STATE_IDLE;

void cUSScan::StartScan()
{
    if( !working() )
    {
        SCAN_PRINTLN( F( "US Start scan" ) );
        p_state = STATE_INIT_SCAN;
        return;
    }
    SCAN_PRINTLN( F( "US Start scan failed" ) );
}

bool cUSScan::working()
{
    return (p_state != STATE_IDLE || cRansac::getState() != 0 );
}

uint32_t cUSScan::loop()
{
    switch( p_state )
    {
        case STATE_IDLE: // 0
            return YIELD_TO_OTHER_TASK(SCAN_POLLING_WAIT);

        case STATE_INIT_SCAN: // 1
            p_scan_angle = 0; // reset to starting position
            
            for( uint8_t iter = 0; iter < MAP_DATA_SIZE_POINT_LIST; iter++)
            {
                cMapData::point_list[iter].active    = false;
                cMapData::point_list[iter].consumed  = false;
            }
            
            // Send servo to the start position (0 degrees)
            p_servo_angle = p_scan_angle;
            cSerial_Handler::N_5( 1, p_servo_angle, SRC_US_SCANNER );
            p_state = STATE_MOVE_SERVO;
            
            return YIELD_TO_OTHER_TASK(SCAN_SERVO_INIT_WAIT);
            
        case STATE_MOVE_SERVO: // 2
            if( p_scan_angle > 180 ) // Exits after the 180 measurement finishes
            {
                p_state = STATE_PROCESS_DATA;    
                return YIELD_TO_OTHER_TASK(0);
            }
            
            p_servo_angle = p_scan_angle;
            SCAN_PRINT( F( "Moving Servo to angle: " ) );
            SCAN_PRINTLN( p_servo_angle );
            
            // Command the servo position change
            cSerial_Handler::N_5( 1, p_servo_angle, SRC_US_SCANNER );
            
            p_scan_angle += 10; // Increment angle tracking index for the *next* loop pass
            p_state = STATE_TRIGGER_PING;
            
            // Yield here to physically let the servo head rotate and stabilize
            return YIELD_TO_OTHER_TASK(SCAN_SERVO_WAIT);
            
        case STATE_TRIGGER_PING: // 3 (New State)
            SCAN_PRINT( F( "Triggering Ping at angle: " ) );
            SCAN_PRINTLN( p_servo_angle );
            
            // The transit window has completed; safely dispatch the ultrasonic check
            cSerial_Handler::N_21( 2, SRC_US_SCANNER );
            p_state = STATE_WAIT_FOR_PING;
            break;
            
        case STATE_WAIT_FOR_PING: // 4
            // Wait for command completion (ReportUSMeasurement handles transition back to STATE_MOVE_SERVO)
            return YIELD_TO_OTHER_TASK(SCAN_SERVO_WAIT);
            
        case STATE_PROCESS_DATA: // 5
            // Send servo back to standard center alignment
            p_servo_angle = 90;
            cSerial_Handler::N_5( 1, p_servo_angle, SRC_US_SCANNER );
            cRansac::startProcessing();
            p_state = STATE_IDLE; // Return to idle state
            return YIELD_TO_OTHER_TASK(SCAN_POLLING_WAIT);
            
        default:
            p_state = STATE_IDLE;
    }
    return YIELD_TO_OTHER_TASK(SCAN_POLLING_WAIT);
}

void cUSScan::ReportUSMeasurement( FixedPointReal & d )
{
    int16_t angle = (int16_t)(cLocationTracker::getTheta() + p_servo_angle - 90);
    SCAN_PRINT( F( " Report: " ) );
    SCAN_PRINT( angle );
    SCAN_PRINT( F( " : " ) );
    SCAN_PRINT( d.toMM() );
    SCAN_PRINTLN( F( "" ) );
    
    // Explicit safety hook targeting our incoming data state
    if( p_state == STATE_WAIT_FOR_PING )
    {
        p_state = STATE_MOVE_SERVO;
    } else {
        return;
    }
    
    // smallest measurment should be 40mm. a Zero represents a timeout condition.
    if( d <= FPR_RAW(0.001) || d >= FPR_RAW(SCAN_VALID_DISTANCE) )
    {
        return;
    }
    
    for( uint16_t iter = 0; iter < MAP_DATA_SIZE_POINT_LIST; iter++)
    {
        if( cMapData::point_list[iter].active )
        {
            continue;
        }
        
        // calculate CORRD for the point that was measured
        cMapData::point_list[iter].pos.x = ( cLocationTracker::getX() + ( d * FixedPointReal::cos( angle ) ) ).toMM();
        cMapData::point_list[iter].pos.y = ( cLocationTracker::getY() + ( d * FixedPointReal::sin( angle ) ) ).toMM();
        cMapData::point_list[iter].active = true; 
        POINTS_PRINT( F( "{Scan Point " ) );
        POINTS_PRINT( iter );
        POINTS_PRINT( F( ": D: ") );
        POINTS_PRINT_FPR( d );
        POINTS_PRINT( F( "  X: " ) );
        POINTS_PRINT( cMapData::point_list[iter].pos.x );
        POINTS_PRINT( F( " Y: " ) );
        POINTS_PRINT( cMapData::point_list[iter].pos.y );
        POINTS_PRINT( F( " a1: ") );
        POINTS_PRINT( cLocationTracker::getTheta() );
        POINTS_PRINT( F( " a2: " ) );
        POINTS_PRINT( p_servo_angle );
        POINTS_PRINTLN("}");
        break;
    }
}
