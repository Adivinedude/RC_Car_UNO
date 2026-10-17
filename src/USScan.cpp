#include "USScan.h"
#include "Command_Handler.h"
#include "Serial_Handler.h"
#include "LocationTracker.h"
#include "MapData.h"
#include "RANSAC.h"

uint16_t    cUSScan::p_servo_angle = 0;
uint16_t    cUSScan::p_scan_angle = 0;
uint8_t     cUSScan::p_state = 0;

void cUSScan::StartScan()
{
    if( !working() )
        p_state = 1;
}

bool cUSScan::working()
{
    return (p_state != 0 && cRansac::getState() );
}

uint32_t cUSScan::loop()
{
    switch( p_state )
    {
        case 0: // idle
            return YIELD_TO_OTHER_TASK(OBJ_MAPPER_POLLING_WAIT);

        case 1: // start scan
            p_scan_angle = 0; // reset to starting position
            
            for( uint8_t iter = 0; iter < MAP_DATA_SIZE_POINT_LIST; iter++)
            {
                cMapData::point_list[iter].active    = false;
                cMapData::point_list[iter].consumed  = false;
            }
            
            // Send servo to the start position (0 degrees)
            p_servo_angle = p_scan_angle;
            cSerial_Handler::N_5( 1, p_servo_angle, SRC_US_SCANNER );
            p_state++;
            
            return YIELD_TO_OTHER_TASK(OBJ_MAPPER_SERVO_WAIT);
            
        case 2:
            if( p_scan_angle > 180 ) // Exits after the 180 measurement finishes
            {
                p_state = 4;    
                return YIELD_TO_OTHER_TASK(0);
            }
            startMeasurement( p_scan_angle );
            p_scan_angle += 10; // incrment angle
            p_state = 3;
            break;
            
        case 3:
            // Wait for command completion (ReportUSMeasurement handles transition back to state 2)
            return YIELD_TO_OTHER_TASK(OBJ_MAPPER_SERVO_WAIT);
            
        case 4:
            // Send servo to center
            p_servo_angle = 90;
            cSerial_Handler::N_5( 1, p_servo_angle, SRC_US_SCANNER );
            p_state = 0; // Return idle state
            // start processing of the new data.
            cRansac::startProcessing();
            return YIELD_TO_OTHER_TASK(OBJ_MAPPER_POLLING_WAIT);
            
        default:
            p_state = 0;
    }
    return YIELD_TO_OTHER_TASK(OBJ_MAPPER_POLLING_WAIT);
}

void cUSScan::ReportUSMeasurement( FixedPointReal & d )
{
    int16_t angle = (int16_t)(cLocationTracker::getTheta() + p_servo_angle);
    OBJ_MAP_PRINT( F( " Report: " ) );
    OBJ_MAP_PRINT( angle );
    OBJ_MAP_PRINT( F( " : " ) );
    OBJ_MAP_PRINT_FR4( d );
    OBJ_MAP_PRINTLN( F( "" ) );
    
    if( p_state == 3 )
    {
        p_state = 2;
    } else {
        return;
    }
    // smallest measurment should be 40mm. a Zero represents a timeout condition.
    if( d <= FPR_RAW(1.0) )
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
        cMapData::point_list[iter].pos.x = (int16_t)( cLocationTracker::getX() + ( d * FixedPointReal::cos( angle ) ) );
        cMapData::point_list[iter].pos.y = (int16_t)( cLocationTracker::getY() + ( d * FixedPointReal::sin( angle ) ) );
        cMapData::point_list[iter].active = true; 
        
        OBJ_MAP_PRINT( iter );
        OBJ_MAP_PRINT( F( ": X: " ) );
        OBJ_MAP_PRINT( cMapData::point_list[iter].pos.x );
        OBJ_MAP_PRINT( F( " Y: " ) );
        OBJ_MAP_PRINTLN( cMapData::point_list[iter].pos.y );
        break;
    }
}

void cUSScan::startMeasurement( const uint16_t angle )
{
    p_servo_angle = angle;
    OBJ_MAP_PRINT( F( "startMeasurement: " ) );
    OBJ_MAP_PRINT( p_servo_angle );
    cSerial_Handler::N_5( 1, p_servo_angle, SRC_US_SCANNER );
    cSerial_Handler::N_21( 2, SRC_US_SCANNER );
}
