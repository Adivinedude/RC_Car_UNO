#include "object_mapper.h"
#include "Command_Handler.h"
#include "Serial_Handler.h"
#include "LocationTracker.h"

cObject_Mapper::sWAYPOINT_DATA  cObject_Mapper::point_list      [OBJ_MAPPER_SIZE_POINT_LIST]       = {};
cObject_Mapper::sOBJECT_DATA    cObject_Mapper::object_list     [OBJ_MAPPER_SIZE_OBJECT_LIST]      = {};
cObject_Mapper::sWAYPOINT_DATA  cObject_Mapper::waypoint_list   [OBJ_MAPPER_SIZE_WAYPOINT_LIST]    = {};
uint8_t cObject_Mapper::p_angle = 0;
uint8_t cObject_Mapper::p_state = 0;

uint32_t cObject_Mapper::loop()
{
    return 0;
}

void cObject_Mapper::ReportUSMeasurement( FixedPointReal_4 & d )
{
    int16_t angle = (int16_t)(cLocationTracker::getTheta() + p_angle);
    if( d == 0 )
    {
        return;
    }

    for( uint8_t iter = 0; iter < OBJ_MAPPER_SIZE_POINT_LIST; iter++)
    {
        if( point_list[iter].active )
        {
            continue;
        }
        point_list[iter].pos.x = (int16_t)( cLocationTracker::getX() + ( d * FixedPointReal_4::cos( angle ) ) );
        point_list[iter].pos.y = (int16_t)( cLocationTracker::getY() + ( d * FixedPointReal_4::sin( angle ) ) );
        point_list[iter].active = true;
    }
}

void cObject_Mapper::detectObject( uint16_t & angle )
{
    cSerial_Handler::N_5( 1, angle, SRC_OBJECTMAPPER );
    cSerial_Handler::N_21( 2, SRC_OBJECTMAPPER );
}