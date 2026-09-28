#include "..\config.h"
#include "Calibrated_Drive.h"
#include "useful_functions.h"
#include "Calibration_Data.h"
#include "PollingScheduler.h"
#include "HardwareSerial.h"

// Instantiate static memory slots
uint32_t            cCalibrated_Drive::cmd_duration    = 0;
uint32_t            cCalibrated_Drive::cmd_start_time  = 0;
uint8_t             cCalibrated_Drive::p_state         = 0;
uint8_t             cCalibrated_Drive::p_command       = 0;
FixedPointReal_4    cCalibrated_Drive::p_distance;
FixedPointReal_4    cCalibrated_Drive::p_speed;

enum COMMAND_HANDLER_STATES 
{
    CH_IDLE     = 0x00,
    CH_PAUSE    = 0x01
};

void cCalibrated_Drive::setup()
{
    cTB6612::setup();
}

void cCalibrated_Drive::cmd( uint8_t command, FixedPointReal_4 distance, FixedPointReal_4 speed )
{
    p_command = command;
    p_distance = distance;
    p_speed = speed;
}

uint32_t cCalibrated_Drive::state_machine()
{
    static FixedPointReal_4 voltage[3];
    static uint16_t         p_inf_loop_breaker;
    static uint8_t          p_pwm[2];

    // 1. Process instant control states that bypass calculations
    if( p_command <= DRIVE_RESUME ){
        switch( p_command )
        {
            case DRIVE_IDLE:
                return 0;
            case DRIVE_PAUSE:
                // Safe tick deduction under the 0.5us scheduler clock
                cmd_duration -= (cmd_duration) ? time_ticks - cmd_start_time : 0;
                cmd_start_time = 0;
                break;
            case DRIVE_STOP:
                cmd_duration = 0;
                cmd_start_time = 0;
                break;
            case DRIVE_RESUME:
                cmd_start_time = time_ticks;
                break;
        }
    } else {  
        // 2. Process directional commands sitting
        #ifndef CALIBRATE_ROBOT
            
            switch( p_state )
            {        
                case 0:  // Start the analog conversion profile
                    // FIXED BUG: Swapped assignment '=' to proper relational equality check '=='
                    if( p_speed == 0 )
                    { 
                        p_state = 10;
                        p_pwm[0] = 0;
                        p_pwm[1] = 0;
                        return 0;
                    }
                    DRIVE_PRINTLN( F( "CD state: 0" ) );
                    AnalogRead_Start( 3 );
                    p_state++;
                    // 104 microseconds = 208 scheduler ticks at 0.5us resolution
                    return 208; 
                break;

                case 1:  // Process and extract ADC conversion bits
                    if( AnalogRead_Busy() )
                    {
                        DRIVE_PRINTLN( F("ADC Sleep") );
                        return 0;   // Yield execution context back to system
                    }
                    DRIVE_PRINTLN( F( "CD state: 1" ) );
                    
                    voltage[0] = 0;
                    voltage[1] = 0;
                    voltage[2] = AnalogRead_Get() * FP4_RAW(0.0082);
                    p_inf_loop_breaker = 0; 
                    p_state++;  
                    return 0;   
                
                case 2: // Apply calibration offsets for spin maneuvers
                    DRIVE_PRINTLN( F( "CD state: 2" ) );
                    switch( p_command )
                    {
                        case DRIVE_RIGHT_SPIN:
                        case DRIVE_LEFT_SPIN:
                            if( p_speed < 125 )
                                p_speed = 125;

                            p_distance *= interpolateUniformTable(  p_speed, 
                                                                    Linear_Step_Spin_Offset, 
                                                                    Linear_Step_Spin_Slope,
                                                                    LINEAR_STEP_TABLE_SIZE, 
                                                                    SPIN_TABLE_START, 
                                                                    SPIN_TABLE_STEP);      
                    }
                    p_state++;  
                    return 0;   

                case 3: // Determine Left side target profile parameters
                    DRIVE_PRINTLN( F( "CD state: 3" ) );
                    DRIVE_PRINT( "Battery: " );
                    DRIVE_PRINT_FR4( voltage[2] );
                    DRIVE_PRINTLN( F("") );
                    DRIVE_PRINT( "\tSpeed request: ");
                    DRIVE_PRINT_FR4( p_speed );
                    DRIVE_PRINTLN( F("") );

                    voltage[0] = Get_voltage_needed_for_speed( LEFT_WHEELS, p_speed);

                    DRIVE_PRINT( "\tleft_wheel v: ");
                    DRIVE_PRINT_FR4( voltage[0] );
                    DRIVE_PRINTLN( F("") );
                    
                    if( voltage[0] > voltage[2] )
                    {
                        p_speed = Get_speed_produced_by_voltage( LEFT_WHEELS, voltage[2] );
                        p_speed -= p_inf_loop_breaker;  
                        p_inf_loop_breaker++;
                        DRIVE_PRINT( "\t\tleft speed: ");
                        DRIVE_PRINT_FR4( p_speed );
                        DRIVE_PRINTLN( F("") );
                        return 0;   
                    }
                    p_state++;  
                    return 0;
                
                case 4: // Determine Right side target profile parameters
                    DRIVE_PRINTLN( F( "CD state: 4" ) );

                    voltage[1] = Get_voltage_needed_for_speed( RIGHT_WHEELS, p_speed);

                    DRIVE_PRINT( "\tright_wheel v: ");
                    DRIVE_PRINT_FR4( voltage[1] );
                    DRIVE_PRINTLN( F("") );

                    if( voltage[1] > voltage[2] )
                    {
                        p_speed = Get_speed_produced_by_voltage( RIGHT_WHEELS, voltage[2] );
                        p_speed -= p_inf_loop_breaker; 
                        p_inf_loop_breaker++;
                        DRIVE_PRINT( "\tright speed: ");
                        DRIVE_PRINT_FR4( p_speed );
                        DRIVE_PRINTLN( F("") );
                        p_state--;  // Bounce back to re-verify Left side parameters
                        return 0;   
                    }
                    p_state++;  
                    return 0;   

                case 5: // Process direct fast integer bits conversions
                    DRIVE_PRINTLN( F( "CD state: 5" ) );
                    p_pwm[0] = (uint8_t)((voltage[0].getRaw() * 255) / voltage[2].getRaw()); 
                    p_state++;
                    return 0;
                case 6:
                    DRIVE_PRINTLN( F( "CD state: 6" ) );
                    p_pwm[1] = (uint8_t)((voltage[1].getRaw() * 255) / voltage[2].getRaw());   
                    p_state++;
                    return 0;
                case 7:
                    DRIVE_PRINTLN( F( "CD state: 7" ) );
                    DRIVE_PRINT( "p_distance:" );
                    DRIVE_PRINT_FR4( p_distance );
                    DRIVE_PRINTLN( F("") );
                    
                    // Division-by-zero protection added
                    if( p_distance != 0 && p_speed.getRaw() > 0 )
                    {
                        // 1 second = 2,000,000 scheduler ticks (0.5us base).
                        // Fixed math rules hold: (Distance_Raw * 2,000,000ULL) / Speed_Raw
                        cmd_duration = ((uint64_t)p_distance.getRaw() * 2000000ULL) / p_speed.getRaw();
                        cmd_start_time = time_ticks;
                        
                        DRIVE_PRINT( "cmd_duration ticks:" );
                        DRIVE_PRINTLN( cmd_duration );
                    }
                    else
                    {
                        cmd_duration = 0;
                        cmd_start_time = 0;
                    }
                    p_state++;
                    return 0;

                default:
                    DRIVE_PRINT( F( "CD default state: " ) );
                    DRIVE_PRINTLN( p_state );
                    break;                
            }
        #else
            p_pwm[0] = (uint8_t)p_distance;
            p_pwm[1] = (uint8_t)p_speed;
            cmd_duration = 6000000UL; // Fallback: 3 seconds * 2,000,000 ticks/sec
            cmd_start_time = time_ticks;
        #endif
    }

    // Direct H-Bridge silicon pinout load
    cTB6612::cmd( p_command, p_pwm[0], p_pwm[1] );    

    DRIVE_PRINT( "CMD: " );
    DRIVE_PRINTX( p_command, HEX );
    DRIVE_PRINT( "  distance: ");
    DRIVE_PRINT_FR4( p_distance );
    DRIVE_PRINT( "  speed: " );
    DRIVE_PRINT_FR4( p_speed );
    DRIVE_PRINT( "  V0: " );
    DRIVE_PRINT_FR4( voltage[0] );
    DRIVE_PRINT( "  V1: " );
    DRIVE_PRINT_FR4( voltage[1] );
    DRIVE_PRINT( "  V2: " );
    DRIVE_PRINT_FR4( voltage[2] );
    DRIVE_PRINT( "  PWM0: " );
    DRIVE_PRINT( p_pwm[0] );
    DRIVE_PRINT( "  PWM1: " );
    DRIVE_PRINT( p_pwm[1] );
    DRIVE_PRINT( " start: " );
    DRIVE_PRINT( cmd_start_time );
    DRIVE_PRINT( "  duration: ");
    DRIVE_PRINTLN( cmd_duration );

    p_state = 0;
    p_command = DRIVE_IDLE;
    return 0;
}

uint32_t cCalibrated_Drive::loop()
{
    uint32_t rt;
    rt = state_machine();

    // Check duration expirations inside tick windows
    if( cmd_start_time != 0 && (time_ticks - cmd_start_time) > cmd_duration )
    {
        cmd(DRIVE_STOP);
    }
    return rt;
}

#ifdef CAL_DRIVE_CMD_PRINT
    bool working_last_state = 0;
#endif

bool cCalibrated_Drive::working()
{
    #ifdef CAL_DRIVE_CMD_PRINT
        if( ( cmd_start_time != 0 ) != working_last_state )
        {
            DRIVE_PRINT( "w:" )
            DRIVE_PRINTLN( cmd_start_time != 0 );        
        }
        working_last_state = cmd_start_time != 0;
    #endif
    return cmd_start_time != 0 || p_state ;
}

void cCalibrated_Drive::wait(){
    while( working() )
    {
        loop();
    }
}

FixedPointReal_4 cCalibrated_Drive::Get_voltage_needed_for_speed(bool channel, FixedPointReal_4 speed) {
    switch (channel) {
        case LEFT_WHEELS:
            return interpolateUniformTable( speed, 
                                            Linear_Step_Speed_Voltage_Offset_Left, 
                                            Linear_Step_Speed_Voltage_Slope_Left, 
                                            LINEAR_STEP_TABLE_SIZE, 
                                            LINEAR_STEP_SPEED_X_START, 
                                            LINEAR_STEP_SPEED_X_STEP);
            break;
        case RIGHT_WHEELS:
            return interpolateUniformTable( speed, 
                                            Linear_Step_Speed_Voltage_Offset_Right, 
                                            Linear_Step_Speed_Voltage_Slope_Right, 
                                            LINEAR_STEP_TABLE_SIZE, 
                                            LINEAR_STEP_SPEED_X_START, 
                                            LINEAR_STEP_SPEED_X_STEP);
            break;
    }
}

FixedPointReal_4 cCalibrated_Drive::Get_speed_produced_by_voltage(bool channel, FixedPointReal_4 voltage) {
    switch (channel) {
        case LEFT_WHEELS: 
            return interpolateUniformTable( voltage, 
                                            Linear_Step_Voltage_Speed_Offset_Left, 
                                            Linear_Step_Voltage_Speed_Slope_Left, 
                                            LINEAR_STEP_TABLE_SIZE, 
                                            LINEAR_STEP_VOLTAGE_X_START, 
                                            LINEAR_STEP_VOLTAGE_X_STEP); 
            break;
        case RIGHT_WHEELS: 
            return interpolateUniformTable( voltage, 
                                            Linear_Step_Voltage_Speed_Offset_Right, 
                                            Linear_Step_Voltage_Speed_Slope_Right, 
                                            LINEAR_STEP_TABLE_SIZE, 
                                            LINEAR_STEP_VOLTAGE_X_START, 
                                            LINEAR_STEP_VOLTAGE_X_STEP); 
            break;
    }
}