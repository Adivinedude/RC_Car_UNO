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
uint8_t             cCalibrated_Drive::p_current_command = 0;
FixedPointReal_4    cCalibrated_Drive::p_distance;
FixedPointReal_4    cCalibrated_Drive::p_speed;

FixedPointReal_4 cCalibrated_Drive::p_x;
FixedPointReal_4 cCalibrated_Drive::p_y;
int16_t          cCalibrated_Drive::p_theta = 0;
int16_t          cCalibrated_Drive::p_pwm_current[2] = {0,0};
int16_t          cCalibrated_Drive::p_pwm_target[2]  = {0,0};
uint32_t         cCalibrated_Drive::last_odom_ticks;   ///< Timestamp of last execution block

enum COMMAND_HANDLER_STATES 
{
    CH_IDLE         = 0,
    CH_PAUSE,
    CH_PROCESSING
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
    p_state = 0;    // Launch the command calculation process
}

uint32_t cCalibrated_Drive::state_machine()
{
// 1. Process instant control commands
    if( p_command <= DRIVE_RESUME )
    {
        switch( p_command )
        {
            case DRIVE_IDLE:
                return 0;   // Yield to other task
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
// 2. Process directional commands
        #ifndef CALIBRATE_ROBOT
            if( p_state < 10 )
            {
                return process_calculations();
            }
        #else
            p_pwm_current[0] = (uint8_t)p_distance; // calibration procedure
            p_pwm_current[1] = (uint8_t)p_speed;
            cmd_duration = 6000000UL; // Fallback: 3 seconds * 2,000,000 ticks/sec
            cmd_start_time = time_ticks;
            return 0;
        #endif
    }
// 3. Process speed ramp rate intervals
    process_command_changes();
    cTB6612::cmd(   p_current_command, 
                    (uint8_t)abs(p_pwm_current[0]), 
                    (uint8_t)abs(p_pwm_current[1]) 
                ); 

    update_odometry(); 
    return CAL_RAMP_RATE;    // wait before incrementing the speed ramp again.
}

void cCalibrated_Drive::process_command_changes()
{
    if(     p_pwm_current[0] == p_pwm_target[0] 
        &&  p_pwm_current[1] == p_pwm_target[1] )
    {
        return;
    } else {
        // Left side speed ramp
        int16_t delta = p_pwm_target[0] - p_pwm_current[0];
        if (delta > 0) 
        {
            p_pwm_current[0] += (delta > CAL_RAMP_STEP) ? CAL_RAMP_STEP : delta;
        } else if (delta < 0) 
        {
            p_pwm_current[0] += (delta < -CAL_RAMP_STEP) ? -CAL_RAMP_STEP : delta;
        }
        //right side speed ramp
        delta = p_pwm_target[1] - p_pwm_current[1];
        if (delta > 0) 
        {
            p_pwm_current[1] += (delta > CAL_RAMP_STEP) ? CAL_RAMP_STEP : delta;
        } else if (delta < 0) 
        {
            p_pwm_current[1] += (delta < -CAL_RAMP_STEP) ? -CAL_RAMP_STEP : delta;
        }

        // // check if the signs match, if they do we can safely change the command.
        // if(    ( p_pwm_current[0] ^ p_pwm_target[0] > 0 )
        //     && ( p_pwm_current[1] ^ p_pwm_target[1] > 0 ) )
        if(     ( ((uint8_t*) &p_pwm_target[0])[3] ^ ((uint8_t*)&p_pwm_current[0])[3]) & 0x80
            &&  ( ((uint8_t*) &p_pwm_target[1])[3] ^ ((uint8_t*)&p_pwm_current[1])[3]) & 0x80
        )
        {
            p_current_command = p_command;
        }
    }
}

uint32_t cCalibrated_Drive::process_calculations()
{
    static FixedPointReal_4 voltage[3];
    static uint16_t         p_inf_loop_breaker;

    switch( p_state )
    {        
        case 0:  // Start the analog conversion profile
            if( p_speed == 0 )
            { 
                p_state = 10;
                p_pwm_target[0] = 0;
                p_pwm_target[1] = 0;
                return 0;   // Yield to other task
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
                return 0;   // Yield to other task
            }
            DRIVE_PRINTLN( F( "CD state: 1" ) );
            
            voltage[0] = 0;
            voltage[1] = 0;
            voltage[2] = AnalogRead_Get();
            voltage[2] *= FP4_RAW(0.0082);
            p_inf_loop_breaker = 0; 
            p_state++;  
            return 0;   // Yield to other task   
        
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
            return 0;   // Yield to other task   

        case 3: // Determine Left side target profile parameters
            DRIVE_PRINTLN(  F( "CD state: 3" ) );
            DRIVE_PRINT(    F( "Battery: " ) );
            DRIVE_PRINT_FR4( voltage[2] );
            DRIVE_PRINTLN(  F("") );
            DRIVE_PRINT(    F( "\tSpeed request: ") );
            DRIVE_PRINT_FR4( p_speed );
            DRIVE_PRINTLN(  F("") );

            voltage[0] = Get_voltage_needed_for_speed( LEFT_WHEELS, p_speed);

            DRIVE_PRINT(    F( "\tleft_wheel v: " ) );
            DRIVE_PRINT_FR4( voltage[0] );
            DRIVE_PRINTLN(  F("") );
            
            if( voltage[0] > voltage[2] )
            {
                p_speed = Get_speed_produced_by_voltage( LEFT_WHEELS, voltage[2] );
                p_speed -= p_inf_loop_breaker;  
                p_inf_loop_breaker++;
                DRIVE_PRINT(    F( "\t\tleft speed: " ) );
                DRIVE_PRINT_FR4( p_speed );
                DRIVE_PRINTLN(  F("") );
                return 0;   // Yield to other task   
            }
            p_state++;  
            return 0;   // Yield to other task
        
        case 4: // Determine Right side target profile parameters
            DRIVE_PRINTLN( F( "CD state: 4" ) );

            voltage[1] = Get_voltage_needed_for_speed( RIGHT_WHEELS, p_speed);

            DRIVE_PRINT( F( "\tright_wheel v: " ) );
            DRIVE_PRINT_FR4( voltage[1] );
            DRIVE_PRINTLN( F("") );

            if( voltage[1] > voltage[2] )
            {
                p_speed = Get_speed_produced_by_voltage( RIGHT_WHEELS, voltage[2] );
                p_speed -= p_inf_loop_breaker; 
                p_inf_loop_breaker++;
                DRIVE_PRINT( F( "\tright speed: " ) );
                DRIVE_PRINT_FR4( p_speed );
                DRIVE_PRINTLN( F("") );
                p_state--;  // Bounce back to re-verify Left side parameters
                return 0;   // Yield to other task   
            }
            p_state++;  
            return 0;   // Yield to other task   

        case 5: // Process direct fast integer bits conversions
            DRIVE_PRINTLN( F( "CD state: 5" ) );
            p_pwm_target[0] = (uint8_t)((voltage[0].getRaw() * 255) / voltage[2].getRaw()); 
            p_state++;
            return 0;   // Yield to other task
        case 6:
            DRIVE_PRINTLN( F( "CD state: 6" ) );
            p_pwm_target[1] = (uint8_t)((voltage[1].getRaw() * 255) / voltage[2].getRaw());   
            p_state++;
            return 0;   // Yield to other task
        case 7:
            DRIVE_PRINTLN( F( "CD state: 7" ) );
            DRIVE_PRINT( F( "p_distance:" ) );
            DRIVE_PRINT_FR4( p_distance );
            DRIVE_PRINTLN( F("") );
            
            // Process distance commands. and protect from divide by zero.
            if( p_distance != 0 && p_speed.getRaw() > 0 )
            {
                // 1 second = 2,000,000 scheduler ticks (0.5us base).
                cmd_duration = ((uint64_t)p_distance.getRaw() * 2000000ULL) / p_speed.getRaw();
                cmd_start_time = time_ticks;
                
                DRIVE_PRINT( F( "cmd_duration ticks:" ) );
                DRIVE_PRINTLN( cmd_duration );
            }
            else
            {
                // process jog commands
                cmd_duration = 0;
                cmd_start_time = 0;
            }
            return 0;
        case 8:
            // give each p_pwm_target the proper sign (+/-)
            switch( p_command )
            {
                case DRIVE_RIGHT_BACKWARD:
                case DRIVE_LEFT_BACKWARD:
                case DRIVE_BACKWARD:
                    p_pwm_target[0] *= -1;
                    p_pwm_target[1] *= -1;
                    break;
                case DRIVE_LEFT_SPIN:
                    p_pwm_target[0] *= -1;
                    break;
                case DRIVE_RIGHT_SPIN:
                    p_pwm_target[1] *= -1;
                    break;
            }
            p_state++;
            return 0;
        case 9:
            DRIVE_PRINT( F( "CMD: " ) );
            DRIVE_PRINTX( p_command, HEX );
            DRIVE_PRINT( F( "  distance: " ) );
            DRIVE_PRINT_FR4( p_distance );
            DRIVE_PRINT( F( "  speed: " ) );
            DRIVE_PRINT_FR4( p_speed );
            DRIVE_PRINT( F( "  V0: " ) );
            DRIVE_PRINT_FR4( voltage[0] );
            DRIVE_PRINT( F( "  V1: " ) );
            DRIVE_PRINT_FR4( voltage[1] );
            DRIVE_PRINT( F( "  V2: " ) );
            DRIVE_PRINT_FR4( voltage[2] );
            DRIVE_PRINT( F( "  PWM0: " ) );
            DRIVE_PRINT( p_pwm_current[0] );
            DRIVE_PRINT( F( "  PWM1: " ) );
            DRIVE_PRINT( p_pwm_current[1] );
            DRIVE_PRINT( F( " start: " ) );
            DRIVE_PRINT( cmd_start_time );
            DRIVE_PRINT( F( "  duration: " ) );
            DRIVE_PRINTLN( cmd_duration );
            p_state++;
            return 0;
        default:
            DRIVE_PRINT( F( "CD default state: " ) );
            DRIVE_PRINTLN( p_state );
            break;                
    }
    return 0;
}

uint32_t cCalibrated_Drive::loop()
{
    uint32_t rt;
    rt = state_machine();

    // Check duration expirations inside tick windows
    if (cmd_start_time != 0 && (time_ticks - cmd_start_time) > cmd_duration)
    {
        // Force motor outputs to stop
        cmd(DRIVE_STOP);
        
        // Explicitly clear states so odometry updates pause cleanly
        p_pwm_current[0] = 0;
        p_pwm_current[1] = 0;
        p_state = 0;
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

void cCalibrated_Drive::resetPosition(FixedPointReal_4 x, FixedPointReal_4 y, int16_t theta) 
{
    p_x = x;
    p_y = y;
    while (theta >= 360) theta -= 360;
    while (theta < 0)    theta += 360;
    p_theta = theta;
    last_odom_ticks = time_ticks; // Sync starting tracking time
}

void cCalibrated_Drive::update_odometry() {
    // 1. Calculate time slice
    uint32_t current_ticks = time_ticks;
    uint32_t elapsed_ticks = current_ticks - last_odom_ticks;
    last_odom_ticks = current_ticks; 

    // 2. Early Exit: If the motors are at 0, we aren't moving.
    // This allows us to track movement even if the command is active, 
    // but stops calculations when the vehicle is stationary.
    if (p_pwm_current[0] == 0 && p_pwm_current[1] == 0) {
        return; 
    }

    FixedPointReal_4 dt = FixedPointReal_4(elapsed_ticks) / 2000000;

    // 2. Linear Scaling: Map current PWM directly to estimated base speed (mm/s)
    FixedPointReal_4 base_speed = 0;
    if (p_pwm_target[0] != 0) {
        base_speed = (p_speed * abs(p_pwm_current[0])) / abs(p_pwm_target[0]);
    }

    // Establish individual left and right speeds based on the base speed
    FixedPointReal_4 left_speed  = base_speed;
    FixedPointReal_4 right_speed = base_speed;

    // 3. Reflect the driver class's internal 1/2 speed ratios for tracking accuracy
    if (p_command == DRIVE_LEFT_TURN) {
        left_speed = left_speed / 2; // Driver drops left wheel to 1/2
    }
    else if (p_command == DRIVE_RIGHT_TURN) {
        right_speed = right_speed / 2; // Driver drops right wheel to 1/2
    }

    // Restore directional signs based on the current PWM tracking values
    if (p_pwm_current[0] < 0) left_speed  = left_speed * -1;
    if (p_pwm_current[1] < 0) right_speed = right_speed * -1;

    // 4. Track Orientation Changes (Spin Commands and Turning Arcs)
    if (p_command == DRIVE_LEFT_SPIN  || p_command == DRIVE_RIGHT_SPIN ||
        p_command == DRIVE_LEFT_TURN  || p_command == DRIVE_RIGHT_TURN) 
    {
        // FixedPointReal_4 deg_per_mm_factor = 180.0 / (3.14159265 * WHEEL_BASE_WIDTH_MM);
        // 180 / (3.14 * 120)   = 180 / 376.8 = 0.4777
        // 
        FixedPointReal_4 deg_per_mm_factor = FP4_RAW(180.0) / ( FP4_PI * WHEEL_BASE_WIDTH_MM);
        FixedPointReal_4 diff_speed        = right_speed - left_speed;
        FixedPointReal_4 delta_deg         = diff_speed * deg_per_mm_factor * dt;
        
        int32_t new_theta = (int32_t)p_theta + (int16_t)delta_deg;
        while (new_theta >= 360) new_theta -= 360;
        while (new_theta < 0)    new_theta += 360;
        p_theta = (int16_t)new_theta;
    } 

    // 5. Track Position Translations (Turns and Straight lines move the center point)
    if (p_command != DRIVE_LEFT_SPIN && p_command != DRIVE_RIGHT_SPIN) {
        FixedPointReal_4 avg_speed     = (left_speed + right_speed) / 2;
        FixedPointReal_4 distance_step = avg_speed * dt;

        FixedPointReal_4 move_x = distance_step * FixedPointReal_4::fixed_cos(p_theta);
        FixedPointReal_4 move_y = distance_step * FixedPointReal_4::fixed_sin(p_theta);

        p_x = p_x + move_x;
        p_y = p_y + move_y;
    }
}