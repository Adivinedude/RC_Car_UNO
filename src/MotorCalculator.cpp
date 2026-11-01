#include "MotorCalculator.h"
#include "../config.h"
#include "TB6612.h"
#include "useful_functions.h"
#include "Calibration_Data.h"

FixedPointReal cMotorCalculator::Get_voltage_needed_for_speed(bool channel, FixedPointReal speed) {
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

FixedPointReal cMotorCalculator::Get_speed_produced_by_voltage(bool channel, FixedPointReal voltage) {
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

uint32_t cMotorCalculator::process_calculations(    const   uint32_t            &ticks,
                                                            uint8_t             &state, 
                                                            uint8_t             &command,
                                                            int16_t             &pwm_left_target,
                                                            int16_t             &pwm_right_target,
                                                            FixedPointReal    &speed,
                                                            FixedPointReal    &distance,
                                                            uint32_t            &duration,
                                                            uint32_t            &start_time )
{
    static FixedPointReal voltage[3];         // { < left motor voltage >, <right motor voltage>, <battery voltage> }
    static uint16_t  inf_loop_breaker;  

    switch( state )
    {        
        case 0:  
            if( speed == 0 )
            { 
                state = 10;
                pwm_left_target = 0;
                pwm_right_target = 0;
                return 0;   
            }
            DRIVE_PRINTLN( F( "CD state: 0" ) );
            AnalogRead_Start( 3 );
            state++;
            return 208; 
        break;

        case 1:  
            if( AnalogRead_Busy() )
            {
                DRIVE_PRINTLN( F("ADC Sleep, INCREASE sleep time of stage 0") );
                return 0;   
            }

            DRIVE_PRINTLN( F( "CD state: 1" ) );
            
            voltage[0] = 0;
            voltage[1] = 0;
            voltage[2] = AnalogRead_Get();  
            voltage[2] *= FPR_RAW(0.0082);  
            inf_loop_breaker = 0;         
            state++;
            return 0;   
        
        case 2: 
            DRIVE_PRINTLN( F( "CD state: 2" ) );
            switch( command )
            {
                case DRIVE_RIGHT_SPIN:
                case DRIVE_LEFT_SPIN:
                    if( speed < 125 )
                        speed = 125;

                    distance *= interpolateUniformTable(  speed, 
                                                            Linear_Step_Spin_Offset, 
                                                            Linear_Step_Spin_Slope,
                                                            LINEAR_STEP_TABLE_SIZE, 
                                                            SPIN_TABLE_START, 
                                                            SPIN_TABLE_STEP);      
            }
            state++;  
            return 0;   
        case 3: 
            DRIVE_PRINTLN(  F( "CD state: 3" ) );
            if(     command == DRIVE_LEFT_FOWARD
                 || command == DRIVE_LEFT_BACKWARD )
            {
                voltage[0] = Get_voltage_needed_for_speed( LEFT_WHEELS, speed / 2);
            } else {
                voltage[0] = Get_voltage_needed_for_speed( LEFT_WHEELS, speed);
            }

            if( voltage[0] > voltage[2] )
            {
                speed = Get_speed_produced_by_voltage( LEFT_WHEELS, voltage[2] );
                speed -= inf_loop_breaker;  
                inf_loop_breaker++;           
                return 0;   
            }
            state++;  
            return 0;   
        
        case 4: 
            DRIVE_PRINTLN( F( "CD state: 4" ) );
            if(     command == DRIVE_RIGHT_FOWARD
                 || command == DRIVE_RIGHT_BACKWARD )
            {
                voltage[1] = Get_voltage_needed_for_speed( RIGHT_WHEELS, speed / 2);
            } else {
                voltage[1] = Get_voltage_needed_for_speed( RIGHT_WHEELS, speed);
            }
            
            if( voltage[1] > voltage[2] )
            {
                speed = Get_speed_produced_by_voltage( RIGHT_WHEELS, voltage[2] );
                speed -= inf_loop_breaker;  
                inf_loop_breaker++;           
                state--;  
                return 0;   
            }
            state++;  
            return 0;   

        case 5: 
            DRIVE_PRINTLN( F( "CD state: 5" ) );
            pwm_left_target = (uint8_t)( ( voltage[0] * 255) / voltage[2] ); 
            state++;
            return 0;   
        case 6: 
            DRIVE_PRINTLN( F( "CD state: 6" ) );
            pwm_right_target = (uint8_t)( ( voltage[1] * 255 ) / voltage[2] );   
            state++;
            return 0;   
        case 7: 
            DRIVE_PRINTLN( F( "CD state: 7" ) );
            
            if( distance != 0 && speed > 0 )
            {
                // 1 second = 2,000,000 scheduler ticks (0.5us base).
                uint32_t base_duration = (uint32_t)( ((int64_t)distance.getRaw() * 2000000LL) / speed.getRaw() );
                
                // Compute the absolute maximum target PWM step height required
                int16_t max_pwm_target = (abs(pwm_left_target) > abs(pwm_right_target)) ? abs(pwm_left_target) : abs(pwm_right_target);
                
                // Calculate precise ramp ticks using dynamic macro variables
                uint32_t total_ramp_ticks = ((uint32_t)max_pwm_target / CAL_RAMP_STEP) * CAL_RAMP_CYCLE_TIME;
                
                // Add exactly half of the active ramping time budget to offset the triangle integration shortfall
                duration = base_duration + (total_ramp_ticks / 2);
                start_time = ticks;
                
                DRIVE_PRINT( F( "Adjusted duration ticks:" ) );
                DRIVE_PRINTLN( duration );
            }
            else
            {
                duration = 0;
                start_time = 0;
            }
            state++;
            return 0;   
        case 8:
            DRIVE_PRINTLN( F( "CD state: 8" ) );
            switch( command )
            {
                case DRIVE_BACKWARD:
                case DRIVE_LEFT_BACKWARD:
                case DRIVE_RIGHT_BACKWARD:
                    pwm_left_target *= -1;
                    pwm_right_target *= -1;
                    break;
                case DRIVE_LEFT_SPIN:
                    pwm_left_target *= -1;
                    break;
                case DRIVE_RIGHT_SPIN:
                    pwm_right_target *= -1;
                    break;
            }
            state++;
            return 0;   
        default:
            state++;
            break;                
    }
    return 0;
}
