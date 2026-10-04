#include "MotorCalculator.h"

#include "TB6612.h"
#include "useful_functions.h"
#include "Calibration_Data.h"

FixedPointReal_4 cMotorCalculator::Get_voltage_needed_for_speed(bool channel, FixedPointReal_4 speed) {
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

FixedPointReal_4 cMotorCalculator::Get_speed_produced_by_voltage(bool channel, FixedPointReal_4 voltage) {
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
                                                            int16_t             &pwm_left_current, 
                                                            int16_t             &pwm_right_current, 
                                                            int16_t             &pwm_left_target,
                                                            int16_t             &pwm_right_target,
                                                            FixedPointReal_4    &speed,
                                                            FixedPointReal_4    &distance,
                                                            uint32_t            &duration,
                                                            uint32_t            &start_time )
{
    static FixedPointReal_4 voltage[3];         // { < left motor voltage >, <right motor voltage>, <battery voltage> }
    // Calibration tables are non linear, and it is possible for the two tables to disagree causing a infinate loop.
    // This is the lookup table tie breaker
    static uint16_t  inf_loop_breaker;  

    switch( state )
    {        
        case 0:  // Start the calculations by measuring the battery voltage.
            if( speed == 0 )
            { 
                state = 10;
                pwm_left_target = 0;
                pwm_right_target = 0;
                return 0;   // YIELD to other task
            }
            DRIVE_PRINTLN( F( "CD state: 0" ) );
            AnalogRead_Start( 3 );
            state++;
            // 104 microseconds = 208 scheduler ticks at 0.5us resolution are required to complete the ADC conversion.
            return 208; 
        break;

        case 1:  // Check if the ADC has finished measuring the battery.
            if( AnalogRead_Busy() )
            {
                DRIVE_PRINTLN( F("ADC Sleep, INCREASE sleep time of stage 0") );
                return 0;   // YIELD to other task
            }

            DRIVE_PRINTLN( F( "CD state: 1" ) );
            
            voltage[0] = 0;
            voltage[1] = 0;
            voltage[2] = AnalogRead_Get();  // store the raw ADC battery measurment
            voltage[2] *= FP4_RAW(0.0082);  // Multiply the measurment by a coefficient to get the battery voltage.
            inf_loop_breaker = 0;         // Reset the lookup table tie breaker
            state++;
            return 0;   // YIELD to other task   
        
        case 2: // Apply calibration offsets for spin maneuvers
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
            return 0;   // YIELD to other task   

        case 3: // (Left Side) Find the voltage to send to the motor.
            DRIVE_PRINTLN(  F( "CD state: 3" ) );
            DRIVE_PRINT(    F( "Battery: " ) );
            DRIVE_PRINT_FR4( voltage[2] );
            DRIVE_PRINTLN(  F("") );
            DRIVE_PRINT(    F( "\tSpeed request: ") );
            DRIVE_PRINT_FR4( speed );
            DRIVE_PRINTLN(  F("") );
            // Lookup the voltage needed for that speed
            if(     command == DRIVE_LEFT_FOWARD
                 || command == DRIVE_LEFT_BACKWARD )
            {
                voltage[0] = Get_voltage_needed_for_speed( LEFT_WHEELS, speed / 2);
            } else {
                voltage[0] = Get_voltage_needed_for_speed( LEFT_WHEELS, speed);
            }

            DRIVE_PRINT(    F( "\tleft_wheel v: " ) );
            DRIVE_PRINT_FR4( voltage[0] );
            DRIVE_PRINTLN(  F("") );
            // Is the voltage needed more than the battery voltage?
            if( voltage[0] > voltage[2] )
            {
                // Whats the maxium speed we can get from the available battery voltage?
                speed = Get_speed_produced_by_voltage( LEFT_WHEELS, voltage[2] );
                speed -= inf_loop_breaker;  // apply the lookup table tie breaker
                inf_loop_breaker++;           // increment the tie breaker
                DRIVE_PRINT(    F( "\t\tleft speed: " ) );
                DRIVE_PRINT_FR4( speed );
                DRIVE_PRINTLN(  F("") );
                return 0;   // YIELD to other task   
            }
            state++;  
            return 0;   // YIELD to other task
        
        case 4: // (Right Side) Find the voltage to send to the motor.
            DRIVE_PRINTLN( F( "CD state: 4" ) );
            // Lookup the voltage needed for that 
            if(     command == DRIVE_RIGHT_FOWARD
                 || command == DRIVE_RIGHT_BACKWARD )
            {
                voltage[1] = Get_voltage_needed_for_speed( RIGHT_WHEELS, speed / 2);
            } else {
                voltage[1] = Get_voltage_needed_for_speed( RIGHT_WHEELS, speed);
            }
            
            DRIVE_PRINT( F( "\tright_wheel v: " ) );
            DRIVE_PRINT_FR4( voltage[1] );
            DRIVE_PRINTLN( F("") );
            // Is the voltage needed more than the battery voltage?
            if( voltage[1] > voltage[2] )
            {
                // Whats the maxium speed we can get from the available battery voltage?
                speed = Get_speed_produced_by_voltage( RIGHT_WHEELS, voltage[2] );
                speed -= inf_loop_breaker;  // apply the lookup table tie breaker
                inf_loop_breaker++;           // increment the tie breaker
                DRIVE_PRINT( F( "\tright speed: " ) );
                DRIVE_PRINT_FR4( speed );
                DRIVE_PRINTLN( F("") );
                state--;  // Bounce back to re calculate Left side parameters
                return 0;   // YIELD to other task   
            }
            state++;  
            return 0;   // YIELD to other task   

        case 5: // (Left side) Convert motor voltages into PWM duty cycles based on current battery level.
            DRIVE_PRINTLN( F( "CD state: 5" ) );
            pwm_left_target = (uint8_t)( ( voltage[0] * 255) / voltage[2] ); 
            state++;
            return 0;   // YIELD to other task
        case 6: // (Right side) Convert motor voltages into PWM duty cycles based on current battery level.
            DRIVE_PRINTLN( F( "CD state: 6" ) );
            pwm_right_target = (uint8_t)( ( voltage[1] * 255 ) / voltage[2] );   
            state++;
            return 0;   // YIELD to other task
        case 7: //  Calculate the duration at this speed to get the requested distance.
            DRIVE_PRINTLN( F( "CD state: 7" ) );
            DRIVE_PRINT( F( "distance:" ) );
            DRIVE_PRINT_FR4( distance );
            DRIVE_PRINTLN( F("") );
            
            // Process distance request and protect from divide by zero.
            if( distance != 0 && speed > 0 )
            {
                // 1 second = 2,000,000 scheduler ticks (0.5us base).
                duration = (uint32_t)( ( distance * 2000000 ) / speed );
                start_time = ticks;
                
                DRIVE_PRINT( F( "duration ticks:" ) );
                DRIVE_PRINTLN( duration );
            }
            // when no distance is given, treat request as a jog command
            else
            {
                duration = 0;
                start_time = 0;
            }
            return 0;   // YIELD to other task
        case 8:
            // give each pwm_target the proper sign (+/-) based on the new request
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
            return 0;   // YIELD to other task
        #ifdef CAL_DRIVE_CMD_PRINT
            case 9: // Debug output
                DRIVE_PRINT( F( "CMD: " ) );
                DRIVE_PRINTX( command, HEX );
                DRIVE_PRINT( F( "  distance: " ) );
                DRIVE_PRINT_FR4( distance );
                DRIVE_PRINT( F( "  speed: " ) );
                DRIVE_PRINT_FR4( speed );
                DRIVE_PRINT( F( "  V0: " ) );
                DRIVE_PRINT_FR4( voltage[0] );
                DRIVE_PRINT( F( "  V1: " ) );
                DRIVE_PRINT_FR4( voltage[1] );
                DRIVE_PRINT( F( "  V2: " ) );
                DRIVE_PRINT_FR4( voltage[2] );
                DRIVE_PRINT( F( "  PWM0: " ) );
                DRIVE_PRINT( pwm_left_target );
                DRIVE_PRINT( F( "  PWM1: " ) );
                DRIVE_PRINT( pwm_right_target );
                DRIVE_PRINT( F( " start: " ) );
                DRIVE_PRINT( start_time );
                DRIVE_PRINT( F( "  duration: " ) );
                DRIVE_PRINTLN( duration );
                state++;
                return 0;
            #endif
        default:
            DRIVE_PRINT( F( "CD default state: " ) );
            DRIVE_PRINTLN( state );
            state++;
            break;                
    }
    return 0;
}