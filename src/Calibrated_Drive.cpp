#include "..\config.h"
#include "Calibrated_Drive.h"

#include "LocationTracker.h"
#include "PWMRamp.h"
#include "MotorCalculator.h"

#include "TB6612.h"

extern uint32_t time_ticks;
uint32_t            cCalibrated_Drive::cmd_duration    = 0;
uint32_t            cCalibrated_Drive::cmd_start_time  = 0;
uint8_t             cCalibrated_Drive::p_state         = 0;
uint8_t             cCalibrated_Drive::p_command       = 0;
uint8_t             cCalibrated_Drive::p_current_command = 0;
FixedPointReal    cCalibrated_Drive::p_distance;
FixedPointReal    cCalibrated_Drive::p_speed;

int16_t             cCalibrated_Drive::p_pwm_left_current   = 0;
int16_t             cCalibrated_Drive::p_pwm_right_current  = 0;
int16_t             cCalibrated_Drive::p_pwm_left_target    = 0;
int16_t             cCalibrated_Drive::p_pwm_right_target   = 0;

void cCalibrated_Drive::setup()
{
    cTB6612::setup();
}

void cCalibrated_Drive::cmd( uint8_t command, FixedPointReal distance, FixedPointReal speed )
{
    p_command = command;
    p_distance = distance;
    p_speed = speed;
    p_state = 0;    // Launch the state machine
    //ToDo: Replace theta patch with with proper tracking
    switch( command )
    {
        case DRIVE_LEFT_SPIN:
            cLocationTracker::setTheta( cLocationTracker::getTheta() + (int16_t)distance );
            break;
        case DRIVE_RIGHT_SPIN:
            cLocationTracker::setTheta( cLocationTracker::getTheta() - (int16_t)distance );
    }
    // end of theta patch
}

uint32_t cCalibrated_Drive::loop()
{
    // // --- TEMPORARY DIAGNOSTIC PRINT ---
    // static uint32_t diagnostic_timer = 0;
    // if (time_ticks - diagnostic_timer > 2000000UL) // Triggers strictly once per second
    // {
    //     diagnostic_timer = time_ticks;
    //     Serial.print(F("[DIAGNOSTIC] CD Working: "));
    //     Serial.print(cCalibrated_Drive::working());
    //     Serial.print(F(" | p_state: 0x"));
    //     Serial.print(p_state, HEX);
    //     Serial.print(F(" | getCurrentCommand: 0x"));
    //     Serial.print(cCalibrated_Drive::getCurrentCommand(), HEX);
    //     Serial.print(F(" | cmd_start_time: "));
    //     Serial.println( cmd_start_time );
    // }

    uint32_t rt;
    rt = state_machine();

    // Check to see if the command's duration has expired.
    if (cmd_start_time != 0 && (time_ticks - cmd_start_time) > cmd_duration)
    {
        // 1. Force the location tracking task to integrate the final remaining ticks instantly
        // while the active cruise variables are still completely intact inside the registers.
        cLocationTracker::flushSync();

        // 2. Shut off the physical motor outputs
        cmd(DRIVE_STOP);
        
        // 3. Clear all telemetry tracking states safely
        p_pwm_left_current  = 0;
        p_pwm_right_current = 0;
        p_pwm_left_target   = 0;
        p_pwm_right_target  = 0;
        p_state             = 0;
    }
    return rt;
}

uint32_t cCalibrated_Drive::state_machine()
{
    uint32_t rt = 0;
// 1. Process instant control commands
    if( p_command <= DRIVE_RESUME )
    {
        switch( p_command )
        {
            case DRIVE_IDLE:
                rt =  0;   // YIELD to other task
                [[fallthrough]]; // If were idle, enter into a paused state;
            case DRIVE_PAUSE:
                // Safe tick deduction under the 0.5us scheduler clock
                cmd_duration -= (cmd_duration) ? time_ticks - cmd_start_time : 0;
                cmd_start_time = 0;
                break;
            case DRIVE_STOP:
                cmd_duration = 0;
                cmd_start_time = 0;
                // p_state = 0;        // <-- SAFE TO CLEAR NOW: Forces working() to false immediately
                // p_speed = 0;        // <-- CRITICAL PROTECTION: Prevents MotorCalculator re-triggering
                // p_distance = 0;     // <-- Clean out remaining leg properties
                break;
            case DRIVE_RESUME:
                cmd_start_time = time_ticks;
                p_command = p_current_command;
                break;
        }

    } else {  
// 2. Process directional commands
        #ifndef CALIBRATE_ROBOT
            if( p_state < DRIVE_EOL )
            {
                rt = cMotorCalculator::process_calculations( time_ticks, p_state, p_command, p_pwm_left_target, p_pwm_right_target, p_speed, p_distance, cmd_duration, cmd_start_time);
            }
        #else
            p_pwm_left_current = (uint8_t)p_distance; // calibration procedure
            p_pwm_right_current = (uint8_t)p_speed;
            cmd_duration = 6000000UL; // Fallback: 3 seconds * 2,000,000 ticks/sec
            cmd_start_time = time_ticks;
            return 0;
        #endif
    }
// 3. Process command changes with motor ramping and graceful direction switching.
    cPWMRamp::process_command_changes( time_ticks, p_command, p_current_command, p_pwm_left_current, p_pwm_right_current, p_pwm_left_target, p_pwm_right_target );

// 4. Process location tracking
    // cLocationTracker::update_position( time_ticks, p_current_command, p_pwm_left_current,   p_pwm_right_current,   p_pwm_left_target,    p_pwm_right_target, p_speed ); 
    // refactored into an independant task.

// 5. Send real command to the driver
    cTB6612::cmd(   p_current_command, 
                    (uint8_t)abs(p_pwm_left_current), 
                    (uint8_t)abs(p_pwm_right_current) 
                ); 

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

void cCalibrated_Drive::wait()
{
    while( working() )
    {
        loop();
    }
}