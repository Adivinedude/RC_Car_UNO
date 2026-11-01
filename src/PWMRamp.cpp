#include "PWMRamp.h"
#include "TB6612.h"
#ifndef abs
    #define abs(x) ((x)>0?(x):-(x))
#endif

void cPWMRamp::process_command_changes(     const   uint32_t    &ticks,
                                            const   uint8_t     &command,
                                                    uint8_t     &current_command,
                                                    int16_t     &pwm_left_current, 
                                                    int16_t     &pwm_right_current, 
                                                    int16_t     &pwm_left_target, 
                                                    int16_t     &pwm_right_target )
{
    static uint32_t last_called = 0;
    int16_t delta;

    // CRITICAL PAUSE INTERCEPTION:
    // If a pause is actively requested, instantly force active software tracking to 0.
    // This satisfies the condition that we must ramp up from zero when RESUME is called.
    switch( command )
    {
        case DRIVE_IDLE:
        case DRIVE_PAUSE:
        case DRIVE_STOP:
            pwm_left_current  = 0;
            pwm_right_current = 0;
            current_command   = command;
            last_called       = ticks; // Sync timing registers
            return;                    // Instantly exit; cTB6612 handles the hardware disable
    }

    // Verify enough time has passed defined by CAL_RAMP_CYCLE_TIME
    // Verify We are not locked into the final PWM values
    if(      ( (ticks - last_called) < CAL_RAMP_CYCLE_TIME ) 
        || ( ( pwm_left_current == pwm_left_target ) && ( pwm_right_current == pwm_right_target ) ) )
    {
        last_called = ticks;    // reset last called b/c no action is required
        return;
    }
    last_called += CAL_RAMP_CYCLE_TIME; // increment last called so drift does not accumulate

    // check if the motor directions match between the current and requested targets
    bool left_sign_different  = (pwm_left_current ^ pwm_left_target) & 0x8000;
    bool right_sign_different = (pwm_right_current ^ pwm_right_target) & 0x8000;
    bool any_sign_is_different = left_sign_different || right_sign_different;

    // LEFT SIDE SPEED & DIRECTION RAMP
    delta = pwm_left_target - pwm_left_current;
    
    // Boundary check: Catch if we are exactly at 0 (from pause) OR crossing 0 (mid-motion swap)
    if ((pwm_left_current == 0) || (any_sign_is_different && (abs(pwm_left_current) <= CAL_RAMP_STEP)))
    {
        pwm_left_current = 0;
        if (pwm_left_target > 0) {
            cTB6612::SetDirectionLeftFoward();
        } else if (pwm_left_target < 0) {
            cTB6612::SetDirectionLeftBackward();
        }
        delta = pwm_left_target; // Recalculate delta from 0 base
    }

    // Standard Ramping
    if (delta > 0) {
        pwm_left_current += (delta > CAL_RAMP_STEP) ? CAL_RAMP_STEP : delta;
    } else if (delta < 0) {
        pwm_left_current += (delta < -CAL_RAMP_STEP) ? -CAL_RAMP_STEP : delta;
    }


    // RIGHT SIDE SPEED & DIRECTION RAMP
    delta = pwm_right_target - pwm_right_current;
    
    // Boundary check: Catch if we are exactly at 0 (from pause) OR crossing 0 (mid-motion swap)
    if ((pwm_right_current == 0) || (any_sign_is_different && (abs(pwm_right_current) <= CAL_RAMP_STEP)))
    {
        pwm_right_current = 0;
        if (pwm_right_target > 0) {
            cTB6612::SetDirectionRightFoward();
        } else if (pwm_right_target < 0) {
            cTB6612::SetDirectionRightBackward();
        }
        delta = pwm_right_target; // Recalculate delta from 0 base
    }

    // Standard Ramping
    if (delta > 0) {
        pwm_right_current += (delta > CAL_RAMP_STEP) ? CAL_RAMP_STEP : delta;
    } else if (delta < 0) {
        pwm_right_current += (delta < -CAL_RAMP_STEP) ? -CAL_RAMP_STEP : delta;
    }


    // Update current command once all the signs match.
    if (pwm_left_current == 0 || pwm_right_current == 0)
    {
        current_command = command;
    }
    else if (!any_sign_is_different)
    {
        current_command = command;  
    }
}
