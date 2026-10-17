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
    bool sign_bits_different[2];
    int16_t delta;

    // Verify enough time has passed defined by CAL_RAMP_CYCLE_TIME
    // Verify We are not locked into the final PWM values
    if(      ( (ticks - last_called) < CAL_RAMP_CYCLE_TIME ) 
        || ( ( pwm_left_current == pwm_left_target ) && ( pwm_right_current == pwm_right_target ) ) )
    {
        last_called = ticks;    // reset last called b/c no action is required
        return;
    }
    last_called += CAL_RAMP_CYCLE_TIME; // incrment last called so drift does not accumilate

    // check if the motor directions match between the current and requested commands
    sign_bits_different[0] = (pwm_left_current ^ pwm_left_target) & 0x8000;
    sign_bits_different[1] = (pwm_right_current ^ pwm_right_target) & 0x8000;
    bool any_sign_is_different = sign_bits_different[0] || sign_bits_different[1] ;

    // Left side speed ramp
    // If the LEFT motor is very close to zero.
    // ZERO the motor SET the direction and HOLD until both sides directions are correct.
    delta = pwm_left_target - pwm_left_current;
    if( ( abs( pwm_left_current ) <= delta )
        &&  any_sign_is_different )
    {
        pwm_left_current    = 0;
        if( pwm_left_target > 0 )
        {
            cTB6612::SetDirectionLeftFoward();
        } else {
            cTB6612::SetDirectionLeftBackward();
        }
    } else {
        if (delta > 0) 
        {
            pwm_left_current += (delta > CAL_RAMP_STEP) ? CAL_RAMP_STEP : delta;
        } else if (delta < 0) 
        {
            pwm_left_current += (delta < -CAL_RAMP_STEP) ? -CAL_RAMP_STEP : delta;
        }
    }

    // Right side speed ramp
    // If the RIGHT motor is very close to zero.
    // ZERO the motor SET the direction and HOLD until both sides directions are correct.
    delta = pwm_right_target - pwm_right_current;
    if( ( abs( pwm_right_current ) <= delta )
        &&  any_sign_is_different )    {
        pwm_right_current    = 0;
        if( pwm_right_target > 0 )
        {
            cTB6612::SetDirectionRightFoward();
        } else {
            cTB6612::SetDirectionRightBackward();
        }

    } else {
        if (delta > 0) 
        {
            pwm_right_current += (delta > CAL_RAMP_STEP) ? CAL_RAMP_STEP : delta;
        } else if (delta < 0) 
        {
            pwm_right_current += (delta < -CAL_RAMP_STEP) ? -CAL_RAMP_STEP : delta;
        }
    }
    // update current command once all the signs match.
    if( !any_sign_is_different )
    {
        current_command = command;  
    }
}