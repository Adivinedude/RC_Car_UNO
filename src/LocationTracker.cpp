#include "LocationTracker.h"
#include "TB6612.h"

FixedPointReal cLocationTracker::p_x = FPR_RAW(0);
FixedPointReal cLocationTracker::p_y = FPR_RAW(0);
int16_t          cLocationTracker::p_theta = 0;
uint32_t         cLocationTracker::p_last_position_update = 0;

void cLocationTracker::resetPosition(const FixedPointReal &x, const FixedPointReal &y, int16_t theta, uint32_t &ticks) 
{
    p_x = x;
    p_y = y;
    while (theta >= 360) theta -= 360;
    while (theta < 0)    theta += 360;
    p_theta = theta;
    p_last_position_update = ticks;
}

void cLocationTracker::update_position( const   uint32_t    ticks,
                                        const   uint8_t     &current_command,
                                        const   int16_t     &pwm_left_current, 
                                        const   int16_t     &pwm_right_current,
                                        const   int16_t     &pwm_left_target,  
                                        const   int16_t     &pwm_right_target,
                                        const   FixedPointReal &speed )
{
    static uint32_t     elapsed_ticks;
    static 
    FixedPointReal    dt,
                        left_speed,
                        right_speed;
    static uint8_t      update_position_state = 0;
    switch( update_position_state )
    {
        case 0:
            // 1.0  Calculate the elapse time
            elapsed_ticks = ticks - p_last_position_update;

            // 1.1  If the elapse time is less than 100ms, YIELD. 100ms = 200,000 ticks
            if( elapsed_ticks < 200000L )
            {
                break;
            }
            p_last_position_update = ticks;
        
            // 1.2  If the motors are at 0, we aren't moving. No need to continue calculating
            if (pwm_left_current == 0 && pwm_right_current == 0)
            {
                break; 
            }
            update_position_state++;
            break;
        case 1:
            // 2.0  Convert ticks into seconds.
            // BUG FIX dt = FixedPointReal(elapsed_ticks / 2000000L) ; // over run error
            dt = FixedPointReal( (int32_t)( ((int64_t)elapsed_ticks << 14) / 2000000LL ), true );  
                      
            // 2.1  Linear Scaling: Map current PWM directly to estimated base speed (mm/s)
            left_speed = 0;
            if (pwm_left_target != 0)
            {
                left_speed = (speed * abs(pwm_left_current)) / abs(pwm_left_target);
            }
            right_speed = 0;
            if (pwm_right_target != 0)
            {
                right_speed = (speed * abs(pwm_right_current)) / abs(pwm_right_target);
            }
            update_position_state++;
            break;
        case 2:
            // 3.0  Reflect the 1/2 speed ratios for turn commands
            switch(current_command)
            {
                case DRIVE_LEFT_FOWARD:     [[fallthrough]];
                case DRIVE_LEFT_BACKWARD:
                    left_speed = left_speed / 2; // Left wheel to 1/2
                    break;
                case DRIVE_RIGHT_FOWARD:    [[fallthrough]];
                case DRIVE_RIGHT_BACKWARD:
                    right_speed = right_speed / 2; // Right wheel to 1/2
                    break;
            }

            // 3.1  Restore directional signs based on the current PWM tracking values
            if (pwm_left_current < 0)
            {
                left_speed = left_speed * -1;
            }
            if (pwm_right_current < 0)
            {
                right_speed = right_speed * -1;
            }
            update_position_state++;
            break;
        case 3:
            // 4.0  Track Orientation Changes
            {
                int32_t             new_theta;
                FixedPointReal    diff_speed, 
                                    delta_deg;
                // constexpr float deg_per_mm_factor = 180.0 / ( 3.1416 * WHEEL_BASE_WIDTH_MM );
                constexpr FixedPointReal deg_per_mm_factor = FPR_RAW( 180.0 / ( 3.1416 * WHEEL_BASE_WIDTH_MM ) );

                // 180 / (3.1416 * 120)   = 180 / 376.8 = 0.4774
                //left spin  = 100:-100 |  200 * 0.1 * 0.4774 =  9.548
                //right spin = -100:100 | -200 * 0.1 * 0.4774 = -9.548
                diff_speed  = right_speed - left_speed;
                delta_deg   = diff_speed * dt * deg_per_mm_factor;
                
                new_theta = (int32_t)p_theta + (int16_t)delta_deg;
                while (new_theta >= 360) new_theta -= 360;
                while (new_theta < 0)    new_theta += 360;
                //ToDo: Replace theta patch with with proper tracking
                // p_theta = (int16_t)new_theta;
                // end of theta patch
            } 
            update_position_state++;
            break;
        case 4:
            // 5. Track Position Translations
            {
                FixedPointReal    avg_speed,
                                    distance_step,
                                    move_x,
                                    move_y;

                avg_speed     = (left_speed + right_speed) / 2;
                distance_step = (avg_speed * dt).toMeters();

                move_x = distance_step * FixedPointReal::cos(p_theta);
                move_y = distance_step * FixedPointReal::sin(p_theta);

                p_x = p_x + move_x;
                p_y = p_y + move_y;
            }
            [[fallthrough]]; // reset state machine to zero
        default:
            update_position_state = 0;
    }
}