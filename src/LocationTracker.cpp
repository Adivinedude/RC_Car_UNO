#include "LocationTracker.h"
#include "TB6612.h"
#include "Calibrated_Drive.h" 
#include "useful_functions.h"

#ifndef abs
    #define abs(x) ((x)>0?(x):-(x))
#endif

extern uint32_t time_ticks;

FixedPointReal cLocationTracker::p_x = FPR_RAW(0);
FixedPointReal cLocationTracker::p_y = FPR_RAW(0);
int16_t          cLocationTracker::p_theta = 0;
uint32_t         cLocationTracker::p_last_position_update = 0;

cLocationTracker::~cLocationTracker() {}

void cLocationTracker::setup()
{
    p_x = FPR_RAW(0);
    p_y = FPR_RAW(0);
    p_theta = 0;
    p_last_position_update = time_ticks;
}

void cLocationTracker::resetPosition(const FixedPointReal &x, const FixedPointReal &y, int16_t theta, uint32_t &ticks) 
{
    p_x = x;
    p_y = y;
    while (theta >= 360) theta -= 360;
    while (theta < 0)    theta += 360;
    p_theta = theta;
    p_last_position_update = ticks;
}

uint32_t cLocationTracker::loop()
{
    uint32_t ticks = time_ticks;
    uint32_t elapsed_ticks = ticks - p_last_position_update;

    // Normal execution interval gate
    if (elapsed_ticks < 200000L)
    {
        return YIELD_TO_OTHER_TASK( (200000L - elapsed_ticks) );
    }

    process_odometry(ticks, elapsed_ticks);
    return YIELD_TO_OTHER_TASK(200000L);
}

void cLocationTracker::flushSync()
{
    uint32_t ticks = time_ticks;
    uint32_t elapsed_ticks = ticks - p_last_position_update;

    // Safeguard against executing multiple times on the same clock tick
    if (elapsed_ticks == 0)
    {
        return;
    }

    process_odometry(ticks, elapsed_ticks);
}

void cLocationTracker::process_odometry(uint32_t ticks, uint32_t elapsed_ticks)
{
    p_last_position_update = ticks;

    int16_t pwm_left_current   = cCalibrated_Drive::getLeftCurrentPWM();
    int16_t pwm_right_current  = cCalibrated_Drive::getRightCurrentPWM();
    int16_t pwm_left_target    = cCalibrated_Drive::getLeftTargetPWM();
    int16_t pwm_right_target   = cCalibrated_Drive::getRightTargetPWM();
    uint8_t current_command    = cCalibrated_Drive::getCurrentCommand();
    FixedPointReal speed       = cCalibrated_Drive::getCommandSpeed();

    // Fast exit if wheels are entirely stationary
    if (pwm_left_current == 0 && pwm_right_current == 0)
    {
        return;
    }

    FixedPointReal dt = FixedPointReal( (int32_t)( ((int64_t)elapsed_ticks << 14) / 2000000LL ), true );  
              
    FixedPointReal left_speed = 0;
    if (pwm_left_target != 0)
    {
        left_speed = (speed * abs(pwm_left_current)) / abs(pwm_left_target);
    }
    FixedPointReal right_speed = 0;
    if (pwm_right_target != 0)
    {
        right_speed = (speed * abs(pwm_right_current)) / abs(pwm_right_target);
    }

    switch(current_command)
    {
        case DRIVE_LEFT_FOWARD:     [[fallthrough]];
        case DRIVE_LEFT_BACKWARD:   left_speed = left_speed / 2;   break;
        case DRIVE_RIGHT_FOWARD:    [[fallthrough]];
        case DRIVE_RIGHT_BACKWARD:  right_speed = right_speed / 2; break;
    }

    if (pwm_left_current < 0)   left_speed = left_speed * -1;
    if (pwm_right_current < 0)  right_speed = right_speed * -1;

    // Angle tracking
    {
        int32_t             new_theta;
        FixedPointReal    diff_speed, delta_deg;
        constexpr FixedPointReal deg_per_mm_factor = FPR_RAW( 180.0 / ( 3.1416 * WHEEL_BASE_WIDTH_MM ) );

        diff_speed  = right_speed - left_speed;
        delta_deg   = diff_speed * dt * deg_per_mm_factor;
        
        new_theta = (int32_t)p_theta + (int16_t)delta_deg;
        while (new_theta >= 360) new_theta -= 360;
        while (new_theta < 0)    new_theta += 360;
    } 

    // Position coordinate tracking
    {
        FixedPointReal    avg_speed, distance_step, move_x, move_y;

        avg_speed     = (left_speed + right_speed) / 2;
        distance_step = (avg_speed * dt).toMeters();

        move_x = distance_step * FixedPointReal::cos(p_theta);
        move_y = distance_step * FixedPointReal::sin(p_theta);

        p_x = p_x + move_x;
        p_y = p_y + move_y;
    }
}
