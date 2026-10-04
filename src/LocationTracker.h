#ifndef LOCATIONTRACKER_H
#define LOCATIONTRACKER_H
    #include "../config.h"
    #include <stdint.h>
    #include "FixedPointReal_4.h"

    class cLocationTracker
    {
        public:
            // Coordinate Tracking
            static FixedPointReal_4 getX()     { return p_x; }
            static FixedPointReal_4 getY()     { return p_y; }
            static int16_t          getTheta() { return p_theta; }
            static void             resetPosition( const FixedPointReal_4 &x, const FixedPointReal_4 &y, int16_t theta, uint32_t &ticks );
            static void             update_position(    const   uint32_t    ticks,
                                                        const   uint8_t     &current_command,
                                                        const   int16_t     &pwm_left_current, 
                                                        const   int16_t     &pwm_right_current,
                                                        const   int16_t     &pwm_left_target,  
                                                        const   int16_t     &pwm_right_target,
                                                        const   FixedPointReal_4 &speed
                                                        );

        private:
            // Fixed-point Location Tracking States
            static FixedPointReal_4 p_x;                // X coordinate in mm (Q16.16)
            static FixedPointReal_4 p_y;                // Y coordinate in mm (Q16.16)
            static int16_t          p_theta;            // Heading angle in degrees (0 to 359)
            static uint32_t         p_last_position_update;
    };

#endif