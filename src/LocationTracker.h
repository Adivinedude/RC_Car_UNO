#ifndef LOCATIONTRACKER_H
#define LOCATIONTRACKER_H
    #include "../config.h"
    #include <stdint.h>
    #include "FixedPointReal.h"

    class cLocationTracker
    {
        public:
            // Coordinate Tracking
            static FixedPointReal   getX()     { return p_x; }
            static FixedPointReal   getY()     { return p_y; }
            static int16_t          getTheta() { return p_theta; }
            static void             resetPosition( const FixedPointReal &x, const FixedPointReal &y, int16_t theta, uint32_t &ticks );
            static void             update_position(    const   uint32_t    ticks,
                                                        const   uint8_t     &current_command,
                                                        const   int16_t     &pwm_left_current, 
                                                        const   int16_t     &pwm_right_current,
                                                        const   int16_t     &pwm_left_target,  
                                                        const   int16_t     &pwm_right_target,
                                                        const   FixedPointReal &speed
                                                        );
            //ToDo: Replace theta patch with with proper tracking
            static void             setTheta( int16_t t ) { p_theta = t; }
            // End of theta patch

        private:
            // Fixed-point Location Tracking States
            static FixedPointReal p_x;                // X coordinate in meters (Q18.14)
            static FixedPointReal p_y;                // Y coordinate in meters (Q18.14)
            static int16_t          p_theta;          // Heading angle in degrees (0 to 359)
            static uint32_t         p_last_position_update;
    };

#endif