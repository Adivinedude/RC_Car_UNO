#ifndef LOCATIONTRACKER_H
#define LOCATIONTRACKER_H

    #include "../config.h"
    #include <stdint.h>
    #include "FixedPointReal.h"

    class cLocationTracker
    {
        public:
            cLocationTracker() = delete;
            ~cLocationTracker();

            static void             setup();
            static uint32_t         loop();
            static void             flushSync(); // Kept public for the drive module handshake

            static FixedPointReal   getX()     { return p_x; }
            static FixedPointReal   getY()     { return p_y; }
            static int16_t          getTheta() { return p_theta; }
            static void             setX( FixedPointReal x ) { p_x = x; }
            static void             setY( FixedPointReal y ) { p_y = y; }
            static void             setTheta( int16_t t ) { p_theta = t; }
            
            static void             resetPosition( const FixedPointReal &x, const FixedPointReal &y, int16_t theta, uint32_t &ticks );

        private:
            // Consolidated Private Math Engine Pass
            static void             process_odometry( uint32_t ticks, uint32_t elapsed_ticks );

            static FixedPointReal p_x;                
            static FixedPointReal p_y;                
            static int16_t          p_theta;          
            static uint32_t         p_last_position_update;
    };

#endif // LOCATIONTRACKER_H
