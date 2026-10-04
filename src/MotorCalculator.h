#ifndef MOTORCALCULATOR_H
#define MOTORCALCULATOR_H
    #include "../config.h"
    #include "FixedPointReal_4.h"

    class cMotorCalculator
    {
        public:
            // Long pwm calculations broken into 100us chunks
            static uint32_t process_calculations(   const   uint32_t            &ticks,
                                                            uint8_t             &state, 
                                                            uint8_t             &command,
                                                            int16_t             &pwm_left_current, 
                                                            int16_t             &pwm_right_current, 
                                                            int16_t             &pwm_left_target,
                                                            int16_t             &pwm_right_target,
                                                            FixedPointReal_4    &speed,
                                                            FixedPointReal_4    &distance,
                                                            uint32_t            &duration,
                                                            uint32_t            &start_time );
        
        private:
            // Table loopup methods
            static FixedPointReal_4 Get_voltage_needed_for_speed(  bool channel, FixedPointReal_4 speed );
            static FixedPointReal_4 Get_speed_produced_by_voltage( bool channel, FixedPointReal_4 voltage );
    };

#endif