#ifndef PWMRAMP_H
#define PWMRAMP_H
    #include "../config.h"
    #include <stdint.h>
    class cPWMRamp
    {   public:
            // Speed and direction ramping, for smooth command transisions.
            static void process_command_changes(    const   uint32_t    &ticks,
                                                    const   uint8_t     &command,
                                                            uint8_t     &current_command,
                                                            int16_t     &pwm_left_current, 
                                                            int16_t     &pwm_right_current, 
                                                            int16_t     &pwm_left_target, 
                                                            int16_t     &pwm_right_target );  
    };

#endif