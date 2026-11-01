#ifndef CALIBRATED_DRIVE_H
#define CALIBRATED_DRIVE_H

    #include "FixedPointReal.h"
    #include "Command_Handler.h"
    
    class cCalibrated_Drive {
        public:
            cCalibrated_Drive() = delete;
            ~cCalibrated_Drive();
            static void setup();

            /* Executes a non-blocking drive command */
            static void cmd( unsigned char command, FixedPointReal distance = 0, FixedPointReal speed = 0 );

            /* Execute in main loop so non-blocking functions work */
            static uint32_t loop();

            /* Ask if driver is currently working on a command */
            static bool working();

            /* Perform a blocking wait. Function returns once current command finishes. */
            static void wait();

            // --- PUBLIC TELEMETRY INTERFACE GETTERS ---
            static int16_t        getLeftCurrentPWM()  { return p_pwm_left_current; }
            static int16_t        getRightCurrentPWM() { return p_pwm_right_current; }
            static int16_t        getLeftTargetPWM()   { return p_pwm_left_target; }
            static int16_t        getRightTargetPWM()  { return p_pwm_right_target; }
            static uint8_t        getCurrentCommand()  { return p_current_command; }
            static FixedPointReal getCommandSpeed()    { return p_speed; }

    #ifndef CALIBRATE_ROBOT
        private:
    #endif
            static uint32_t cmd_duration;               
            static uint32_t cmd_start_time;             
            static uint8_t  p_state;                    

            static uint8_t          p_command;          
            static uint8_t          p_current_command;  
            static FixedPointReal p_distance;         
            static FixedPointReal p_speed;            
            static int16_t          p_pwm_left_current;
            static int16_t          p_pwm_right_current;
            static int16_t          p_pwm_left_target;
            static int16_t          p_pwm_right_target;

            static uint32_t state_machine();            
    };

#endif // CALIBRATED_DRIVE_H
