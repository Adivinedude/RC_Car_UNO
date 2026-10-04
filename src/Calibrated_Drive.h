#ifndef CALIBRATED_DRIVE_H
#define CALIBRATED_DRIVE_H

    #include "FixedPointReal_4.h"
    
    class cCalibrated_Drive {
        public:
            cCalibrated_Drive() = delete;
            ~cCalibrated_Drive();
            static void setup();

            /*
            * Executes a non-blocking drive command
            * @param command The action to be executed
            * @param distance The number of MM to travel (or degrees for spin). Zero to jog until stopped
            * @param speed The maximum speed to travel in mm/sec. Speed is not guaranteed.
            */
            static void cmd( unsigned char command, FixedPointReal_4 distance = 0, FixedPointReal_4 speed = 0 );

            /*
            * Execute in main loop so non-blocking functions work
            * @return Number of scheduler ticks to sleep
            */
            static uint32_t loop();

            /*
            * Ask if driver is currently working on a command
            * @return true if a command is being executed.
            */
            static bool working();

            /*
            * Perform a blocking wait. Function will return once current command finishes. Jogs will return immedatly.
            */
            static void wait();

    #ifndef CALIBRATE_ROBOT
        private:
    #endif
            // Basic tracking data, 
            static uint32_t cmd_duration;               // Total time the command needs to run to reach it the distance requested in 0.5us ticks
            static uint32_t cmd_start_time;             // Start time of the last command.
            static uint8_t  p_state;                    // Current running state inside state machine

            static uint8_t          p_command;          // Current requested opcode parameter
            static uint8_t          p_current_command;  // Current running opcode parameter
            static FixedPointReal_4 p_distance;         // Requested distance or angle parameter
            static FixedPointReal_4 p_speed;            // Requested speed parameter
            static int16_t          p_pwm_left_current;
            static int16_t          p_pwm_right_current;
            static int16_t          p_pwm_left_target;
            static int16_t          p_pwm_right_target;

            static uint32_t state_machine();            // General non-blocking state machine
    };

#endif // CALIBRATED_DRIVE_H
