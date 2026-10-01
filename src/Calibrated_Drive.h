#ifndef CALIBRATED_DRIVE_H
#define CALIBRATED_DRIVE_H

    #include "TB6612.h"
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

            // Coordinate Tracking
            static FixedPointReal_4 getX()     { return p_x; }
            static FixedPointReal_4 getY()     { return p_y; }
            static int16_t          getTheta() { return p_theta; }
            static void             resetPosition(FixedPointReal_4 x, FixedPointReal_4 y, int16_t theta = 0);

    #ifndef CALIBRATE_ROBOT
        private:
    #endif
            // Declare friend linkage so cNavigation can inspect parameters asynchronously
            friend class cNavigation;

            // Basic tracking data, 
            static uint32_t cmd_duration;               // Total time the command needs to run to reach it the distance requested in 0.5us ticks
            static uint32_t cmd_start_time;             // Start time of the last command.
            static uint8_t  p_state;                    // Current running state inside state machine

            static uint8_t          p_command;          // Current requested opcode parameter
            static uint8_t          p_current_command;  // Current running opcode parameter
            static FixedPointReal_4 p_distance;         // Requested distance or angle parameter
            static FixedPointReal_4 p_speed;            // Computed speed limit tracking variable

            static uint32_t state_machine();            // General non-blocking state machine
            static uint32_t process_calculations();     // Long pwm calculations broken into 100us chunks
            static void     process_command_changes();  // Speed and direction ramping, for smooth command transisions.

            static FixedPointReal_4 Get_voltage_needed_for_speed( bool channel, FixedPointReal_4 speed );
            static FixedPointReal_4 Get_speed_produced_by_voltage( bool channel, FixedPointReal_4 voltage );

            // Fixed-point Odometry Tracking States
            static FixedPointReal_4 p_x;                // X coordinate in mm (Q16.16)
            static FixedPointReal_4 p_y;                // Y coordinate in mm (Q16.16)
            static int16_t          p_theta;            // Heading angle in degrees (0 to 359)
            static int16_t          p_pwm_current[2];
            static int16_t          p_pwm_target[2];
            static uint32_t         last_odom_ticks;    // Timestamp of last execution block

            static void update_odometry();

    };

#endif // CALIBRATED_DRIVE_H
