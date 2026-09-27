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
            * @param distance The number of MM to travel (or degrees for spin)
            * @param speed The maximum speed to travel in mm/sec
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
            * Perform a blocking wait. Function will return once current command finishes
            */
            static void wait();

    #ifndef CALIBRATE_ROBOT
        private:
    #endif
            // Declare friend linkage so cNavigation can inspect parameters asynchronously
            friend class cNavigation;

            static uint32_t cmd_duration;    ///< Total run time in 0.5us ticks
            static uint32_t cmd_start_time;  ///< Start snapshot in 0.5us ticks
            static uint8_t  p_state;         ///< Step tracking inside state machine

            static uint8_t          p_command;  ///< Current running opcode parameter
            static FixedPointReal_4 p_distance; ///< Requested distance or angle parameter
            static FixedPointReal_4 p_speed;    ///< Computed speed limit tracking variable

            static uint32_t state_machine();

            static FixedPointReal_4 Get_voltage_needed_for_speed( bool channel, FixedPointReal_4 speed );
            static FixedPointReal_4 Get_speed_produced_by_voltage( bool channel, FixedPointReal_4 voltage );
    };

#endif // CALIBRATED_DRIVE_H
