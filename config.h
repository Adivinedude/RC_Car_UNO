#ifndef CONFIG_H
    #define CONFIG_H
    #define COMMAND_HANDLER_FIFO_SIZE 8
    #define MAX_TASKS 6
    #define CAL_RAMP_STEP 1
    #define CAL_RAMP_RATE 1000
    #define WHEEL_BASE_WIDTH_MM 120

    #define DEBUG_THIS_APP

    #ifdef DEBUG_THIS_APP
        // #define CALIBRATE_ROBOT      // Enable direct write to pwm signals via IR remote, and last mile battery voltage via serial.

        #define DEBUG_USING_SERIAL  // Prevents the Serial.buffer from blocking task when printing debug information.

        #define DISABLE_DRIVE        // Disables wheel drive

        // #define DISABLE_IR_REMOTE    // Stops the kids from using the tv remote to control the car

        // #define RANDOM_IR_INPUT      // Generate random valid IR inputs for load testing.

        // #define PROFILER 60             // Print average time for main loop to serial

        #define CAL_DRIVE_CMD_PRINT  // Print Calibrated_Drive debug information

        #define DEBUG_TB6612

        // #define MAIN_LOOP_PRINT      // Print Main Loop debug information

        // #define SERIAL_HANDLER_PRINT    // Print serial handler debug information
        #define SERIAL_HANDLER_ECHO_COMMANDS    // Echo all received commands
        // #define SERIAL_HANDLER_BUFFER_PRINT_FULL // Print a detailed view of the buffer
        
        #define POLLING_SCHEDULER_DISABLE_TASK_SKIPPING
        // #define POLLING_SCHEDULER_IDENTIFY_MAX_INTERVAL
    #endif

        #ifdef RANDOM_IR_INPUT
            #define RANDOM_IR_INPUT_INTERVAL 10 // ms between IR commands.
        #endif

        #ifdef CAL_DRIVE_CMD_PRINT
            #define DRIVE_PRINT(s)      Serial.print(s);
            #define DRIVE_PRINTX(s,t)   Serial.print(s,t);
            #define DRIVE_PRINTLN(s)    Serial.println(s);
            #define DRIVE_PRINT_FR4(s)  s.printTo(Serial);
        #else
            #define DRIVE_PRINT(s)
            #define DRIVE_PRINTX(s,t)
            #define DRIVE_PRINTLN(s)
            #define DRIVE_PRINT_FR4(s)  
        #endif

        #ifdef MAIN_LOOP_PRINT
            #define MLOOP_PRINT(s)      Serial.print(s);
            #define MLOOP_PRINTX(s,t)   Serial.print(s,t);
            #define MLOOP_PRINTLN(s)    Serial.println(s);
        #else
            #define MLOOP_PRINT(s)
            #define MLOOP_PRINTX(s,t)
            #define MLOOP_PRINTLN(s)
        #endif

        #ifdef SERIAL_HANDLER_PRINT
            #define SH_PRINT(s)      Serial.print(s);
            #define SH_PRINTX(s,t)   Serial.print(s,t);
            #define SH_PRINTLN(s)    Serial.println(s);
            #define SH_PRINT_FR4(s)  s.printTo(Serial);
            #define SH_PRINT_BUF(a,b)   cSerial_Handler::PrintBuffer(a, b);
        #else
            #define SH_PRINT(s)
            #define SH_PRINTX(s,t)
            #define SH_PRINTLN(s)
            #define SH_PRINT_FR4(s)
            #define SH_PRINT_BUF()
        #endif

        #ifdef DEBUG_TB6612
            #define TB_PRINT(s)      Serial.print(s);
            #define TB_PRINTLN(s)    Serial.println(s);
        #else
            #define TB_PRINT(s)
            #define TB_PRINTLN(s)
        #endif
#endif