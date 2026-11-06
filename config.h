#ifndef CONFIG_H
#define CONFIG_H

    #define YIELD_TO_OTHER_TASK( X ) X | 0x80000000

    // COMMAND HANDLER
    #define COMMAND_HANDLER_FIFO_SIZE 8     // number of commands to store

    // POLLING SCHEDULER
    #define POLL_MAX_TASK   13      // number of task to run
    #define POLL_MAX_SKIPS  5       // number of times a task can be skipped
    #define POLL_ADJ_TIME   50      // number of ticks the polling scheduler needs to work

    // Serial Handler
    #define SERIAL_TIMEOUT          200000      // 100ms    - Time a request is given to complete before its dumped
    #define SERIAL_POLL_WAIT        10000       // 10ms     - Time to wait inbetween checks for incomming data
    #define SERIAL_RECV_WAIT        2083        // 1.042ms  - Time to wait inbetween receiving bytes (BRAD rate of 9600)

    // Calibrated Drive settings
    #define CAL_RAMP_STEP 1                 // pwm ramp steps
    #define CAL_RAMP_CYCLE_TIME 1000        // pwm ramp interval
    #define WHEEL_BASE_WIDTH_MM 130.0       // (mm)

    // Servo Drive settings     // Left = 180, middle = 90, Right = 0;
    #define SERVO_INITIAL_POSITION 90

    // ultrasonic sensor parameters (values are in ticks, 0.5us)
    #define ULTRASONIC_TRIGGER_HOLD         20      // 10us Time the trigger pin is held HIGH
    #define ULTRASONIC_ECHO_TIMEOUT         56000   // 28ms Maximium
    #define ULTRASONIC_COOLOFF_PERIOD       56000   // 120000  // 60ms     // minimum Time inbetween pings
    #define ULTRASONIC_OBSTACLE_DISTANCE    1.000   // (m)

    // Braking fence / Active Steering Safety Monitor
    #define BRAKING_FENCE_THRESHOLD      0.200   // Brake if an obstacle is closer than this (m)
    #define BRAKING_FENCE_HYSTERESIS     0.050   // Release brake only beyond threshold + hysteresis (m)

    // Map Data
    #define MAP_DATA_SIZE_POINT_LIST      19      // Size of the scan point list
    #define MAP_DATA_SIZE_OBJECT_LIST     20      // Size of the object list
    #define MAP_DATA_SIZE_WAYPOINT_LIST   20      // Size of the waypoint list

    // Object Mapper
    #define SCAN_SERVO_INIT_WAIT    1000000                 // 500ms wait time for servo to reach start position.
    #define SCAN_SERVO_WAIT         100000                  // 150ms wait time for the servo to reach the next position. 
    #define SCAN_POLLING_WAIT       ULTRASONIC_ECHO_TIMEOUT // measurement polling interval
    #define SCAN_VALID_DISTANCE     2.0000                  // Maximum distance before a scan point is rejected.

    // Ransac algorthoum
    #define RANSAC_POLLING_WAIT     100       // 100ms inbetween polling
    #define RANSAC_MIN_DISTANCE     150       // Max distance between two points to be considered a line segment (mm) 

    // Waypoint Generator
    #define WAYPOINT_POLLING_WAIT   10000   // IDLE time wait.
    #define WAYPOINT_SAFE_DISTANCE  0.120   // Minimum distance to set waypoint away from ends of objects (m)
    #define WAYPOINT_NAV_LOOKAHEAD  ULTRASONIC_OBSTACLE_DISTANCE*.75  // Look-ahead nav point distance from current position (m)

    #define AUTOPILOT_POLLING_WAIT          10000   // IDLE time wait
    #define AUTOPILOT_ARRIVAL_TOLERANCE     0.020   // (m)
    #define AUTOPILOT_SCAN_RANGE            1.000   // (m)
    #define BRAKING_TIMEOUT_MS              20000000 // 10 seconds.
    // Enable/Disable Serial debugging
    #define DEBUG_THIS_APP

    // Debug options
    #ifdef DEBUG_THIS_APP
        // #define CALIBRATE_ROBOT      // Enable direct write to pwm signals via IR remote, and last mile battery voltage via serial.

        // #define DEBUG_USING_SERIAL   // Prevents the Serial.buffer from blocking task when printing debug information.

        // #define DISABLE_DRIVE        // Disables wheel drive

        #define DISABLE_IR_REMOTE    // Stops the kids from using the tv remote to control the car
        // #define IR_HANDLER_DEBUG        

        // #define RANDOM_IR_INPUT      // Generate random valid IR inputs for load testing.

        // #define PROFILER 30             // Print average time for main loop to serial

        // #define CAL_DRIVE_CMD_PRINT  // Print Calibrated_Drive debug information

        // #define DEBUG_TB6612

        // #define MAIN_LOOP_PRINT      // Print Main Loop debug information

        // #define CMD_HANDLER_PRINT

        // #define SERIAL_HANDLER_PRINT             // Print serial handler debug information
        #define SERIAL_HANDLER_ECHO_COMMANDS     // Echo all received commands
        // #define SERIAL_HANDLER_BUFFER_PRINT_FULL // Print a detailed view of the buffer
        
        #define POLLING_SCHEDULER_DISABLE_TASK_SKIPPING      // Disables slow task skipping
        // #define POLLING_SCHEDULER_IDENTIFY_MAX_INTERVAL      // Prints when a task maxium execution time has increased.

        // #define DEBUG_TB6612

        // #define DEBUG_ULTRASONIC
        #define SCAN_DISPLAY_POINTS

        // #define DEBUG_SCAN

        #define DEBUG_RANSAC

        #define DEBUG_AUTOPILOT

        // #define DEBUG_PATHFINDER

        // Todo: increase the buffer to prevent debug problems.
        // #define SERIAL_RX_BUFFER_SIZE 128
        #ifndef _DEBUG
            #include "HardwareSerial.h"
        #else
            #include <iostream>
            #define F(x)    x
            #define PROGMEM
        #endif
    #endif

inline void printHex32(uint32_t value) 
{
    for (int i = 7; i >= 0; i--) {
        uint8_t nibble = (value >> (i * 4)) & 0x0F;
        Serial.print(nibble, HEX);
    }
}

        #ifdef RANDOM_IR_INPUT
            #define RANDOM_IR_INPUT_INTERVAL 10 // ms between IR commands.
        #endif

        #ifdef IR_HANDLER_DEBUG
            #define IR_PRINT(s)      Serial.print(s);
            #define IR_PRINTX(s,t)   Serial.print(s,t);
            #define IR_PRINTLN(s)    Serial.println(s);
        #else
            #define IR_PRINT(s)
            #define IR_PRINTX(s,t)
            #define IR_PRINTLN(s)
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

        #ifdef CMD_HANDLER_PRINT
            #define CMD_PRINT(s)      Serial.print(s);
            #define CMD_PRINTX(s,t)   Serial.print(s,t);
            #define CMD_PRINTLN(s)    Serial.println(s);
            #define CMD_PRINTHEX(s)   printHex32(s);
            #define CMD_PRINT_FR4(s)  s.printTo(Serial);
        #else
            #define CMD_PRINT(s)
            #define CMD_PRINTX(s,t)
            #define CMD_PRINTLN(s)
            #define CMD_PRINTHEX(s)
            #define CMD_PRINT_FR4(s)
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

        #ifdef DEBUG_ULTRASONIC
            #ifndef SCAN_DISPLAY_POINTS
                #define SCAN_DISPLAY_POINTS
            #endif
            #define US_PRINT(s)      Serial.print(s);
            #define US_PRINTLN(s)    Serial.println(s);
        #else
            #define US_PRINT(s)
            #define US_PRINTLN(s)
        #endif

        #ifdef SCAN_DISPLAY_POINTS
            #define POINTS_PRINT(s)      Serial.print(s);
            #define POINTS_PRINTLN(s)    Serial.println(s);
            #define POINTS_PRINT_FPR(s)  s.printTo(Serial);
            #define POINTS_PRINT_COORD(s) Serial.print(F("("));Serial.print(s.x);Serial.print(F(" ,"));Serial.print(s.y);Serial.print(F(")"));

        #else
            #define POINTS_PRINT(s)
            #define POINTS_PRINTLN(s)
            #define POINTS_PRINT_FPR(s)
            #define POINTS_PRINT_COORD(s)
        #endif

        #ifdef DEBUG_SCAN
            #define SCAN_PRINT(s)      Serial.print(s);
            #define SCAN_PRINTLN(s)    Serial.println(s);
            #define SCAN_PRINT_FR4(s)  s.printTo(Serial);
        #else
            #define SCAN_PRINT(s)
            #define SCAN_PRINTLN(s)
            #define SCAN_PRINT_FR4(s)
        #endif

        #ifdef _DEBUG
            #define RANSAC_PRINT(s)      std::cout << s;
            #define RANSAC_PRINTLN(s)    std::cout << s << std::endl;
            #define RANSAC_PRINT_COORD(s) std::cout << "(" << s.x << " ," << s.y << ")";

        #elif defined(DEBUG_RANSAC)
            #define RANSAC_PRINT(s)      Serial.print(s);
            #define RANSAC_PRINTLN(s)    Serial.println(s);
            #define RANSAC_PRINT_COORD(s) Serial.print(F("("));Serial.print(s.x);Serial.print(F(" ,"));Serial.print(s.y);Serial.print(F(")"));
        #else
            #define RANSAC_PRINT(s)
            #define RANSAC_PRINTLN(s)
            #define RANSAC_PRINT_COORD(s)
        #endif

        #ifdef DEBUG_AUTOPILOT
            #ifdef _DEBUG
                #define AP_PRINT(s)      std::cout << s;
                #define AP_PRINTLN(s)    std::cout << s << std::endl;
                #define AP_PRINT_FPR(s)  std::cout << s.getRaw();

            #else
                #define AP_PRINT(s)      Serial.print(s);
                #define AP_PRINTLN(s)    Serial.println(s);
                #define AP_PRINT_FPR(s)  s.printTo(Serial);

            #endif
        #else
            #define AP_PRINT(s)
            #define AP_PRINTLN(s)
            #define AP_PRINT_FPR(s)
        #endif

        
        #ifdef DEBUG_PATHFINDER
            #define PATH_PRINT(s)      Serial.print(s);
            #define PATH_PRINTLN(s)    Serial.println(s);
            #define PATH_PRINT_FPR(s)  s.printTo(Serial);
            #define PATH_PRINT_COORD(s) Serial.print(F("("));Serial.print(s.x);Serial.print(F(" ,"));Serial.print(s.y);Serial.print(F(")"));

        #else
            #define PATH_PRINT(s)
            #define PATH_PRINTLN(s)
            #define PATH_PRINT_FPR(s)
            #define PATH_PRINT_COORD(s)
        #endif
#endif