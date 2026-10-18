#ifndef SCHEDULER_H
#define SCHEDULER_H

    #include "../config.h" 
    #include <avr/io.h>
    #include <stdint.h>
    #include <stddef.h>

    extern uint32_t time_ticks;

    typedef uint32_t (*TaskFunction)(void);



    //  Compressed Task Structure ordered by data size to ensure tight packing
    struct Task {
        uint32_t next_run;              // 4 bytes
        uint32_t last_executed;         // 4 bytes
        TaskFunction func;              // 2 bytes (AVR specific pointer size)
        uint16_t max_duration;          // 2 bytes
        uint16_t max_late_to_exe;       // 2 bytes
        // uint8_t flags;               // 1 byte (Holds active and yielding states)
        union {
            uint8_t raw_bits;
            struct {
                uint8_t active : 1;
                uint8_t yielding : 1;
                uint8_t skipped_count : 6;
            };
        };    
    };

    class PollingScheduler {
        public:
            // //  Mask definitions for our single flags byte
            // static const uint8_t TASK_ACTIVE   = (1 << 0); // 0x01
            // static const uint8_t TASK_YIELDING = (1 << 1); // 0x02

            static void begin(void);
            // worst_case_estimate_ticks - is the initial value assocated with how long the task takes to execute.
            static bool addTask(TaskFunction func, uint16_t worst_case_estimate_ticks = 0 );
            static void update_time();
            static void loop(void);
            static bool getMetrics(size_t index, uint16_t& out_max_duration_us, uint16_t& out_max_late_us );

        // private:
            static Task p_task[POLL_MAX_TASK];
            static uint8_t p_task_count;
            static void executeTask(size_t index);
            static void startSleep( uint32_t sleep_time );
    };

#endif // SCHEDULER_H
