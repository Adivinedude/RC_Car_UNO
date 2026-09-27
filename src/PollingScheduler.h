#ifndef SCHEDULER_H
#define SCHEDULER_H

    #include "../config.h" 
    #include <avr/io.h>
    #include <stdint.h>
    #include <stddef.h>

    #ifndef MAX_TASKS
        #define MAX_TASKS 6
    #endif

    extern uint32_t time_ticks;

    typedef uint32_t (*TaskFunction)(void);

    //  Compressed Task Structure ordered by data size to ensure tight packing
    struct Task {
        uint32_t next_run;       // 4 bytes
        uint32_t last_executed;  // 4 bytes
        TaskFunction func;       // 2 bytes (AVR specific pointer size)
        uint16_t max_duration;   // 2 bytes
        uint8_t flags;           // 1 byte (Holds active and yielding states)
    };

    class PollingScheduler {
        public:
            //  Mask definitions for our single flags byte
            static const uint8_t TASK_ACTIVE   = (1 << 0); // 0x01
            static const uint8_t TASK_YIELDING = (1 << 1); // 0x02

            static void begin(void);
            static bool addTask(TaskFunction func, uint16_t worst_case_estimate_ticks = 0);
            static void update_time();
            static void loop(void);
            static bool getMetrics(size_t index, uint16_t& out_max_duration_us);

        // private:
            static Task p_task[MAX_TASKS];
            static uint8_t p_task_count; //  Changed from size_t (2 bytes) to uint8_t (1 byte)
            static void executeTask(size_t index);
    };

#endif // SCHEDULER_H
