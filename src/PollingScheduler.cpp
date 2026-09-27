#include "PollingScheduler.h"
#include <util/atomic.h>

#ifdef POLLING_SCHEDULER_IDENTIFY_MAX_INTERVAL
    #include "HardwareSerial.h"
#endif
uint32_t time_ticks = 0;
Task PollingScheduler::p_task[MAX_TASKS];
uint8_t PollingScheduler::p_task_count = 0; 

void PollingScheduler::begin(void) {
    TCCR1A  = 0x00;
    TCCR1B  = (1 << CS11);  
    TIMSK1  = 0x00;         
    TCNT1   = 0;            
}

bool PollingScheduler::addTask(TaskFunction func, uint16_t worst_case_estimate_ticks) {
    if (p_task_count >= MAX_TASKS) {
        return false; 
    }

    size_t i = p_task_count;
    p_task[i].next_run       = time_ticks;
    p_task[i].last_executed  = time_ticks; 
    p_task[i].func           = func;
    p_task[i].max_duration   = worst_case_estimate_ticks; 
    
    //  Initialize flags: Set Active to true, Yielding to false
    p_task[i].flags          = TASK_ACTIVE; 
    
    p_task_count++;
    return true;
}

void PollingScheduler::update_time() {
    static uint16_t last_time = 0;
    uint16_t now = TCNT1; 
    uint16_t elapse_ticks = now - last_time;
    last_time = now;
    
    time_ticks += elapse_ticks;    
}

void PollingScheduler::loop(void) {
    update_time();
    
    uint32_t earliest_deadline = 0xFFFFFFFF;
    bool critical_task_pending = false;

    // Step 1: Find the earliest critical deadline
    for (size_t i = 0; i < p_task_count; i++) {
        //  Read bitmask flag for active state
        if (!(p_task[i].flags & TASK_ACTIVE)) 
            continue;

        //  Read bitmask flag for yielding state
        if (!(p_task[i].flags & TASK_YIELDING)) { 
            uint32_t time_until_deadline = p_task[i].next_run - time_ticks;
            if (time_until_deadline < 0x80000000) { 
                if (time_until_deadline < earliest_deadline) {
                    earliest_deadline       = time_until_deadline;
                    critical_task_pending   = true; 
                }
            }
        }
    }

    // Step 2: Admission Control and Priority-Based Routing
    size_t best_yielding_index = MAX_TASKS;
    uint32_t longest_wait_time = 0;

    for (size_t i = 0; i < p_task_count; ++i) {
        if (!(p_task[i].flags & TASK_ACTIVE)) 
            continue;
        
        // Strategy A: Scheduled task check
        if (!(p_task[i].flags & TASK_YIELDING) && (time_ticks - p_task[i].next_run) < 0x80000000) {
            executeTask(i);
            return; 
        }

        // Strategy B: Longest waiting yielding task check
        if (p_task[i].flags & TASK_YIELDING) {
            #ifndef POLLING_SCHEDULER_DISABLE_TASK_SKIPPING
                if (critical_task_pending && (p_task[i].max_duration > earliest_deadline)) {
                    continue; 
                }
            #endif
            
            uint32_t wait_time = time_ticks - p_task[i].last_executed;
            if (wait_time >= longest_wait_time) {
                longest_wait_time = wait_time;
                best_yielding_index = i;
            }
        }
    }

    if (best_yielding_index < p_task_count) {
        executeTask(best_yielding_index);
    }
}

bool PollingScheduler::getMetrics(size_t index, uint16_t& out_max_duration_us) {
    if (index < p_task_count && (p_task[index].flags & TASK_ACTIVE)) {
        out_max_duration_us = p_task[index].max_duration >> 1; 
        return true;
    }
    return false;
}

void PollingScheduler::executeTask(size_t index) {

    uint16_t start_time, end_time, duration;
    uint32_t wait_ticks;
    // Protecting the critical state-tracking mechanics from interrupt latency
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) 
    {
        start_time = TCNT1;
        p_task[index].last_executed = time_ticks; 
        
        wait_ticks = p_task[index].func();
        end_time   = TCNT1;
    }

    duration = end_time - start_time;
    if (duration > p_task[index].max_duration) {
        p_task[index].max_duration = duration;
        #ifdef POLLING_SCHEDULER_IDENTIFY_MAX_INTERVAL
            Serial.println( F("") );
            Serial.print( F("Task ") );
            Serial.print( index ); 
            Serial.print( F(" Max Duration: ") );
            Serial.println( duration /2 );
        #endif
    }

    update_time();
    if (wait_ticks == 0) {
        //  Set yielding flag bitwise
        p_task[index].flags |= TASK_YIELDING;  
    } else {
        //  Clear yielding flag bitwise
        p_task[index].flags     &= ~TASK_YIELDING; 
        p_task[index].next_run  = time_ticks + wait_ticks;
    }
}
