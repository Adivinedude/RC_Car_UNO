#include "PollingScheduler.h"
#include <util/atomic.h>

// #ifdef POLLING_SCHEDULER_IDENTIFY_MAX_INTERVAL
    #include "HardwareSerial.h"
// #endif
uint32_t time_ticks = 0;
Task PollingScheduler::p_task[POLL_MAX_TASK];
uint8_t PollingScheduler::p_task_count = 0; 

void PollingScheduler::begin(void) {
    TCCR1A  = 0x00;
    TCCR1B  = (1 << CS11);  
    TIMSK1  = 0x00;         
    TCNT1   = 0;            
}

bool PollingScheduler::addTask(TaskFunction func, uint16_t worst_case_estimate_ticks) 
{
    if(p_task_count >= POLL_MAX_TASK) 
    {
        Serial.println( F("PollingScheduler::addTask Error") );        
        do { /* nothing */ } while( 1 );
    }

    size_t i = p_task_count;
    p_task[i].next_run          = time_ticks;
    p_task[i].last_executed     = time_ticks; 
    p_task[i].func              = func;
    p_task[i].max_duration      = worst_case_estimate_ticks; 
    p_task[i].max_late_to_exe   = 0;
    p_task[i].skipped_count     = 0;
    //  Initialize flags: Set Active to true, Yielding to false
    p_task[i].active            = true; 
    p_task[i].yielding          = false;    
    p_task_count++;
    return true;
}

void PollingScheduler::update_time() 
{
    static uint16_t last_time       = 0;
    uint16_t now, elapse_ticks;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) 
    {
        now = TCNT1; 
    }
    elapse_ticks    = now - last_time;
    last_time       = now;
    time_ticks += elapse_ticks;    
}

void PollingScheduler::loop(void) {
    update_time();
    
    uint32_t    earliest_deadline       = 0xFFFFFFFF;
    bool        critical_task_pending   = false;
    uint8_t     most_skipped_task       = POLL_MAX_SKIPS;
    uint32_t    time_until_deadline;

    // Step 1: Find the earliest critical deadline and other stats
    for( size_t i = 0; i < p_task_count; i++ ) 
    {
        //  skip inactive task
        if( !( p_task[i].active ) )
        { 
            continue;
        }

        //  Check if this task is not yielding
        if( !( p_task[i].yielding ) ) 
        { 
            time_until_deadline = p_task[i].next_run - time_ticks;
            // test for the shortest deadline
            if(time_until_deadline < 0x80000000) 
            { 
                if(time_until_deadline < earliest_deadline) 
                {
                    earliest_deadline       = time_until_deadline;
                    critical_task_pending   = true; 
                }
            }
        }
        // Search for the most skipped task count.
        if( p_task[i].skipped_count > most_skipped_task )
        {
            most_skipped_task = p_task[i].skipped_count;
        }
    }

    // Step 2: Admission Control and Priority-Based Routing
    size_t      best_yielding_index     = POLL_MAX_TASK;
    uint32_t    longest_wait_time       = 0;
    uint32_t    time_remaining;
    bool        time_expired;

    for( size_t i = 0; i < p_task_count; ++i ) 
    {
        // Skip inactive task
        if( !( p_task[i].active ) )
        { 
            continue;
        }

        time_remaining  = time_ticks - p_task[i].next_run;
        time_expired    = time_remaining < 0x80000000;
        // Strategy A: Scheduled task check
        // If task is not yielding and its sleep time has elapsed. RUN the task
        if( !p_task[i].yielding && time_expired ) 
        {
            executeTask(i);
            return; 
        }

        // Strategy B: Execute the task that has been waiting the longest to execute.
        // A yielding task is only eligible once its scheduled run time has arrived.
        // The scheduler may delay it longer than requested, but never sooner.
        if( p_task[i].yielding && time_expired ) 
        {
            #ifndef POLLING_SCHEDULER_DISABLE_TASK_SKIPPING
                // If the duration of this task is more than the time till the next task needs to execute, skip it
                if( critical_task_pending && ( p_task[i].max_duration > earliest_deadline ) ) 
                {
                    // unless it excedes the maxium skip limit
                    if( p_task[i].skipped_count < POLL_MAX_SKIPS )
                    {
                        p_task[i].skipped_count++;
                        continue;
                    }
                }
            #endif
            
            // Calculate the total time this task has been waiting.
            uint32_t wait_time = time_ticks - p_task[i].last_executed;
            if( wait_time >= longest_wait_time ) 
            {
                longest_wait_time = wait_time;
                best_yielding_index = i;
            }
        }
    }

    // Run the task that has been waiting the longest.
    if(best_yielding_index < p_task_count) 
    {
        executeTask(best_yielding_index);
    }
}

bool PollingScheduler::getMetrics(size_t index, uint16_t& out_max_duration_us, uint16_t& out_max_late_us ) 
{
    if( index < p_task_count && p_task[index].active ) 
    {
        out_max_duration_us = p_task[index].max_duration    / 2; 
        out_max_late_us     = p_task[index].max_late_to_exe / 2;
        return true;
    }
    return false;
}

void PollingScheduler::executeTask(size_t index) {

    uint16_t start_time, end_time, duration;
    uint32_t wait_ticks, late_ticks;
    if( p_task[index].next_run > 0 && !p_task[index].yielding )
    {
        late_ticks = time_ticks - p_task[index].next_run;
        if( late_ticks > p_task[index].max_late_to_exe )
        {
            p_task[index].max_late_to_exe = late_ticks;
        }
    }
    p_task[index].last_executed = time_ticks;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) 
    {
        start_time = TCNT1;
    }
    wait_ticks = p_task[index].func();
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) 
    {
        end_time   = TCNT1;
    }

    duration = end_time - start_time;
    if( duration > p_task[index].max_duration ) 
    {
        p_task[index].max_duration = duration;
        #ifdef POLLING_SCHEDULER_IDENTIFY_MAX_INTERVAL
            Serial.print( F("Task ") );
            Serial.print( index ); 
            Serial.print( F(" Max Duration: ") );
            Serial.println( duration /2 );
        #endif
    }
    update_time();
    p_task[index].skipped_count = 0;
    if(wait_ticks == 0) {
        //  Yield immediately: leave next_run stale (in the past) so the task
        //  is eligible to run again on the very next scheduler pass.
        p_task[index].yielding = true;  
    } else {
        //  Honor the requested delay even when the task is yielding. The
        //  scheduler may delay a yielding task longer than requested, but it
        //  must never run it sooner than the requested time.
        p_task[index].next_run  = time_ticks + ( wait_ticks & 0x7FFFFFFF );
        p_task[index].yielding  = ( wait_ticks & 0x80000000 ) != 0;
    }
}

void PollingScheduler::startSleep( uint32_t sleep_time )
{
    sleep_time += TCNT1;
    Serial.println( F( "\nSleeping") );
    while( TCNT1 != sleep_time )
    {
    };

}

