#include "AutoPilot.h"
#include "USScan.h"
#include "LocationTracker.h"
#include "Command_Handler.h"
#include "Serial_Handler.h"
#include "WaypointGenerator.h"
#include "RayCaster.h"
#include "PathFinder.h"
#include "Calibrated_Drive.h"
#include "PollingScheduler.h"

// Static member definitions
uint8_t             cAutoPilot::p_state         = cAutoPilot::STATE_IDLE;
uint8_t             cAutoPilot::p_next_state = 0;
int16_t             cAutoPilot::p_target_x      = 0;
int16_t             cAutoPilot::p_target_y      = 0;
FixedPointReal      cAutoPilot::p_target_speed  = 0;
bool                cAutoPilot::p_target_set    = false;
bool                cAutoPilot::p_los_blocked           = false;
bool                cAutoPilot::p_enable_collision_detection   = false;
int16_t             cAutoPilot::p_travel_heading        = 90;
FixedPointReal      cAutoPilot::p_safety_ping_distance  = FPR_RAW(0);
bool                cAutoPilot::p_brake_engaged         = false;
bool                cAutoPilot::p_safety_ping_pending   = false;
bool                cAutoPilot::p_travel_started        = false;
int16_t             cAutoPilot::p_last_servo_angle      = -1; // Initial unique sentinel value 
uint32_t            cAutoPilot::p_break_active_timer    = 0;

cAutoPilot::~cAutoPilot() {}

void cAutoPilot::setup()
{
    AP_PRINTLN( F( "{cAutoPilot::setup}" ) );
    p_state         = STATE_IDLE;
    p_target_x      = 0;
    p_target_y      = 0;
    p_target_speed  = 0;
    p_target_set    = false;
    p_los_blocked           = false;
    p_enable_collision_detection   = false;
    p_travel_heading        = 90;
    p_safety_ping_distance  = FPR_RAW(0);
    p_brake_engaged         = false;
    p_safety_ping_pending   = false;
    p_travel_started        = false;
    p_last_servo_angle      = -1;
}

uint32_t cAutoPilot::loop()
{
    switch (p_state)
    {
        case STATE_IDLE: // 0
            return YIELD_TO_OTHER_TASK(WAYPOINT_POLLING_WAIT);

        case STATE_SELECT_WAYPOINT: // 1
            AP_PRINTLN(F("{AP 1}"));
            cPathFinder::startSearch(p_target_x, p_target_y);
            p_state = STATE_WAIT_FOR_PATHFINDER;
            return YIELD_TO_OTHER_TASK(0);

        case STATE_WAIT_FOR_PATHFINDER: // 2
            if (cPathFinder::working())
            {
                return YIELD_TO_OTHER_TASK(POLL_ADJ_TIME);
            }
            AP_PRINT(F("{AP 2: "));
            if (cPathFinder::hasFoundPath())
            {
                AP_PRINTLN(F("Path Found}"));
                p_state = STATE_EXECUTE_MOTION;
            }
            else
            {
                AP_PRINTLN(F("Path Not Found}"));
                p_state = STATE_ERROR;
                //ToDo:: handle error better
            }
            break;

        case STATE_EXECUTE_MOTION: // 3
            {
                AP_PRINTLN(F("{AP 3********}"));
                // Reset the parameters to allow a DRIVE command
                p_brake_engaged       = false;
                p_travel_started      = false;
                p_state = STATE_BRAKING;

                // get the command from pathfinder
                // ToDo: PATH_HEADING_DEADBAND_DEG implementation will be added within 
                // cPathFinder to prevent very small spins and inf loops.
                s_command_struct tracking_pkt;
                tracking_pkt = cPathFinder::getPrebuiltPacket();
                tracking_pkt.drive.speed = p_target_speed;
                AP_PRINT( F( "{AP 3: cmd: " ) );
                AP_PRINT( tracking_pkt.cmd );
                // Error check command
                if( tracking_pkt.cmd == 0 )
                {
                    // ToDo: handle error
                    p_state = STATE_ERROR;
                } 
                // If its a spin request, disable collision avoidance and dispatch command
                else if (tracking_pkt.cmd == DRIVE_LEFT_SPIN || tracking_pkt.cmd == DRIVE_RIGHT_SPIN ){
                    p_enable_collision_detection = false;
                    AP_PRINT( F( " ----****----spin " ) );
                    AP_PRINT( tracking_pkt.cmd == DRIVE_LEFT_SPIN? F( " left " ) : F( " right " ) );
                    AP_PRINT( F( " deg: " ) );                    
                    AP_PRINT( (int16_t) tracking_pkt.drive.distance );
                }
                // If its a drive command, enable collision avoidance and dispatch command
                else {
                    // Set the ultrasonic sensor servo to point forward.
                    cSerial_Handler::N_5(1, 90, SRC_AUTOPILOT);
                    // Turn on collision detection.
                    p_enable_collision_detection = true;
                    AP_PRINT( F( " ----****----drive: " ) )
                    AP_PRINT_FPR( tracking_pkt.drive.distance );
                    tracking_pkt.drive.distance = tracking_pkt.drive.distance.toMM();

                }
                AP_PRINTLN( F( "}" ) );
                cCommand_Handler::push(tracking_pkt);
                return YIELD_TO_OTHER_TASK(0);
            }
            break;

        case STATE_BRAKING: // 4
            if( p_enable_collision_detection )
            {
                // Throttle background ultrasonic pings: only fire when the previous
                // ping transaction has completed (cleared in reportObstacleCheckResult).
                if (!p_safety_ping_pending)
                {
                    cSerial_Handler::N_21(1, SRC_AUTOPILOT);
                    p_safety_ping_pending = true;
                    return YIELD_TO_OTHER_TASK(0);
                }

                // Not braking: trip the fence if an obstacle sits inside the threshold.
                // Ignore a 0 mm reading (no valid measurement yet).
                // When tripped, engage the brake, capture the start time, and transition.
                if (p_safety_ping_distance > FPR_RAW(0.0) )
                {
                    
                    if( p_safety_ping_distance < FPR_RAW(BRAKING_FENCE_THRESHOLD))
                    {
                        AP_PRINTLN(F("{----****----AP 4:Braking}"));
                        s_command_struct pause_pkt;
                        pause_pkt.cmd = DRIVE_PAUSE;
                        pause_pkt.drive.distance = FPR_RAW(0.0010);
                        
                        // pause_pkt.source_id = SRC_AUTOPILOT;
                        // pause_pkt.drive.distance = FPR_RAW(BRAKING_FENCE_THRESHOLD) - p_safety_ping_distance;
                        // AP_PRINT(F("{----****----AP 4:"));
                        // AP_PRINT_FPR( pause_pkt.drive.distance );
                        // AP_PRINTLN(F("}"));
                        // pause_pkt.drive.speed = p_target_speed;
                        cCommand_Handler::push(pause_pkt);

                        pause_pkt.cmd = DRIVE_BACKWARD;
                        // cCommand_Handler::push(pause_pkt);
                        
                        p_brake_engaged = true;
                        p_break_active_timer = time_ticks; // Capture 0.5us start timestamp
                        // p_travel_started = false;
                        p_state = STATE_BRAKING_ACTIVE;

                        return YIELD_TO_OTHER_TASK(0);
                    }
                    p_safety_ping_distance = FPR_RAW(0);
                }
            }

            // Leg complete: drive finished, hand off to the arrival check.
            if (!p_travel_started && cCalibrated_Drive::working())
            {
                AP_PRINTLN(F("AP 4:travel started}"));
                p_travel_started = true;
            }

            if (p_travel_started && !cCalibrated_Drive::working())
            {
                p_state = STATE_CHECK_DESTINATION;
            }
            return YIELD_TO_OTHER_TASK(0);

        case STATE_BRAKING_ACTIVE: // New state with timeout backup
            if (p_enable_collision_detection)
            {
                // 1. Check if the timeout has expired
                if ((time_ticks - p_break_active_timer) >= BRAKING_TIMEOUT_MS)
                {
                    AP_PRINTLN(F("{----****----AP STATE_BRAKING_ACTIVE: Timeout, scanning path}"));
                    p_next_state = STATE_SELECT_WAYPOINT;
                    p_state = STATE_TRIGGER_SCAN;

                    p_brake_engaged = false;                    // Clear the active E-stop flag
                    p_enable_collision_detection = false;       // Disable collision tracking during physical scan
                    p_safety_ping_pending = false;              // Cancel any background ping transactions in flight
                    return YIELD_TO_OTHER_TASK(0);
                }

                // 2. Continue background pings while stationary to watch for clearance
                if (!p_safety_ping_pending)
                {
                    cSerial_Handler::N_21(1, SRC_AUTOPILOT);
                    p_safety_ping_pending = true;
                    return YIELD_TO_OTHER_TASK(0);
                }

                // 3. Release only once the obstacle is beyond threshold + hysteresis
                if (p_safety_ping_distance > FPR_RAW(BRAKING_FENCE_THRESHOLD + BRAKING_FENCE_HYSTERESIS))
                {
                    AP_PRINTLN(F("{----****----AP STATE_BRAKING_ACTIVE:Resuming}"));
                    p_brake_engaged = false;
                    s_command_struct pause_pkt;
                    pause_pkt.cmd = DRIVE_PAUSE;
                    pause_pkt.drive.distance = FPR_RAW(0.0010);
                    cCommand_Handler::push(pause_pkt);
                    p_state = STATE_BRAKING;
                    p_travel_started = false;
                }
            }
            return YIELD_TO_OTHER_TASK(0);

        case STATE_CHECK_DESTINATION: // 6
            AP_PRINTLN(F("{AP 5 move finished}"));  
            switch( cPathFinder::getPrebuiltPacket().cmd )
            {
                case DRIVE_FORWARD:
                { 
                    // A forward drive leg completed: evaluate waypoint tracking and destination metrics directly
                    uint8_t finished_node_idx = cPathFinder::getBestNodeIndex(); 
                    if (finished_node_idx < MAP_DATA_SIZE_WAYPOINT_LIST)
                    {
                        cMapData::waypoint_list[finished_node_idx].consumed = true;
                        
                        AP_PRINT(F("{AP: Waypoint "));
                        AP_PRINT(finished_node_idx);
                        AP_PRINTLN(F(" marked CONSUMED}"));
                    }

                    // --- FIX: CLEAR THE PERSISTENT TRAJECTORY LOCK ---
                    // Since the forward drive leg completed, unlatch the path commitment 
                    // to force the system to evaluate a fresh step segment next cycle.
                    cPathFinder::clearCommit();

                    FixedPointReal curr_x = cLocationTracker::getX();
                    FixedPointReal curr_y = cLocationTracker::getY();
                    FixedPointReal tgt_x = FixedPointReal(p_target_x).toMeters();
                    FixedPointReal tgt_y = FixedPointReal(p_target_y).toMeters();

                    FixedPointReal dx = tgt_x - curr_x;
                    FixedPointReal dy = tgt_y - curr_y;
                    FixedPointReal dist_to_final = (dx * dx + dy * dy).sqrt();

                    AP_PRINT( F("{AP 5:Dist ") ); 
                    AP_PRINT_FPR(dist_to_final); 
                    AP_PRINTLN( F(" m}") );                    
                    
                    if (dist_to_final <= FPR_RAW(AUTOPILOT_ARRIVAL_TOLERANCE))
                    {
                        AP_PRINTLN(F("{AP 5:Destination reached successfully}"));
                        p_target_set = false;
                        p_state = STATE_IDLE;
                    }
                    else
                    {                    
                        if (cPathFinder::isPathCommitted())
                        {
                            p_state = STATE_SELECT_WAYPOINT;
                        }
                        else
                        {
                            p_state = STATE_TRIGGER_SCAN;
                            p_next_state = STATE_SELECT_WAYPOINT;
                        }
                    }
                    break; 
                } 

                case DRIVE_LEFT_SPIN:
                    [[fallthrough]];
                case DRIVE_RIGHT_SPIN:
                    // An orientation spin leg completed: skip linear arrival testing.
                    // Notice: clearCommit() is NOT called here because we want to maintain 
                    // the lock for the upcoming DRIVE_FORWARD segment.
                    if (cPathFinder::isPathCommitted())
                    {
                        p_state = STATE_SELECT_WAYPOINT;
                    }
                    else
                    {
                        p_state = STATE_TRIGGER_SCAN;
                        p_next_state = STATE_SELECT_WAYPOINT;
                    }
                    break;

                default:
                    // Fallback catch-all for unhandled command packets
                    p_state = STATE_TRIGGER_SCAN;
                    p_next_state = STATE_SELECT_WAYPOINT;
                    break;
            }
            break;

        case STATE_TRIGGER_SCAN: // 7
            AP_PRINTLN(F("{AP 6******}"));
            AP_PRINT( F( "{Current Location: x " ) );
            AP_PRINT_FPR( cLocationTracker::getX() );
            AP_PRINT( F( " , y " ) );
            AP_PRINT_FPR( cLocationTracker::getY() );
            AP_PRINT( F( " , theta " ) );
            AP_PRINT( cLocationTracker::getTheta() );
            AP_PRINTLN( F( "}" ) );

            cUSScan::StartScan();
            p_state = STATE_WAIT_FOR_SCAN;
            return YIELD_TO_OTHER_TASK(SCAN_SERVO_WAIT);

        case STATE_WAIT_FOR_SCAN: // 8
            if (cUSScan::working())
            {
                return YIELD_TO_OTHER_TASK(SCAN_POLLING_WAIT);
            }
            AP_PRINTLN(F("{AP 7}"));
            p_state = STATE_GENERATE_WAYPOINTS;
            break;

        case STATE_GENERATE_WAYPOINTS: // 9
            AP_PRINTLN(F("{AP 8}"));
            // Start the waypoint generator state machine
            cWaypointGenerator::startProcessing();
            p_state = STATE_WAIT_FOR_WAYPOINTS;
            [[fallthrough]];

        case STATE_WAIT_FOR_WAYPOINTS: // 10
            if (cWaypointGenerator::working())
            {
                return YIELD_TO_OTHER_TASK(WAYPOINT_POLLING_WAIT);
            }
            AP_PRINTLN(F("{AP 9}"));
            p_state = p_next_state;
            break;

        case STATE_ERROR: // 11
        default:
            p_target_set = false;
            p_state = STATE_IDLE;
            break;
    }
    return YIELD_TO_OTHER_TASK(100000);
}
bool cAutoPilot::working()
{
    return (p_state != STATE_IDLE) || p_target_set;
}
void cAutoPilot::setTarget(int16_t x, int16_t y, FixedPointReal speed)
{
    p_target_x = x;
    p_target_y = y;
    p_target_speed = (speed < 50) ? 50 : speed;
    p_target_set = true;
    p_state = STATE_TRIGGER_SCAN;
    p_next_state = STATE_SELECT_WAYPOINT;
    AP_PRINT( F( "{AP setTarget: " ) );
    AP_PRINT( x );
    AP_PRINT( F( ", " ) );
    AP_PRINT( y );
    AP_PRINTLN( F( "}" ) );
}
void cAutoPilot::reportObstacleCheckResult(bool blocked, FixedPointReal distance)
{
    p_los_blocked           = blocked;
    p_safety_ping_distance  = distance;
    p_safety_ping_pending   = false;
    AP_PRINT(F("{AP 4: us dist "));
    AP_PRINT_FPR( p_safety_ping_distance );
    AP_PRINTLN(F("}"));

}
void cAutoPilot::abort()
{
    // Reset the autopilot state machine.
    p_state         = STATE_IDLE;
    p_target_set    = false;
    p_los_blocked   = false;
    // Clear the braking-fence safety monitor so no stale brake or pending ping lingers.
    p_enable_collision_detection   = false;
    p_brake_engaged         = false;
    p_safety_ping_pending   = false;
    p_last_servo_angle      = -1;
    // Reset the path finder so it stops burning scheduler cycles on a stale search.
    cPathFinder::setup();
    // Leave cMapData (waypoints / nav points / objects) untouched.
    // Immediate drive stop, sourced from the autopilot module.
    s_command_struct stop_pkt;
    stop_pkt.cmd       = DRIVE_STOP;
    stop_pkt.source_id = SRC_AUTOPILOT;
    cCommand_Handler::push(stop_pkt);
    AP_PRINTLN( F("{AP Abort}") );
}
uint16_t cAutoPilot::calculateDirectionToTarget()
{
    FixedPointReal current_x = cLocationTracker::getX();
    FixedPointReal current_y = cLocationTracker::getY();
    AP_PRINT( F( "{Current Location: x " ) );
    AP_PRINT_FPR( current_x );
    AP_PRINT( F( " , y " ) );
    AP_PRINT_FPR( current_y );
    AP_PRINTLN( F( "}" ) );
    FixedPointReal target_x = FixedPointReal(p_target_x).toMeters();
    FixedPointReal target_y = FixedPointReal(p_target_y).toMeters();
    FixedPointReal dx = target_x - current_x;
    FixedPointReal dy = target_y - current_y;
    return FixedPointReal::atan2(dy, dx) - cLocationTracker::getTheta();
}
