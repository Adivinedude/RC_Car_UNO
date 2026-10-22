#include "AutoPilot.h"
#include "USScan.h"
#include "LocationTracker.h"
#include "Command_Handler.h"
#include "Serial_Handler.h"
#include "WaypointGenerator.h"
#include "RayCaster.h"
#include "PathFinder.h"
#include "Calibrated_Drive.h"

// Static member definitions
uint8_t             cAutoPilot::p_state         = cAutoPilot::STATE_IDLE;
int16_t             cAutoPilot::p_target_x      = 0;
int16_t             cAutoPilot::p_target_y      = 0;
FixedPointReal      cAutoPilot::p_target_speed  = 0;
bool                cAutoPilot::p_target_set    = false;
bool                cAutoPilot::p_los_blocked           = false;
bool                cAutoPilot::p_braking_fence_armed   = false;
int16_t             cAutoPilot::p_travel_heading        = 90;
FixedPointReal      cAutoPilot::p_safety_ping_distance  = FPR_RAW(0);
bool                cAutoPilot::p_brake_engaged         = false;
bool                cAutoPilot::p_safety_ping_pending   = false;
bool                cAutoPilot::p_travel_started        = false;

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
    p_braking_fence_armed   = false;
    p_travel_heading        = 90;
    p_safety_ping_distance  = FPR_RAW(0);
    p_brake_engaged         = false;
    p_safety_ping_pending   = false;
    p_travel_started        = false;
}

uint32_t cAutoPilot::loop()
{
    switch (p_state)
    {
        case STATE_IDLE:
            return YIELD_TO_OTHER_TASK(WAYPOINT_POLLING_WAIT);

        case STATE_ORIENT_SENSOR:
            AP_PRINTLN(F("{AP 1}"));
            {
                FixedPointReal current_x = cLocationTracker::getX();
                FixedPointReal current_y = cLocationTracker::getY();
                
                FixedPointReal target_x = FixedPointReal(p_target_x).toMeters();
                FixedPointReal target_y = FixedPointReal(p_target_y).toMeters();

                FixedPointReal dx = target_x - current_x;
                FixedPointReal dy = target_y - current_y;

                int16_t target_theta = FixedPointReal::atan2(dy, dx); 
                int16_t servo_cmd_angle = target_theta - (int16_t)cLocationTracker::getTheta();
                
                if (servo_cmd_angle < 0)
                {
                    // ToDo: turn robot in the correct direction
                    // Test: just jump to path finder step. See if pathfinder will command a turn
                    p_state = STATE_SELECT_WAYPOINT;
                    return 0;
                    // servo_cmd_angle = 0;
                }
                if (servo_cmd_angle > 180)
                {
                    // ToDo: turn robot in the correct direction
                    // Test: just jump to path finder step. See if pathfinder will command a turn
                    p_state = STATE_SELECT_WAYPOINT;
                    return 0;
                    //  servo_cmd_angle = 180;
                }

                cSerial_Handler::N_5(1, (uint16_t&)servo_cmd_angle, SRC_AUTOPILOT);
            }
            p_state = STATE_WAIT_FOR_SERVO;
            return YIELD_TO_OTHER_TASK(SCAN_SERVO_WAIT);

        case STATE_WAIT_FOR_SERVO:
            p_state = STATE_PING_TARGET; // This state is redundant. can be removed.
            break;

        case STATE_PING_TARGET:
            AP_PRINTLN(F("{AP 3}"));
            cSerial_Handler::N_21(1, SRC_AUTOPILOT); 
            p_state = STATE_WAIT_FOR_PING;
            return YIELD_TO_OTHER_TASK(ULTRASONIC_COOLOFF_PERIOD);

        case STATE_WAIT_FOR_PING:
            // Once N_21 is called. the command handler will use a call back function to store the ping's values.
            // If that callback takes longer to arrive than the YIELD_TO_OTHER_TASK() issued from START_PING_TARGET
            // we can safely assume the ping has timed out.
            AP_PRINTLN(F("{AP 4: Ping timeout}"));
            p_los_blocked = true; 
            p_state = STATE_EVALUATE_LOS;
            break;

        case STATE_EVALUATE_LOS:
            if( p_los_blocked ) // If the ping shows the path blocked. start a scan
            {
                p_state = STATE_TRIGGER_SCAN;
                return YIELD_TO_OTHER_TASK(0);     
            }

            AP_PRINTLN(F("{AP 5}"));
            {
                cMapData::COORD origin;
                origin.x = cLocationTracker::getX().toMM();
                origin.y = cLocationTracker::getY().toMM();

                cMapData::COORD target;
                target.x = p_target_x;
                target.y = p_target_y;

                cRayCaster::requestIntersectionCheck(origin, target);
                p_state = STATE_WAIT_FOR_LOS;
            }
            return YIELD_TO_OTHER_TASK(0);

        case STATE_WAIT_FOR_LOS:
            if (cRayCaster::working())
            {
                return YIELD_TO_OTHER_TASK(AUTOPILOT_POLLING_WAIT);
            }

            if (cRayCaster::isBlocked())
            {
                AP_PRINTLN(F("{AP 6 sweep}"));
                p_state = STATE_TRIGGER_SCAN;
            }
            else
            {
                AP_PRINTLN(F("{AP 6 moving}"));
                p_state = STATE_TRAVEL;
            }
            break;

        case STATE_TRIGGER_SCAN:
            AP_PRINTLN(F("{AP 7}"));
            cUSScan::StartScan();
            p_state = STATE_WAIT_FOR_SCAN;
            return YIELD_TO_OTHER_TASK(SCAN_SERVO_WAIT);

        case STATE_WAIT_FOR_SCAN:
            if (cUSScan::working())
            {
                return YIELD_TO_OTHER_TASK(SCAN_POLLING_WAIT);
            }
            AP_PRINTLN(F("{AP 8}"));
            p_state = STATE_GENERATE_WAYPOINTS;
            break;

        case STATE_GENERATE_WAYPOINTS:
            AP_PRINTLN(F("{AP 9}"));
            
            // Asynchronously engage the corner waypoint generator state machine
            cWaypointGenerator::startProcessing();
            p_state = STATE_WAIT_FOR_WAYPOINTS;
            [[fallthrough]];

        case STATE_WAIT_FOR_WAYPOINTS:
            if (cWaypointGenerator::working())
            {
                return YIELD_TO_OTHER_TASK(WAYPOINT_POLLING_WAIT);
            }
            AP_PRINTLN(F("{AP 10}"));
            p_state = STATE_SELECT_WAYPOINT;
            break;

        case STATE_SELECT_WAYPOINT:
            AP_PRINTLN(F("{AP 11}"));
            cPathFinder::startSearch(p_target_x, p_target_y);
            p_state = STATE_WAIT_FOR_PATHFINDER;
            return YIELD_TO_OTHER_TASK(0);

        case STATE_WAIT_FOR_PATHFINDER:
            if (cPathFinder::working())
            {
                return YIELD_TO_OTHER_TASK(POLL_ADJ_TIME);
            }
            AP_PRINT(F("{AP 12: "));
            if (cPathFinder::hasFoundPath())
            {
                AP_PRINTLN(F("Path Found}"));
                s_command_struct tracking_pkt = cPathFinder::getPrebuiltPacket();
                tracking_pkt.drive.speed = p_target_speed;
                cCommand_Handler::push(tracking_pkt);
                p_state = STATE_TRAVEL;
            }
            else
            {
                AP_PRINTLN(F("Failed}"));
                p_state = STATE_ERROR;
            }
            break;

        case STATE_TRAVEL:
            // Lock the servo onto the current travel vector and arm the background
            // braking-fence safety monitor for the duration of physical travel.
            {
                AP_PRINTLN(F("{AP 13}"));

                FixedPointReal curr_x = cLocationTracker::getX();
                FixedPointReal curr_y = cLocationTracker::getY();
                FixedPointReal tgt_x = FixedPointReal(p_target_x).toMeters();
                FixedPointReal tgt_y = FixedPointReal(p_target_y).toMeters();

                FixedPointReal dx = tgt_x - curr_x;
                FixedPointReal dy = tgt_y - curr_y;

                int16_t heading = FixedPointReal::atan2(dy, dx);
                if (heading < 0)   heading = 0;
                if (heading > 180) heading = 180;

                p_travel_heading = heading;
                cSerial_Handler::N_5(1, (uint16_t&)p_travel_heading, SRC_AUTOPILOT);
            }

            p_braking_fence_armed = true;
            p_brake_engaged       = false;
            p_travel_started      = false;
            p_state = STATE_BRAKING;
            return YIELD_TO_OTHER_TASK(0);

        case STATE_BRAKING:
            // Keep the servo locked onto the travel vector while physically moving.
            cSerial_Handler::N_5(1, (uint16_t&)p_travel_heading, SRC_AUTOPILOT);

            // Throttle background ultrasonic pings: only fire when the previous
            // ping transaction has completed (cleared in reportObstacleCheckResult).
            if (!p_safety_ping_pending)
            {
                cSerial_Handler::N_21(1, SRC_AUTOPILOT);
                p_safety_ping_pending = true;
                return YIELD_TO_OTHER_TASK(0);
            }

            if (p_brake_engaged)
            {
                // E-stop active: hold position and wait for the path to clear.
                // Release only once the obstacle is beyond threshold + hysteresis.
                if (p_safety_ping_distance > FPR_RAW(BRAKING_FENCE_THRESHOLD + BRAKING_FENCE_HYSTERESIS))
                {
                    p_brake_engaged = false;
                    AP_PRINTLN(F("{AP 14}"));
                    p_state = STATE_ORIENT_SENSOR;
                }
                return YIELD_TO_OTHER_TASK(0);
            }

            // Not braking: trip the fence if an obstacle sits inside the threshold.
            // Ignore a 0 mm reading (no valid measurement yet).
            if (p_safety_ping_distance > FPR_RAW(0.0) &&
                p_safety_ping_distance < FPR_RAW(BRAKING_FENCE_THRESHOLD))
            {
                AP_PRINTLN(F("{AP 14:Pausing}"));
                s_command_struct pause_pkt;
                pause_pkt.cmd = DRIVE_PAUSE;
                pause_pkt.source_id = SRC_AUTOPILOT;
                cCommand_Handler::push(pause_pkt);
                p_brake_engaged = true;
                return YIELD_TO_OTHER_TASK(0);
            }

            // Leg complete: drive finished, hand off to the arrival check.
            // Track that the drive has started for this travel leg so we don't
            // declare arrival before the drive has actually begun.
            if (cCalibrated_Drive::working())
            {
                p_travel_started = true;
            }

            if (p_travel_started && !cCalibrated_Drive::working())
            {
                p_state = STATE_WAIT_FOR_ARRIVAL;
            }
            return YIELD_TO_OTHER_TASK(0);

        case STATE_WAIT_FOR_ARRIVAL:
            if (cCalibrated_Drive::working())
            {
                return YIELD_TO_OTHER_TASK(CAL_RAMP_CYCLE_TIME);
            }
            AP_PRINTLN(F("{AP 15}"));

            {
                FixedPointReal curr_x = cLocationTracker::getX();
                FixedPointReal curr_y = cLocationTracker::getY();
                FixedPointReal tgt_x = FixedPointReal(p_target_x).toMeters();
                FixedPointReal tgt_y = FixedPointReal(p_target_y).toMeters();

                FixedPointReal dx = tgt_x - curr_x;
                FixedPointReal dy = tgt_y - curr_y;
                FixedPointReal dist_to_final = (dx * dx + dy * dy).sqrt();

                // If within an acceptable arrival tolerance (e.g., 20mm), we are officially done
                AP_PRINT( F("{AP 15:") ); 
                AP_PRINT_FPR(dist_to_final); 
                AP_PRINTLN( F(" m}") );                    
                if (dist_to_final <= FPR_RAW(AUTOPILOT_ARRIVAL_TOLERANCE))
                {
                    p_state = STATE_TARGET_REACHED;
                }
                else
                {
                    // LOG INSTRUCTION 1.5 SYSTEMATIC CLEANUP:
                    // Leg finished but target not reached yet. Scrub transient nav points
                    // and loop back to re-verify surroundings for the next step.
                    for (uint8_t slot = 0; slot < MAP_DATA_SIZE_WAYPOINT_LIST; slot++)
                    {
                        if (cMapData::waypoint_list[slot].is_nav_point)
                        {
                            cMapData::waypoint_list[slot].active       = false;
                            cMapData::waypoint_list[slot].is_nav_point = false;
                            cMapData::waypoint_list[slot].flag_bits    = 0;
                        }
                    }
                    
                    AP_PRINTLN(F("{AP 15:finished}"));
                    p_state = STATE_ORIENT_SENSOR;
                }
            }
            break;

        case STATE_TARGET_REACHED:
            AP_PRINTLN(F("{AP 16 Destination reached successfully}"));
            p_target_set = false;
            p_state = STATE_IDLE;
            break;

        case STATE_ERROR:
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
    p_state = STATE_ORIENT_SENSOR;
    AP_PRINT( F( "{AP setTarget: " ) );
    AP_PRINT( x );
    AP_PRINT( F( ", " ) );
    AP_PRINT( y );
    AP_PRINTLN( F( "}" ) );
}

void cAutoPilot::reportObstacleCheckResult(bool blocked, FixedPointReal distance)
{
    if( p_state == STATE_WAIT_FOR_PING )
    {
        AP_PRINT( F( "{AP 4 Results: " ) );
        if( !blocked )
        {
            AP_PRINT( F( "clear " ) );
        } else {
            AP_PRINT( F( "blocked " ) );
        }
        AP_PRINT( distance.toMM() );
        AP_PRINTLN( F("}") );
    }
    p_los_blocked           = blocked;
    p_safety_ping_distance  = distance;
    p_safety_ping_pending   = false;
    if (p_state == STATE_WAIT_FOR_PING)
    {
        p_state = STATE_EVALUATE_LOS;
    }
}

void cAutoPilot::abort()
{
    // Reset the autopilot state machine.
    p_state         = STATE_IDLE;
    p_target_set    = false;
    p_los_blocked   = false;

    // Clear the braking-fence safety monitor so no stale brake or pending ping lingers.
    p_braking_fence_armed   = false;
    p_brake_engaged         = false;
    p_safety_ping_pending   = false;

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
