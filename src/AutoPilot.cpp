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
bool                cAutoPilot::p_los_blocked   = false;

cAutoPilot::~cAutoPilot() {}

void cAutoPilot::setup()
{
    p_state         = STATE_IDLE;
    p_target_x      = 0;
    p_target_y      = 0;
    p_target_speed  = 0;
    p_target_set    = false;
    p_los_blocked   = false;
}

uint32_t cAutoPilot::loop()
{
    switch (p_state)
    {
        case STATE_IDLE:
            return YIELD_TO_OTHER_TASK(WAYPOINT_POLLING_WAIT);

        case STATE_ORIENT_SENSOR:
            AP_PRINTLN(F("(AutoPilot) Step Init: Orienting sensor to target..."));
            {
                FixedPointReal current_x = cLocationTracker::getX();
                FixedPointReal current_y = cLocationTracker::getY();
                
                FixedPointReal target_x(p_target_x);
                FixedPointReal target_y(p_target_y);

                FixedPointReal dx = target_x - current_x;
                FixedPointReal dy = target_y - current_y;

                int16_t target_theta = FixedPointReal::atan2(dy, dx); 
                int16_t servo_cmd_angle = target_theta - (int16_t)cLocationTracker::getTheta();
                
                if (servo_cmd_angle < 0)   servo_cmd_angle = 0;
                if (servo_cmd_angle > 180) servo_cmd_angle = 180;

                cSerial_Handler::N_5(1, (uint16_t&)servo_cmd_angle, SRC_AUTOPILOT);
            }
            p_state = STATE_WAIT_FOR_SERVO;
            return YIELD_TO_OTHER_TASK(OBJ_MAPPER_SERVO_WAIT);

        case STATE_WAIT_FOR_SERVO:
            p_state = STATE_PING_TARGET;
            break;

        case STATE_PING_TARGET:
            AP_PRINTLN(F("(AutoPilot) Triggering direct obstacle check ping..."));
            cSerial_Handler::N_21(1, SRC_AUTOPILOT); 
            p_state = STATE_WAIT_FOR_PING;
            return YIELD_TO_OTHER_TASK(ULTRASONIC_ECHO_TIMEOUT);

        case STATE_WAIT_FOR_PING:
            AP_PRINTLN(F("(AutoPilot) Warning: Ping timeout. Assuming path is blocked for safety."));
            p_los_blocked = true; 
            p_state = STATE_EVALUATE_LOS;
            break;

        case STATE_EVALUATE_LOS:
            AP_PRINTLN(F("(AutoPilot) Handing line-of-sight test to RayCaster..."));
            {
                cMapData::COORD origin;
                origin.x = (int16_t)(cLocationTracker::getX());
                origin.y = (int16_t)(cLocationTracker::getY());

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
                return YIELD_TO_OTHER_TASK(POLL_ADJ_TIME);
            }

            if (cRayCaster::isBlocked())
            {
                AP_PRINTLN(F("(AutoPilot) RayCaster confirmed an obstruction! Launching sweep..."));
                p_state = STATE_TRIGGER_SCAN;
            }
            else
            {
                AP_PRINTLN(F("(AutoPilot) RayCaster confirmed path is clear. Moving straight ahead..."));
                p_state = STATE_TRAVEL;
            }
            break;

        case STATE_TRIGGER_SCAN:
            cUSScan::StartScan();
            p_state = STATE_WAIT_FOR_SCAN;
            return YIELD_TO_OTHER_TASK(OBJ_MAPPER_SERVO_WAIT);

        case STATE_WAIT_FOR_SCAN:
            if (cUSScan::working())
            {
                return YIELD_TO_OTHER_TASK(OBJ_MAPPER_POLLING_WAIT);
            }
            p_state = STATE_GENERATE_WAYPOINTS;
            break;

        case STATE_GENERATE_WAYPOINTS:
            AP_PRINTLN(F("(AutoPilot) Analyzing scan point clouds. Building waypoint array..."));
            
            // Asynchronously engage the corner waypoint generator state machine
            cWaypointGenerator::startProcessing();
            p_state = STATE_WAIT_FOR_WAYPOINTS;
            [[fallthrough]];

        case STATE_WAIT_FOR_WAYPOINTS:
            if (cWaypointGenerator::working())
            {
                return YIELD_TO_OTHER_TASK(WAYPOINT_POLLING_WAIT);
            }
            p_state = STATE_SELECT_WAYPOINT;
            break;

        case STATE_SELECT_WAYPOINT:
            AP_PRINTLN(F("(AutoPilot) Launching global greedy path search..."));
            cPathFinder::startSearch(p_target_x, p_target_y);
            p_state = STATE_WAIT_FOR_PATHFINDER;
            return YIELD_TO_OTHER_TASK(0);

        case STATE_WAIT_FOR_PATHFINDER:
            if (cPathFinder::working())
            {
                return YIELD_TO_OTHER_TASK(POLL_ADJ_TIME);
            }

            if (cPathFinder::hasFoundPath())
            {
                s_command_struct tracking_pkt = cPathFinder::getPrebuiltPacket();
                cCommand_Handler::push(tracking_pkt);
                p_state = STATE_TRAVEL;
            }
            else
            {
                p_state = STATE_ERROR;
            }
            break;

        case STATE_TRAVEL:
            p_state = STATE_WAIT_FOR_ARRIVAL;
            return YIELD_TO_OTHER_TASK(CAL_RAMP_CYCLE_TIME);

        case STATE_WAIT_FOR_ARRIVAL:
            // FIX 1: Replaced non-existent isMoving tracker with your drive task hook
            if (cCalibrated_Drive::working())
            {
                return YIELD_TO_OTHER_TASK(CAL_RAMP_CYCLE_TIME);
            }

            // FIX 2: Replaced non-existent reached() call with an inline spatial distance check
            {
                FixedPointReal curr_x = cLocationTracker::getX();
                FixedPointReal curr_y = cLocationTracker::getY();
                FixedPointReal tgt_x(p_target_x);
                FixedPointReal tgt_y(p_target_y);

                FixedPointReal dx = tgt_x - curr_x;
                FixedPointReal dy = tgt_y - curr_y;
                FixedPointReal dist_to_final = (dx * dx + dy * dy).sqrt();

                // If within an acceptable arrival tolerance (e.g., 20mm), we are officially done
                if (dist_to_final <= FPR_RAW(20.0))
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
                    
                    AP_PRINTLN(F("(AutoPilot) Leg finished. Stale nav points scrubbed. Recentering sensor..."));
                    p_state = STATE_ORIENT_SENSOR;
                }
            }
            break;

        case STATE_TARGET_REACHED:
            AP_PRINTLN(F("(AutoPilot) Destination reached successfully. Returning to idle."));
            p_target_set = false;
            p_state = STATE_IDLE;
            break;

        case STATE_ERROR:
        default:
            p_target_set = false;
            p_state = STATE_IDLE;
            break;
    }

    return YIELD_TO_OTHER_TASK(0);
}

bool cAutoPilot::working()
{
    return (p_state != STATE_IDLE) || p_target_set;
}

void cAutoPilot::setTarget(int16_t x, int16_t y, FixedPointReal speed)
{
    p_target_x = x;
    p_target_y = y;
    p_target_speed = speed;
    p_target_set = true;
    p_state = STATE_ORIENT_SENSOR;
}

void cAutoPilot::reportObstacleCheckResult(bool blocked)
{
    p_los_blocked = blocked;
    if (p_state == STATE_WAIT_FOR_PING)
    {
        p_state = STATE_EVALUATE_LOS;
    }
}
