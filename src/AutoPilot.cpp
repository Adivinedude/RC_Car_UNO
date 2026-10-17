#include "AutoPilot.h"
#include "USScan.h"
#include "LocationTracker.h"
#include "Command_Handler.h"
#include "Serial_Handler.h"
#include "WaypointGenerator.h"
#include "RayCaster.h"
#include "PathFinder.h"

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
    // TODO: autopilot initialization (to be implemented)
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
                // 1. Gather Current Position Vectors
                FixedPointReal current_x = cLocationTracker::getX();
                FixedPointReal current_y = cLocationTracker::getY();
                
                // 2. Scale Millimeter Destination Coordinates into Q14 Space
                FixedPointReal target_x(p_target_x);
                FixedPointReal target_y(p_target_y);

                // 3. Compute Distance Delta Offsets
                FixedPointReal dx = target_x - current_x;
                FixedPointReal dy = target_y - current_y;

                // 4. Calculate Absolute Global Vector Heading (Returns native integer degrees)
                int16_t target_theta = FixedPointReal::atan2(dy, dx); 
                
                // 5. Transform Global Heading to Local Servo Command Relative to Robot Frame
                int16_t servo_cmd_angle = target_theta - (int16_t)cLocationTracker::getTheta();
                
                // 6. Enforce Physical Actuator Bounds Constraints (0° Right, 90° Centered, 180° Left)
                if (servo_cmd_angle < 0)   servo_cmd_angle = 0;
                if (servo_cmd_angle > 180) servo_cmd_angle = 180;

                // 7. Dispatch Signal to Core Hardware Handler
                cSerial_Handler::N_5(1, (uint16_t&)servo_cmd_angle, SRC_AUTOPILOT);
            }
            p_state = STATE_WAIT_FOR_SERVO;
            return YIELD_TO_OTHER_TASK(OBJ_MAPPER_SERVO_WAIT);

        case STATE_WAIT_FOR_SERVO:
            // TODO OPTIMIZATION: This state is redundant because the previous state's
            // YIELD_TO_OTHER_TASK(OBJ_MAPPER_SERVO_WAIT) guarantees the task will not
            // resume until the physical servo has already completed its movement. 
            // This state can be removed in a future cleanup by having STATE_ORIENT_SENSOR
            // set p_state directly to STATE_PING_TARGET before it yields.
            p_state = STATE_PING_TARGET;
            break;

        case STATE_PING_TARGET:
            AP_PRINTLN(F("(AutoPilot) Triggering direct obstacle check ping..."));
            
            // 1.2) Take measurement (Ultra Sonic Ping) via core peripheral interface
            // Passing 1 for obstacle check, routed from SRC_AUTOPILOT
            cSerial_Handler::N_21(1, SRC_AUTOPILOT); 
            
            p_state = STATE_WAIT_FOR_PING;
            
            // Safe timeout yield. If the callback fires before 56ms, it overrides this state.
            // If the sensor echoes completely fail, the task wakes up here after 28ms to handle it.
            return YIELD_TO_OTHER_TASK(ULTRASONIC_ECHO_TIMEOUT);

        case STATE_WAIT_FOR_PING:
            // TODO OPTIMIZATION: Under normal operational conditions, the cCommand_Handler 
            // will execute the reportObstacleCheckResult() callback, which forces p_state 
            // directly to STATE_EVALUATE_LOS, bypassing this block entirely.
            // If we land here, it means an ultrasonic timeout occurred (no echo returned).
            AP_PRINTLN(F("(AutoPilot) Warning: Ping timeout. Assuming path is blocked for safety."));
            p_los_blocked = true; 
            p_state = STATE_EVALUATE_LOS;
            break;

        case STATE_EVALUATE_LOS:
            AP_PRINTLN(F("(AutoPilot) Handing line-of-sight test to RayCaster..."));
            {
                // Pack our current tracker origin and final milestone target parameters
                cMapData::COORD origin;
                origin.x = (int16_t)(cLocationTracker::getX().getRaw() >> 14);
                origin.y = (int16_t)(cLocationTracker::getY().getRaw() >> 14);

                cMapData::COORD target;
                target.x = p_target_x;
                target.y = p_target_y;

                // Fire asynchronous dispatch query request 
                cRayCaster::requestIntersectionCheck(origin, target);
                
                p_state = STATE_WAIT_FOR_LOS;
            }
            return YIELD_TO_OTHER_TASK(0); // Immediately let other processes capture the next slice

        case STATE_WAIT_FOR_LOS:
            // Dynamic polling loop. Wait until RayCaster finishes evaluating the 20 object slots
            if (cRayCaster::working())
            {
                // Yield briefly back to the scheduler core loop
                return YIELD_TO_OTHER_TASK(POLL_ADJ_TIME);
            }

            // Harvest the completed tracking verdict safely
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
            // 1.3.1) Scan view and log objects (Object Mapper) via hardware sweep routines
            cUSScan::StartScan();
            p_state = STATE_WAIT_FOR_SCAN;
            return YIELD_TO_OTHER_TASK(OBJ_MAPPER_SERVO_WAIT);

        case STATE_WAIT_FOR_SCAN:
            // Hold loop execution execution threads non-blockingly while cUSScan fills array data structures
            if ( cUSScan::working() )
            {
                return YIELD_TO_OTHER_TASK(OBJ_MAPPER_POLLING_WAIT);
            }
            p_state = STATE_GENERATE_WAYPOINTS;
            break;

        case STATE_GENERATE_WAYPOINTS:
            AP_PRINTLN(F("(AutoPilot) Analyzing scan point clouds. Building waypoint array..."));
            // 1.3.2) Generate waypoints (Object Mapper / Waypoint Generator)
            /*commented out to compile code*/ //cWaypointGenerator::ProcessAndBuildWaypoints(p_target_x, p_target_y);
            p_state = STATE_SELECT_WAYPOINT;
            break;

        case STATE_SELECT_WAYPOINT:
            AP_PRINTLN(F("(AutoPilot) Launching global greedy path search..."));
            
            // Trigger your asynchronous cPathFinder task using current target parameters
            cPathFinder::startSearch(p_target_x, p_target_y);
            
            p_state = STATE_WAIT_FOR_PATHFINDER;
            return YIELD_TO_OTHER_TASK(0); // Immediately let cPathFinder claim this processing slice

        case STATE_WAIT_FOR_PATHFINDER:
            if (cPathFinder::working())
            {
                return YIELD_TO_OTHER_TASK(POLL_ADJ_TIME);
            }

            if (cPathFinder::hasFoundPath())
            {
                // Harvest the pre-populated structure cleanly from cPathFinder memory slots
                s_command_struct tracking_pkt = cPathFinder::getPrebuiltPacket();
                
                // Dispatch directly to the main scheduler hardware pipeline buffer array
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
            // Non-blocking location calculation verification check loop
            if (0)/*commented out to compile code*/ //(cLocationTracker::isMoving())
            {
                return YIELD_TO_OTHER_TASK(CAL_RAMP_CYCLE_TIME);
            }

            // Confirm destination alignment matches baseline boundaries
            if (0)/*commented out to compile code*/ //(cLocationTracker::reached(p_target_x, p_target_y))
            {
                p_state = STATE_TARGET_REACHED;
            }
            else
            {
                // 1.5) GoTo instruction 1.1: Recenter and verify line of sight for next step legs
                p_state = STATE_ORIENT_SENSOR;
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
    
    // If the autopilot is waiting for the ping result, advance it immediately
    if (p_state == STATE_WAIT_FOR_PING)
    {
        p_state = STATE_EVALUATE_LOS;
    }
}