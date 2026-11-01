#include "../config.h"
#include "Command_Handler.h"
#include "Calibrated_Drive.h"
#include "Serial_Handler.h"
#include "Servo_Driver.h"
#include "UltraSonic_Handler.h"
#include "USScan.h"
#include "AutoPilot.h"

enum COMMAND_HANDLER_STATES 
{
    CH_IDLE             = 0x00,
    CH_PAUSE            = 0x01,
    CH_WAIT_FOR_SENSOR  = 0x02
};

// Static storage instantiation
uint8_t cCommand_Handler::p_state = CH_IDLE;
FixedFIFO< s_command_struct, COMMAND_HANDLER_FIFO_SIZE> cCommand_Handler::p_fifo;

s_pending_request cCommand_Handler::p_registry[REGISTRY_MAX_PENDING];
uint8_t           cCommand_Handler::p_registry_count = 0;

void cCommand_Handler::push( s_command_struct s )
{
    switch( s.cmd )
    {
        case 0x11:
        case 0x0F:
            break;
        default:
            CMD_PRINT( F( "CH PUSH cmd: 0x" ) );
            CMD_PRINTX( s.cmd, HEX );
            CMD_PRINT( F( " source: 0x" ) );
            CMD_PRINTX( s.source_id, HEX );
            CMD_PRINT( F( " payload: 0x" ) );
            CMD_PRINTHEX( s.raw_payload[0] );
            CMD_PRINTHEX( s.raw_payload[1] );
            CMD_PRINTLN( F( "" ) );
    }

    // --- ROUTE GROUP 1: High-Priority Immediate Jogs (Distance == 0) ---
    if (s.cmd < DRIVE_EOL && s.drive.distance == FPR_RAW(0))
    {
        CMD_PRINTLN( F( "CH GROUP 1" ) );
        cCalibrated_Drive::cmd( s.cmd, s.drive.distance, s.drive.speed );
        if (s.source_id == SRC_SERIAL) 
        {
            cSerial_Handler::send_ok();
        }
        return;
    }

    // --- ROUTE GROUP 2: Immediate Actuators (Servos) ---
    if (s.cmd == CMD_SERVO_JOG)
    {
        // CMD_PRINTLN( F( "CH GROUP 2" ) );
        if (s.servo_angle.id == 1)
        {
            // Maps 0-180 degrees into a clean 0-255 universal hardware value
            uint8_t scaled_val = static_cast<uint8_t>((FixedPointReal)s.servo_angle.angle * FPR_RAW(255.0 / 180.0));
            cServo_Driver::SetPosition( scaled_val );
        }
        if (s.source_id == SRC_SERIAL) cSerial_Handler::send_ok();
        return;
    }
    
    if (s.cmd == CMD_SERVO_MOVE)
    {
        cServo_Driver::Move( s.servo_cmd.cmd );
    }

    // --- ROUTE GROUP 3: Unique Sensor Transaction Verification (Deduplication) ---
    if (s.cmd == CMD_ULTRASONIC_CHECK)
    {
        // CMD_PRINTLN( F( "CH GROUP 3" ) );
        // Safety boundary check to prevent out-of-bounds registry corruption
        if (p_registry_count >= REGISTRY_MAX_PENDING)
        {
            return; 
        }

        // UNIQUE PROCESS CHECK SCANNER: Look through the registry for duplicate requests
        bool transaction_already_active = (p_registry_count > 0);

        // Add this specific subscriber to our broadcast distribution ledger
        p_registry[p_registry_count].source_id = s.source_id;
        p_registry[p_registry_count].request_type = s.sensor.type;
        p_registry_count++;

        // If a transaction is already active in background, exit early without disturbing the hardware
        if (transaction_already_active)
        {
            return;
        }

        // If list was completely empty, we trigger the physical hardware pulse immediately
        cUltraSonic_Handler::Startmeasurement();
        p_state |= CH_WAIT_FOR_SENSOR;
        return;
    }

    // --- ROUTE GROUP 4: Sequential State Kinematics & Global Triggers ---
    CMD_PRINTLN( F( "CH GROUP 4" ) );
    switch( s.cmd )
    {
        case DRIVE_PAUSE:
            CMD_PRINTLN( F( "CH PAUSE" ) );

            if( p_state & CH_PAUSE ) {
                cCalibrated_Drive::cmd( DRIVE_RESUME );
                CMD_PRINTLN( F( "DRIVE RESUME" ) );

            } else {
                cCalibrated_Drive::cmd( DRIVE_PAUSE );
                CMD_PRINTLN( F( "DRIVE PAUSE" ) );
            }
            p_state ^= CH_PAUSE;
            if (s.source_id == SRC_SERIAL) cSerial_Handler::send_ok();
            break;

        case DRIVE_STOP:
            CMD_PRINTLN( F( "CH STOP" ) );
            p_fifo.clear(); 
            cCalibrated_Drive::cmd( DRIVE_STOP );
            if (s.source_id == SRC_SERIAL) cSerial_Handler::send_ok();
            break;

        default:
            // Stash sequential path legs here safely
            CMD_PRINTLN( F( "CH fifo appended" ) );
            p_fifo.push( s );        
    }
}

uint32_t cCommand_Handler::loop()
{  
    // --- STATE: Non-Blocking Telemetry Broadcast Delivery ---
    if (p_state & CH_WAIT_FOR_SENSOR)
    {
        if (cUltraSonic_Handler::measurement.status & cUltraSonic_Handler::STATUS::DONE)
        {
            // MULTIPLEXED DELIVERY LOOP: Iterate across all registered listeners
            for (uint8_t i = 0; i < p_registry_count; i++)
            {
                // Deliver specifically to the Serial architecture
                if (p_registry[i].source_id == SRC_SERIAL)
                {
                    if (p_registry[i].request_type == 1) // Obstacle binary evaluation flag
                    {
                        // Deduce presence if distance is below an arbitrary threshold
                        if (cUltraSonic_Handler::measurement.distance < FPR_RAW(ULTRASONIC_OBSTACLE_DISTANCE)) {
                            cSerial_Handler::send_message( F("_true") );
                        } else {
                            cSerial_Handler::send_message( F("_false") );
                        }
                    }
                    else if (p_registry[i].request_type == 2) // Raw Numeric Distance output
                    {
                        if (cSerial_Handler::token_pointers[T_ID])
                        {
                            Serial.print('{');
                            Serial.print((char*)cSerial_Handler::token_pointers[T_ID]);
                            cUltraSonic_Handler::measurement.distance.toMM();
                            Serial.print('}');
                        }
                    }
                }
                
                // Deliver specifically to the Ultra Sonic Scanner Module
                else if (p_registry[i].source_id == SRC_US_SCANNER)
                {
                    cUSScan::ReportUSMeasurement( cUltraSonic_Handler::measurement.distance );
                }

                // Deliver specifically to the AutoPilot Module
                else if (p_registry[i].source_id == SRC_AUTOPILOT )
                {
                    // Deduce presence if distance is below an arbitrary threshold
                    cAutoPilot::reportObstacleCheckResult( cUltraSonic_Handler::measurement.distance < FPR_RAW(ULTRASONIC_OBSTACLE_DISTANCE),
                                                           cUltraSonic_Handler::measurement.distance );
                }
            }

            // Flush the registration array list clean and clear out of wait mode
            p_registry_count = 0;
            p_state &= ~CH_WAIT_FOR_SENSOR;
        }
        
        // Yield 2000 half-microsecond ticks (1ms) before polling the hardware register again
        return 2000; 
    }

    // --- STATE: Path Sequence Processing ---
    if( !cCalibrated_Drive::working() && !(p_state & CH_PAUSE) )   
    {
        s_command_struct s;
        if( p_fifo.pop( s ) )
        {
            CMD_PRINT( F( "CH pop cmd: 0x" ) );
            CMD_PRINTX( s.cmd, HEX );
            // CMD_PRINT( F( " source: 0x" ) );
            // CMD_PRINTX( s.source_id, HEX );
            // CMD_PRINT( F( " payload: 0x" ) );
            // CMD_PRINTHEX( s.raw_payload[0] );
            // CMD_PRINTHEX( s.raw_payload[1] );
            // CMD_PRINTLN( F( "" ) );
            CMD_PRINT( F( "\n  dist: " ) );
            CMD_PRINT_FR4(s.drive.distance);
            CMD_PRINT( F( "\n  speed: " ) );
            CMD_PRINT_FR4(s.drive.speed);
            CMD_PRINTLN( F( "" ) );
            cCalibrated_Drive::cmd( s.cmd, s.drive.distance, s.drive.speed );
            if (s.source_id == SRC_SERIAL) cSerial_Handler::send_ok();
        }
    }
    return 0;
}
