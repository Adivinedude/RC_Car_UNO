#include "src/Serial_Handler.h"
#include "src/Calibrated_Drive.h"
#include "src/IR_Handler.h"
#include "src/useful_functions.h"
#include "src/PollingScheduler.h"
#include "src/Servo_Driver.h"
#include "src/UltraSonic_Handler.h"
#include "src/USScan.h"
#include "src/RANSAC.h"
#include "src/AutoPilot.h"
#include "src/WaypointGenerator.h"
#include "src/RayCaster.h"
#include "src/PathFinder.h"
#include "src/LocationTracker.h"

// #include <Adafruit_NeoPixel.h>

#ifdef CALIBRATE_ROBOT
    #include <EEPROM.h>
    #define BATTERY_ADDRESS 0
    FixedPointReal BatteryVoltage;
    bool eeprom_save_flag = false;
#endif

// robot dimensions
// 263 x 145 x 80 mm
uint32_t led_color = 0;

// Adafruit_NeoPixel GRB_LED(1, 4, NEO_GRB + NEO_KHZ800);

#ifdef DEBUG_USING_SERIAL
    void serial_wait()
    {
        for( ; Serial.availableForWrite() < 10; )
        {
        }
    }
#endif

ISR(PCINT0_vect)
{
    cUltraSonic_Handler::PinChangeIntrrupt();
    cIR_Handler::PinChangeInterrupt();
}

void setup() {
    TIMSK0 &= ~(1 << TOIE0);
  // put your setup code here, to run once:
    Serial.begin(9600);

    // GRB_LED.begin();
    // GRB_LED.setBrightness(25);
    // GRB_LED.show();

    DDRD &= ~(1<<PD2);  // pinMode(2, INPUT );

    ReadBatteryVoltage_setup();
    PollingScheduler::begin();

    #ifdef CALIBRATE_ROBOT
        EEPROM.get( BATTERY_ADDRESS, BatteryVoltage );
        Serial.print( "Battery ");
        Serial.println( BatteryVoltage );
    #else
        // task 0
        #ifndef DISABLE_IR_REMOTE
            cIR_Handler::setup();
            PollingScheduler::addTask( cIR_Handler::loop, 20 );
        #endif
        // task 1
        cSerial_Handler::setup();
        PollingScheduler::addTask( cSerial_Handler::loop, 300 );

        // task 2
        PollingScheduler::addTask( cCommand_Handler::loop, 20 );
        
        // task 3
        cCalibrated_Drive::setup();
        PollingScheduler::addTask( cCalibrated_Drive::loop, 20 );

        // task 4
        cServo_Driver::setup();
        PollingScheduler::addTask( cServo_Driver::loop, 30 );

        // task 5
        cUltraSonic_Handler::setup();
        PollingScheduler::addTask( cUltraSonic_Handler::loop, 100 );

        // task 6
        PollingScheduler::addTask( cUSScan::loop, 0 );

        // task 7
        cRansac::Setup( RANSAC_MIN_DISTANCE );
        PollingScheduler::addTask( cRansac::loop, 0);

        // task 8 - Autopilot
        cAutoPilot::setup();
        PollingScheduler::addTask( cAutoPilot::loop, 0);

        // task 9 - WaypointGenerator
        cWaypointGenerator::setup();
        PollingScheduler::addTask( cWaypointGenerator::loop, 0);

        // task 10 - Asynchronous Ray Intersection Caster
        cRayCaster::setup();
        PollingScheduler::addTask( cRayCaster::loop, 0);

        // task 11 - Greedy Global Backtrack Path Planner
        cPathFinder::setup();
        PollingScheduler::addTask( cPathFinder::loop, 0); 

        // task 12 - Location Tracker
        cLocationTracker::setup();
        PollingScheduler::addTask( cLocationTracker::loop, 0 );

    #endif

    Serial.println("Ready");
}

uint32_t led_timer = 0;

void loop() {
    #ifdef PROFILER
        static uint32_t report_time = 0;
    #endif


    #ifdef PROFILER
        if( time_ticks - report_time > (PROFILER * 2000000) )
        {
            report_time = time_ticks;
            uint16_t duration, late;
            Serial.print( F( "\r\ntask duration :") );
            Serial.println( time_ticks / 2000 );
            for( uint8_t i = 0; i < POLL_MAX_TASK; i++ )
            {
                if( PollingScheduler::getMetrics( i, duration, late ) )
                {
                    Serial.print( i );
                    Serial.print( ':' );
                    Serial.print( duration );
                    Serial.print( F( "\t:" ) );
                    Serial.println( late );
                }
            }
        }
    #endif

    #ifdef CALIBRATE_ROBOT
        // Special build, bypasses fancy bells and whistles, 
        // allowing you to use the IR remote to directly write PWM per left and right wheels.
        // while maintaing basic commands. Fwd, Rev, Left, Right, Stop
        // Battery voltage is stored in EEPROM at the end of each command and printed during mcu startup.
        if( cCalibrated_Drive::working() )
        {
            eeprom_save_flag = 1;
            BatteryVoltage = ReadBatteryVoltage();
        }
        if( eeprom_save_flag && !cCalibrated_Drive::working() )
        {
            eeprom_save_flag = 0;
            Serial.print("Saving Battery:");
            Serial.println(BatteryVoltage);

            EEPROM.put( BATTERY_ADDRESS, BatteryVoltage );
        }

    #else
        PollingScheduler::loop();
        #ifdef DEBUG_USING_SERIAL
            serial_wait();
        #endif
    #endif
    MLOOP_PRINTLN('e');
}