#include "src/Serial_Handler.h"
#include "src/Calibrated_Drive.h"
#include "src/IR_Handler.h"
#include "src/useful_functions.h"
#include "src/PollingScheduler.h"
#include "src/Servo_Driver.h"
#include "src/UltraSonic_Handler.h"
#include "src/object_mapper.h"
// #include <Adafruit_NeoPixel.h>

#ifdef CALIBRATE_ROBOT
    #include <EEPROM.h>
    #define BATTERY_ADDRESS 0
    FixedPointReal_4 BatteryVoltage;
    bool eeprom_save_flag = false;
#endif

// robot dimensions
// 263 x 145 x 80 mm
uint32_t led_color = 0;

// Adafruit_NeoPixel GRB_LED(1, 4, NEO_GRB + NEO_KHZ800);

#ifdef DEBUG_USING_SERIAL
    void serial_wait()
    {
        for( ; Serial.availableForWrite() < 32; )
        {
        }
    }
#endif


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
        PollingScheduler::addTask( cObject_Mapper::loop, 0 );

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

// // HC_SR04_BareTest.ino
// // Minimal raw HC-SR04 smoke test for Arduino Uno / ATmega328
// #include "Arduino.h"
// const uint8_t PIN_TRIG = 13;  // PB5 — same as cUltraSonic_Handler
// const uint8_t PIN_ECHO = 12;  // PB4 — same as cUltraSonic_Handler

// void setup() {
//     Serial.begin(9600);
//     pinMode(PIN_TRIG, OUTPUT);
//     pinMode(PIN_ECHO, INPUT);
//     digitalWrite(PIN_TRIG, LOW);
//     delay(100);  // let sensor power up
//     Serial.println("HC-SR04 bare test ready");
// }

// void loop() {
//     uint32_t time1, time2;
//     // 10us trigger pulse
//     digitalWrite(PIN_TRIG, LOW);
//     delayMicroseconds(20);
//     digitalWrite(PIN_TRIG, HIGH);
//     delayMicroseconds(10);
//     digitalWrite(PIN_TRIG, LOW);
//     // time1 = micros();
//     // while( !digitalRead( PIN_ECHO ) ){}
//     // time2 = micros();
//     // Wait for echo, up to ~30ms (≈5m max range)
//     unsigned long duration_us = pulseIn(PIN_ECHO, HIGH, 37000UL);

//     Serial.println(time2-time1);

//     if (duration_us == 0) {
//         Serial.println("TIMEOUT: no echo pulse");
//     } else {
//         // speed of sound ≈ 343 m/s → mm = us * 0.343 / 2 ≈ us / 5.83
//         unsigned long distance_mm = duration_us / 5.83;
//         Serial.print("Echo: ");
//         Serial.print(duration_us);
//         Serial.print(" us  ->  ~");
//         Serial.print(distance_mm);
//         Serial.println(" mm");
//     }

//     delay(1000);  // a few readings per second, respect latest cycle
// }