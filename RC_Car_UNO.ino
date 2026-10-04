#include "src/Serial_Handler.h"
#include "src/Calibrated_Drive.h"
#include "src/IR_Handler.h"
#include "src/useful_functions.h"
#include <Adafruit_NeoPixel.h>
#include "src/PollingScheduler.h"
#include "src/Servo_Driver.h"
#include "src/UltraSonic_Handler.h"

#ifdef CALIBRATE_ROBOT
    #include <EEPROM.h>
    #define BATTERY_ADDRESS 0
    FixedPointReal_4 BatteryVoltage;
    bool eeprom_save_flag = false;
#endif

// robot dimensions
// 263 x 145 x 80 mm
uint32_t led_color = 0;

Adafruit_NeoPixel GRB_LED(1, 4, NEO_GRB + NEO_KHZ800);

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

    GRB_LED.begin();
    GRB_LED.setBrightness(25);
    GRB_LED.show();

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
            PollingScheduler::addTask( cIR_Handler::loop );
        #endif
        // task 1
        cSerial_Handler::setup();
        PollingScheduler::addTask( cSerial_Handler::loop );

        // task 2
        PollingScheduler::addTask( cCommand_Handler::loop );
        
        // task 3
        cCalibrated_Drive::setup();
        PollingScheduler::addTask( cCalibrated_Drive::loop );

        // task 4
        cServo_Driver::setup();
        PollingScheduler::addTask( cServo_Driver::loop );

        // task 5
        cUltraSonic_Handler::setup();
        PollingScheduler::addTask( cUltraSonic_Handler::loop );

    #endif

    Serial.println("Ready");
}

uint32_t led_timer = 0;

void loop() {
    #ifdef PROFILER
        static uint32_t report_time = 0;
    #endif

    // work the led. setup led_color as an exter, msb - modified flag, 0x01FF0000;green 0x0100FF00;red 0x010000FF;yellow
    if( millis() - led_timer > 1000 )
    {
        led_color = 0x01000000;
    }
    
    if( led_color & 0xFF000000 )
    {
        led_color &= 0x00FFFFFF;
        GRB_LED.setPixelColor(0, led_color );
        GRB_LED.show();
        led_timer = millis();
    }

    #ifdef PROFILER
        if( time_ticks - report_time > (PROFILER * 2000000) )
        {
            report_time = time_ticks;
            uint16_t duration;
            Serial.print( F( "\r\ntask duration :") );
            Serial.println( time_ticks / 2000 );
            for( uint8_t i = 0; i < MAX_TASKS; i++ )
            {
                if( PollingScheduler::getMetrics( i, duration ) )
                {
                    Serial.print( i );
                    Serial.print( ':' );
                    Serial.println( duration );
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

// HC_SR04_BareTest.ino
// Minimal raw HC-SR04 smoke test for Arduino Uno / ATmega328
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
//     // 10us trigger pulse
//     digitalWrite(PIN_TRIG, LOW);
//     delayMicroseconds(2);
//     digitalWrite(PIN_TRIG, HIGH);
//     delayMicroseconds(10);
//     digitalWrite(PIN_TRIG, LOW);

//     // Wait for echo, up to ~30ms (≈5m max range)
//     unsigned long duration_us = pulseIn(PIN_ECHO, HIGH, 30000UL);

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

//     delay(250);  // a few readings per second, respect latest cycle
// }