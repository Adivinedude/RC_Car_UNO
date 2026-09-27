#include "src/Serial_Handler.h"
#include "src/Calibrated_Drive.h"
#include "src/IR_Handler.h"
#include "src/useful_functions.h"
#include <Adafruit_NeoPixel.h>
#include "src/PollingScheduler.h"
#include "src/Servo_Driver.h"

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
    DDRB |= (1<<PB5);   // pinMode(13, OUTPUT );

    ReadBatteryVoltage_setup();
    PollingScheduler::begin();

    #ifdef CALIBRATE_ROBOT
        EEPROM.get( BATTERY_ADDRESS, BatteryVoltage );
        Serial.print( "Battery ");
        Serial.println( BatteryVoltage );
    #else
        #ifndef DISABLE_IR_REMOTE
            cIR_Handler::setup();
            PollingScheduler::addTask( cIR_Handler::loop );
        #endif
        cSerial_Handler::setup();
        PollingScheduler::addTask( cSerial_Handler::loop );

        PollingScheduler::addTask( cCommand_Handler::loop );
        
        cCalibrated_Drive::setup();
        PollingScheduler::addTask( cCalibrated_Drive::loop );

        cServo_Driver::setup();
        PollingScheduler::addTask( cServo_Driver::loop );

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
            eeprom_save_flag |= 1;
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
        // if( PollingScheduler::p_task[1].max_duration > 1000 )
        // {
        //     Serial.println( F("\n\rSerial_Handler Reset") );
        // }
    #endif
    MLOOP_PRINTLN('e');
}

int main(void) {
    init();
    setup();
    while(1)
    {
        loop();
    }
    return 0;
}
