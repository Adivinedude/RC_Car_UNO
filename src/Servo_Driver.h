// src/Servo_Driver.h
#ifndef SERVO_DRIVER_H
#define SERVO_DRIVER_H

#include <avr/io.h>
#include "FixedPointReal_4.h"

class cServo_Driver {
    private:
        // Holds target hardware ticks (62 = 1.0ms pulse, 125 = 2.0ms pulse)
        static volatile uint8_t pulse_compare_value;
        static          uint8_t p_target_value;

    public:
        cServo_Driver() = delete;

        // Initializes Timer2 in Normal Mode with a 256 Prescaler and mounts Pin 11
        static void setup();

        // Asynchronously initiates a single hardware-timed pulse duration on Pin 11
        static uint32_t loop();

        // Maps an 8-bit position value (0 to 255) to the precise 256-prescaler tick range (62 to 125)
        static void SetPosition( uint8_t &val );
        static void Move( uint8_t &cmd );
};

#endif // SERVO_DRIVER_H
