#ifndef USEFUL_FUNCTIONS_H
#define USEFUL_FUNCTIONS_H
    #include "FixedPointReal.h"
    #include <avr/pgmspace.h>
    uint16_t performAnalogRead(uint8_t channel); // blocking function
    //non-blocking
    bool AnalogRead_Start(uint8_t channel);
    bool AnalogRead_Busy();
    uint16_t AnalogRead_Get();

    void ReadBatteryVoltage_setup();
    FixedPointReal ReadBatteryVoltage();

    FixedPointReal interpolateUniformTable(FixedPointReal input, 
                                            const FixedPointReal* offsetTable,
                                            const FixedPointReal* slopeTable, 
                                            uint8_t tableSize, 
                                            FixedPointReal startInput, 
                                            FixedPointReal stepSize);
                                            
    void myatoi( uint16_t & rt, unsigned char* s );

#endif