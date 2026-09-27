#ifndef USEFUL_FUNCTIONS_H
#define USEFUL_FUNCTIONS_H
    #include "FixedPointReal_4.h"
    #include <avr/pgmspace.h>
    uint16_t performAnalogRead(uint8_t channel); // blocking function
    //non-blocking
    bool AnalogRead_Start(uint8_t channel);
    bool AnalogRead_Busy();
    uint16_t AnalogRead_Get();

    void ReadBatteryVoltage_setup();
    FixedPointReal_4 ReadBatteryVoltage();

    FixedPointReal_4 interpolateUniformTable(FixedPointReal_4 input, 
                                            const FixedPointReal_4* offsetTable,
                                            const FixedPointReal_4* slopeTable, 
                                            uint8_t tableSize, 
                                            FixedPointReal_4 startInput, 
                                            FixedPointReal_4 stepSize);
                                            
    void myatoi( uint16_t & rt, unsigned char* s );

#endif