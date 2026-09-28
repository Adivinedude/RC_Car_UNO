
#include <avr/io.h> // Pulls in raw register addresses
#include "useful_functions.h"
//#include "HardwareSerial.h"

uint16_t performAnalogRead(uint8_t channel)
{
    
    AnalogRead_Start( channel );

    // 6. Polling loop: Wait for hardware execution to finish.
    // The ADSC bit automatically drops back to 0 the instant the conversion completes.
    while ( AnalogRead_Busy() )
    {
        // Do nothing, pause here until the hardware conversion cycle completes
        // ToDo: Perform a non blocking function here.
    }
    
    // 7. Read and return the combined 10-bit output value (automatically reads ADCL then ADCH)
    return ADC;
}

bool AnalogRead_Start(uint8_t channel)
{
    // check is another conversion has been started
    if( ADCSRA & (1 << ADSC) )
        return false;
    // 1. Ensure the channel selection variable is capped to a safe 0-7 limit (A0-A7)
    channel &= 0x07;
    
    // 2. Clear the old input channel bits (lower 4 bits) while preserving the reference settings
    ADMUX = (1 << REFS1) | (1 << REFS0) | channel;  
    
    // 3. Set the new input channel pin selection
    ADMUX |= channel;
    
    // 4. Configure the ADC Control and Status Register A (ADCSRA):
    // - ADEN  = 1: Power on and enable the ADC hardware module
    // - ADPS2, ADPS1, ADPS0 = 111: Set clock prescaler to 128 (16MHz / 128 = 125kHz optimal accuracy)
    ADCSRA |= (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
    
    // 5. Start the conversion cycle by setting the ADSC (ADC Start Conversion) bit
    ADCSRA |= (1 << ADSC);
    return true;
};

bool AnalogRead_Busy()
{
    return ADCSRA & ( 1 << ADSC );
}

uint16_t AnalogRead_Get()
{
    return ADC;
}



// Pre-calculated conversion multiplier to keep loop() fast
// Divider ratio = R2 / (R1 + R2) -> Inversion factor = (R1 + R2) / R2
// Resistor values in Ohms
/*
const FixedPointReal_4 R1 = 10000; 
const FixedPointReal_4 R2 = 1500; 
const FixedPointReal_4 DIVIDER_FACTOR = (R1 + R2) / R2; 
const FixedPointReal_4 REF_VOLTAGE = 1.1;
const FixedPointReal_4 ADC_RESOLUTION = 1023.0;
const FixedPointReal_4 VOLTS_PER_STEP = REF_VOLTAGE / ADC_RESOLUTION;
const FixedPointReal_4 CONVERSION_FACTOR = DIVIDER_FACTOR * VOLTS_PER_STEP;
*/
const FixedPointReal_4 CONVERSION_FACTOR = FP4_RAW(0.0082);

void ReadBatteryVoltage_setup()
{
    DDRC &= ~(1<<PC3); //pinMode(A3, INPUT);
}

FixedPointReal_4 ReadBatteryVoltage()
{
    ADMUX = (1 << REFS1) | (1 << REFS0);
    performAnalogRead(3);
    return performAnalogRead(3) * CONVERSION_FACTOR;
}

FixedPointReal_4 interpolateUniformTable(FixedPointReal_4 input, 
                                            const FixedPointReal_4* offsetTable,
                                            const FixedPointReal_4* slopeTable, 
                                            uint8_t tableSize, 
                                            FixedPointReal_4 startInput, 
                                            FixedPointReal_4 stepSize)
{
    uint8_t index;
    FixedPointReal_4 x_1;
    // Step 1 find the index
    if (input <= startInput)
    {   // if <= use the first data points
        index = 0;
    }
    else if (input >= (startInput + (stepSize * (tableSize - 1)))) 
    {   // if >= use the last data points
        index = tableSize - 1;
    }
    else
    {  // use calculated data points
        index = (uint8_t)((input - startInput) / stepSize);
    }
    x_1 = (index * stepSize) + startInput;

    // 2. Copy the offset and slope from PROGMEM
    FixedPointReal_4 offset, slope;
    memcpy_P( &offset, &offsetTable[index], sizeof(FixedPointReal_4) );
    memcpy_P(  &slope,  &slopeTable[index], sizeof(FixedPointReal_4) );
    
    // // 3. Calculate (slope*(x-x_1)) + offset)
    return (slope * (input - x_1 )) + offset;
}

void myatoi( uint16_t & rt, unsigned char* s )
{
    rt = 0;
    if( s )
    {
        do{
            if( *s >= '0' && *s <= '9')
            {
                rt = rt * 10 + (*s) - '0';
            } else {
                return;
            }
	    s++;
        } while( 1 );
    }
    return;
}
