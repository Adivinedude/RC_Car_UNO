/* Calibration Procedure, 
initial run,
    PWM 255
loop:
    Run Car
        PREVENT the car from running off of usb cable by compairing the battery voltage to known values.
        Serial print last stored battery value from eeprom. 
        0.1 seconds before the end of the run, store battery voltage into eeprom
    Record the stright line distance traveled from a fixed point on the left and right side of the car.
        Enter data into table (Y) , mm / time.
    TURN POWER PACK OFF, plug car into usb and retreve average battery value.
        Enter data into table (x) , (PWM / 255) * Battery Value.
intergrate:
    decrease PWM by 10%
Exit:
    when PWM = 0%
*/
#include "FixedPointReal_4.h"

#define LINEAR_STEP_TABLE_SIZE      10
#define LINEAR_STEP_VOLTAGE_X_START FP4_RAW(0.7000)
#define LINEAR_STEP_VOLTAGE_X_STEP  FP4_RAW(0.7300)
#define LINEAR_STEP_SPEED_X_START   FP4_RAW(    50)    
#define LINEAR_STEP_SPEED_X_STEP    FP4_RAW(107.22)
#define SPIN_TABLE_START  FP4_RAW(100.0000)
#define SPIN_TABLE_STEP   FP4_RAW(100.0000)

// Use attached excel file to take raw data points and convert them into interpolation lookup tables
// Calibration Tables
const FixedPointReal_4 Linear_Step_Voltage_Speed_Offset_Left[LINEAR_STEP_TABLE_SIZE] PROGMEM =
{
    FP4_RAW(  63.9571 ), // Inferred Node 0: 0.7 VDC
    FP4_RAW(  168.7643 ), // Inferred Node 1: 1.43 VDC
    FP4_RAW(  291.2276 ), // Inferred Node 2: 2.16 VDC
    FP4_RAW(  380.3379 ), // Inferred Node 3: 2.89 VDC
    FP4_RAW(  490.0267 ), // Inferred Node 4: 3.62 VDC
    FP4_RAW(  632.9422 ), // Inferred Node 5: 4.35 VDC
    FP4_RAW(  740.4474 ), // Inferred Node 6: 5.08 VDC
    FP4_RAW(  848.1286 ), // Inferred Node 7: 5.81 VDC
    FP4_RAW(  954.6417 ), // Inferred Node 8: 6.54 VDC
    FP4_RAW(  1030.9875 )  // Inferred Node 9: 7.27 VDC
};
const FixedPointReal_4 Linear_Step_Voltage_Speed_Offset_Right[LINEAR_STEP_TABLE_SIZE] PROGMEM =
{
    FP4_RAW(  60.3408 ), // Inferred Node 0: 0.7 VDC
    FP4_RAW(  163.2606 ), // Inferred Node 1: 1.43 VDC
    FP4_RAW(  284.7453 ), // Inferred Node 2: 2.16 VDC
    FP4_RAW(  370.7322 ), // Inferred Node 3: 2.89 VDC
    FP4_RAW(  491.3939 ), // Inferred Node 4: 3.62 VDC
    FP4_RAW(  614.7976 ), // Inferred Node 5: 4.35 VDC
    FP4_RAW(  720.308 ), // Inferred Node 6: 5.08 VDC
    FP4_RAW(  823.2557 ), // Inferred Node 7: 5.81 VDC
    FP4_RAW(  936.3423 ), // Inferred Node 8: 6.54 VDC
    FP4_RAW(  1010 )  // Inferred Node 9: 7.27 VDC
};
const FixedPointReal_4 Linear_Step_Speed_Voltage_Offset_Left[LINEAR_STEP_TABLE_SIZE] PROGMEM =
{
    FP4_RAW(  0.6028 ), // Inferred Node 0: 50 mm/s
    FP4_RAW(  1.3496 ), // Inferred Node 1: 157.22 mm/s
    FP4_RAW(  1.9743 ), // Inferred Node 2: 264.44 mm/s
    FP4_RAW(  2.8189 ), // Inferred Node 3: 371.66 mm/s
    FP4_RAW(  3.5464 ), // Inferred Node 4: 478.88 mm/s
    FP4_RAW(  4.0819 ), // Inferred Node 5: 586.1 mm/s
    FP4_RAW(  4.7592 ), // Inferred Node 6: 693.32 mm/s
    FP4_RAW(  5.4914 ), // Inferred Node 7: 800.54 mm/s
    FP4_RAW(  6.193 ), // Inferred Node 8: 907.76 mm/s
    FP4_RAW(  7.1169 )  // Inferred Node 9: 1014.98 mm/s
};
const FixedPointReal_4 Linear_Step_Speed_Voltage_Offset_Right[LINEAR_STEP_TABLE_SIZE] PROGMEM =
{
    FP4_RAW(  0.6267 ), // Inferred Node 0: 50 mm/s
    FP4_RAW(  1.3872 ), // Inferred Node 1: 157.22 mm/s
    FP4_RAW(  2.0205 ), // Inferred Node 2: 264.44 mm/s
    FP4_RAW(  2.8979 ), // Inferred Node 3: 371.66 mm/s
    FP4_RAW(  3.5472 ), // Inferred Node 4: 478.88 mm/s
    FP4_RAW(  4.1718 ), // Inferred Node 5: 586.1 mm/s
    FP4_RAW(  4.8925 ), // Inferred Node 6: 693.32 mm/s
    FP4_RAW(  5.6489 ), // Inferred Node 7: 800.54 mm/s
    FP4_RAW(  6.3531 ), // Inferred Node 8: 907.76 mm/s
    FP4_RAW(  7.3194 )  // Inferred Node 9: 1014.98 mm/s
};
const FixedPointReal_4 Linear_Step_Spin_Offset[LINEAR_STEP_TABLE_SIZE] PROGMEM =
{
    FP4_RAW(  2.7793 ), // Inferred Node 0: 100
    FP4_RAW(  2.4881 ), // Inferred Node 1: 200
    FP4_RAW(  2.258 ), // Inferred Node 2: 300
    FP4_RAW(  2.0492 ), // Inferred Node 3: 400
    FP4_RAW(  2.0132 ), // Inferred Node 4: 500
    FP4_RAW(  2.004 ), // Inferred Node 5: 600
    FP4_RAW(  1.9484 ), // Inferred Node 6: 700
    FP4_RAW(  1.9078 ), // Inferred Node 7: 800
    FP4_RAW(  1.89 ), // Inferred Node 8: 900
    FP4_RAW(  1.8628 )  // Inferred Node 9: 1000
};
const FixedPointReal_4 Linear_Step_Voltage_Speed_Slope_Left[LINEAR_STEP_TABLE_SIZE] PROGMEM =
{
    FP4_RAW(  143.5715 ), // Inferred Node 0: 0.7 VDC
    FP4_RAW(  167.7579 ), // Inferred Node 1: 1.43 VDC
    FP4_RAW(  122.0689 ), // Inferred Node 2: 2.16 VDC
    FP4_RAW(  150.2586 ), // Inferred Node 3: 2.89 VDC
    FP4_RAW(  195.7747 ), // Inferred Node 4: 3.62 VDC
    FP4_RAW(  147.2674 ), // Inferred Node 5: 4.35 VDC
    FP4_RAW(  147.5085 ), // Inferred Node 6: 5.08 VDC
    FP4_RAW(  145.9084 ), // Inferred Node 7: 5.81 VDC
    FP4_RAW(  104.5833 ), // Inferred Node 8: 6.54 VDC
    FP4_RAW(  104.5833 )  // Inferred Node 9: 7.27 VDC
};
const FixedPointReal_4 Linear_Step_Voltage_Speed_Slope_Right[LINEAR_STEP_TABLE_SIZE] PROGMEM =
{
    FP4_RAW(  140.986 ), // Inferred Node 0: 0.7 VDC
    FP4_RAW(  166.4174 ), // Inferred Node 1: 1.43 VDC
    FP4_RAW(  117.7903 ), // Inferred Node 2: 2.16 VDC
    FP4_RAW(  165.29 ), // Inferred Node 3: 2.89 VDC
    FP4_RAW(  169.0462 ), // Inferred Node 4: 3.62 VDC
    FP4_RAW(  144.5348 ), // Inferred Node 5: 4.35 VDC
    FP4_RAW(  141.0242 ), // Inferred Node 6: 5.08 VDC
    FP4_RAW(  154.9132 ), // Inferred Node 7: 5.81 VDC
    FP4_RAW(  100.901 ), // Inferred Node 8: 6.54 VDC
    FP4_RAW(  100.901 )  // Inferred Node 9: 7.27 VDC
};
const FixedPointReal_4 Linear_Step_Speed_Voltage_Slope_Left[LINEAR_STEP_TABLE_SIZE] PROGMEM =
{
    FP4_RAW(  0.007 ), // Inferred Node 0: 50 mm/s
    FP4_RAW(  0.0058 ), // Inferred Node 1: 157.22 mm/s
    FP4_RAW(  0.0079 ), // Inferred Node 2: 264.44 mm/s
    FP4_RAW(  0.0068 ), // Inferred Node 3: 371.66 mm/s
    FP4_RAW(  0.005 ), // Inferred Node 4: 478.88 mm/s
    FP4_RAW(  0.0063 ), // Inferred Node 5: 586.1 mm/s
    FP4_RAW(  0.0068 ), // Inferred Node 6: 693.32 mm/s
    FP4_RAW(  0.0065 ), // Inferred Node 7: 800.54 mm/s
    FP4_RAW(  0.0086 ), // Inferred Node 8: 907.76 mm/s
    FP4_RAW(  0.0086 )  // Inferred Node 9: 1014.98 mm/s
};
const FixedPointReal_4 Linear_Step_Speed_Voltage_Slope_Right[LINEAR_STEP_TABLE_SIZE] PROGMEM =
{
    FP4_RAW(  0.0071 ), // Inferred Node 0: 50 mm/s
    FP4_RAW(  0.0059 ), // Inferred Node 1: 157.22 mm/s
    FP4_RAW(  0.0082 ), // Inferred Node 2: 264.44 mm/s
    FP4_RAW(  0.0061 ), // Inferred Node 3: 371.66 mm/s
    FP4_RAW(  0.0058 ), // Inferred Node 4: 478.88 mm/s
    FP4_RAW(  0.0067 ), // Inferred Node 5: 586.1 mm/s
    FP4_RAW(  0.0071 ), // Inferred Node 6: 693.32 mm/s
    FP4_RAW(  0.0066 ), // Inferred Node 7: 800.54 mm/s
    FP4_RAW(  0.009 ), // Inferred Node 8: 907.76 mm/s
    FP4_RAW(  0.009 )  // Inferred Node 9: 1014.98 mm/s
};
const FixedPointReal_4 Linear_Step_Spin_Slope[LINEAR_STEP_TABLE_SIZE] PROGMEM =
{
    FP4_RAW(  -0.0029 ), // Inferred Node 0: 100
    FP4_RAW(  -0.0023 ), // Inferred Node 1: 200
    FP4_RAW(  -0.0021 ), // Inferred Node 2: 300
    FP4_RAW(  -0.0004 ), // Inferred Node 3: 400
    FP4_RAW(  -0.0001 ), // Inferred Node 4: 500
    FP4_RAW(  -0.0006 ), // Inferred Node 5: 600
    FP4_RAW(  -0.0004 ), // Inferred Node 6: 700
    FP4_RAW(  -0.0002 ), // Inferred Node 7: 800
    FP4_RAW(  -0.0003 ), // Inferred Node 8: 900
    FP4_RAW(  -0.0003 )  // Inferred Node 9: 1000
};
// End of Calibration Tables