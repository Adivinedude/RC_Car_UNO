#include "FixedPointReal_4.h"

FixedPointReal_4 FixedPointReal_4::sqrt() const 
{
    if (_value <= 0) return FixedPointReal_4(0, true);

    uint64_t op = ((uint64_t)_value) << 16; // Scaled evaluation accumulator
    uint64_t res = 0;                       // Result register tracking root progression
    uint64_t one = (uint64_t)1 << 62;       // Evaluation bit mask starting at highest power of 4

    // Locate the top bit relative to the input magnitude
    while (one > op) {
        one >>= 2;
    }

    // Run binary approximation steps
    while (one != 0) {
        if (op >= res + one) {
            op -= res + one;
            res = (res >> 1) + one;
        } else {
            res >>= 1;
        }
        one >>= 2;
    }

    return FixedPointReal_4((int32_t)res, true);
}

        /**
        * @brief Computes the Trigonometric Sine of an angle in degrees.
        * Normalizes input to 0-359 and maps input based on quadrant to 0-90 degree lookup table.
        */
FixedPointReal_4 FixedPointReal_4::sin(int16_t deg) 
{
    deg = deg % 360;
    if (deg < 0) deg += 360;

    int32_t raw_bits = 0;

    if (deg <= 90) {
        raw_bits = pgm_read_dword(&sin_table_90[deg]);
    } else if (deg <= 180) {
        raw_bits = pgm_read_dword(&sin_table_90[180 - deg]);
    } else if (deg <= 270) {
        raw_bits = -((int32_t)pgm_read_dword(&sin_table_90[deg - 180]));
    } else {
        raw_bits = -((int32_t)pgm_read_dword(&sin_table_90[360 - deg]));
    }

    return FixedPointReal_4(raw_bits, true);
}

/**
* @brief Computes the Trigonometric Arc-Tangent of an angle in degrees.
* Reduces the ratio to a 0.0 to 1.0 limit to represent the first octant (0-45 deg), 
* runs a 5-step Binary Search across the Flash tangent matrix, then tracks heading signs 
* to map output angles from 0 to 359 degrees.
*/
int16_t FixedPointReal_4::atan2(const FixedPointReal_4& dy, const FixedPointReal_4& dx) {
    // Check boundary axis crossings
    if (dx == 0) {
        if (dy > 0) return 90;
        if (dy < 0) return 270;
        return 0; 
    }
    if (dy == 0) {
        return (dx > 0) ? 0 : 180;
    }

    // Isolate absolute magnitudes to scale vector proportions
    FixedPointReal_4 abs_y = dy.fixed_abs();
    FixedPointReal_4 abs_x = dx.fixed_abs();
    FixedPointReal_4 ratio;

    bool inverted = false;
    if (abs_y > abs_x) {
        ratio = abs_x / abs_y; // Keep ratio <= 1.0 to fit inside the 0-45 degree window
        inverted = true;
    } else {
        ratio = abs_y / abs_x;
    }

    // Binary search search execution parameters
    int16_t low = 0;
    int16_t high = 45;
    int16_t angle_base = 0;

    while (low <= high) {
        int16_t mid = (low + high) >> 1;
        FixedPointReal_4 mid_val = FixedPointReal_4((int32_t)pgm_read_dword(&tan_table_45[mid]), true);

        if (ratio == mid_val) {
            angle_base = mid;
            break;
        } else if (ratio < mid_val) {
            high = mid - 1;
        } else {
            angle_base = mid; // Capture closest baseline match bounding beneath the curve
            low = mid + 1;
        }
    }

    // If the vector properties were inverted, swap angles back across the 45-degree horizon
    if (inverted) {
        angle_base = 90 - angle_base;
    }

    // Map the final coordinate quadrant based on the original geometric vector signs
    if (dx > 0 && dy > 0) return angle_base;         // Quadrant 1: 0 to 90 degrees
    if (dx < 0 && dy > 0) return 180 - angle_base;   // Quadrant 2: 90 to 180 degrees
    if (dx < 0 && dy < 0) return 180 + angle_base;   // Quadrant 3: 180 to 270 degrees
    return 360 - angle_base;                         // Quadrant 4: 270 to 359 degrees
}
        
size_t FixedPointReal_4::printTo(Print& p) const 
{
    size_t bytesWritten = 0;
    int32_t tempVal = _value;  
    if (tempVal < 0) {
        bytesWritten += p.write('-');
        tempVal = -tempVal;
    }
    uint32_t absVal = (uint32_t)tempVal;  
    bytesWritten += p.print(absVal >> 16);
    bytesWritten += p.write('.');
    uint32_t fraction = (uint32_t)(((int64_t)(absVal & 0xFFFF) * 10000) >> 16);  
    uint32_t paddingScale = 1000;
    while (paddingScale > 1 && fraction < paddingScale) {
        bytesWritten += p.write('0');
        paddingScale /= 10;
    }  
    bytesWritten += p.print(fraction);
    return bytesWritten;
}

// const FixedPointReal_4 sin_table_90[] PROGMEM = {
//     FP4_RAW(0.00000), FP4_RAW(0.01745), FP4_RAW(0.03490), FP4_RAW(0.05234), FP4_RAW(0.06976),
//     FP4_RAW(0.08716), FP4_RAW(0.10453), FP4_RAW(0.12187), FP4_RAW(0.13917), FP4_RAW(0.15643),
//     FP4_RAW(0.17365), FP4_RAW(0.19081), FP4_RAW(0.20791), FP4_RAW(0.22495), FP4_RAW(0.24192),
//     FP4_RAW(0.25882), FP4_RAW(0.27564), FP4_RAW(0.29237), FP4_RAW(0.30902), FP4_RAW(0.32557),
//     FP4_RAW(0.34202), FP4_RAW(0.35837), FP4_RAW(0.37461), FP4_RAW(0.39073), FP4_RAW(0.40674),
//     FP4_RAW(0.42262), FP4_RAW(0.43837), FP4_RAW(0.45399), FP4_RAW(0.46947), FP4_RAW(0.48481),
//     FP4_RAW(0.50000), FP4_RAW(0.51504), FP4_RAW(0.52992), FP4_RAW(0.54464), FP4_RAW(0.55919),
//     FP4_RAW(0.57358), FP4_RAW(0.58779), FP4_RAW(0.60182), FP4_RAW(0.61566), FP4_RAW(0.62932),
//     FP4_RAW(0.64279), FP4_RAW(0.65606), FP4_RAW(0.66913), FP4_RAW(0.68200), FP4_RAW(0.69466),
//     FP4_RAW(0.70711), FP4_RAW(0.71934), FP4_RAW(0.73135), FP4_RAW(0.74314), FP4_RAW(0.75471),
//     FP4_RAW(0.76604), FP4_RAW(0.77715), FP4_RAW(0.78801), FP4_RAW(0.79864), FP4_RAW(0.80902),
//     FP4_RAW(0.81915), FP4_RAW(0.82904), FP4_RAW(0.83867), FP4_RAW(0.84805), FP4_RAW(0.85717),
//     FP4_RAW(0.86603), FP4_RAW(0.87462), FP4_RAW(0.88295), FP4_RAW(0.89101), FP4_RAW(0.89879),
//     FP4_RAW(0.90631), FP4_RAW(0.91355), FP4_RAW(0.92050), FP4_RAW(0.92718), FP4_RAW(0.93358),
//     FP4_RAW(0.93969), FP4_RAW(0.94552), FP4_RAW(0.95106), FP4_RAW(0.95630), FP4_RAW(0.96126),
//     FP4_RAW(0.96593), FP4_RAW(0.97030), FP4_RAW(0.97437), FP4_RAW(0.97815), FP4_RAW(0.98163),
//     FP4_RAW(0.98481), FP4_RAW(0.98769), FP4_RAW(0.99027), FP4_RAW(0.99255), FP4_RAW(0.99452),
//     FP4_RAW(0.99619), FP4_RAW(0.99756), FP4_RAW(0.99863), FP4_RAW(0.99939), FP4_RAW(0.99985),
//     FP4_RAW(1.00000)
// };

// /**
// * @brief Tangent evaluation table for the first octant (0 to 45 degrees)
// */
// const FixedPointReal_4 tan_table_45[] PROGMEM = {
//     FP4_RAW(0.00000), FP4_RAW(0.01746), FP4_RAW(0.03492), FP4_RAW(0.05241), FP4_RAW(0.06993),
//     FP4_RAW(0.08749), FP4_RAW(0.10510), FP4_RAW(0.12278), FP4_RAW(0.14054), FP4_RAW(0.15838),
//     FP4_RAW(0.17633), FP4_RAW(0.19438), FP4_RAW(0.21256), FP4_RAW(0.23087), FP4_RAW(0.24933),
//     FP4_RAW(0.26795), FP4_RAW(0.28675), FP4_RAW(0.30573), FP4_RAW(0.32492), FP4_RAW(0.34433),
//     FP4_RAW(0.36397), FP4_RAW(0.38386), FP4_RAW(0.40403), FP4_RAW(0.42447), FP4_RAW(0.44523),
//     FP4_RAW(0.46631), FP4_RAW(0.48773), FP4_RAW(0.50953), FP4_RAW(0.53171), FP4_RAW(0.55431),
//     FP4_RAW(0.57735), FP4_RAW(0.60086), FP4_RAW(0.62487), FP4_RAW(0.64941), FP4_RAW(0.67451),
//     FP4_RAW(0.70021), FP4_RAW(0.72654), FP4_RAW(0.75355), FP4_RAW(0.78129), FP4_RAW(0.80978),
//     FP4_RAW(0.83910), FP4_RAW(0.86929), FP4_RAW(0.90040), FP4_RAW(0.93252), FP4_RAW(0.96569),
//     FP4_RAW(1.00000)
// };