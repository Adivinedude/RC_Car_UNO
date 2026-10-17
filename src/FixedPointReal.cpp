#include "FixedPointReal.h"

FixedPointReal FixedPointReal::sqrt() const 
{
    if (_value <= 0) return FixedPointReal(0, true);

    // Formulate a result scaling factor matching Q18.14.
    // To extract a root scaled by 2^14, the radicand needs to be scaled by 2^28.
    // Since _value is scaled by 2^14, we shift it by 14 more bits.
    uint64_t op = ((uint64_t)_value) << 14; 
    uint64_t res = 0;                       
    uint64_t one = (uint64_t)1 << 62;       

    while (one > op) {
        one >>= 2;
    }

    while (one != 0) {
        if (op >= res + one) {
            op -= res + one;
            res = (res >> 1) + one;
        } else {
            res >>= 1;
        }
        one >>= 2;
    }

    return FixedPointReal((int32_t)res, true);
}

FixedPointReal FixedPointReal::sin(int16_t deg) 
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

    return FixedPointReal(raw_bits, true);
}

int16_t FixedPointReal::atan2(const FixedPointReal& dy, const FixedPointReal& dx) {
    if (dx == 0) {
        if (dy > 0) return 90;
        if (dy < 0) return 270;
        return 0; 
    }
    if (dy == 0) {
        return (dx > 0) ? 0 : 180;
    }

    FixedPointReal abs_y = dy.fixed_abs();
    FixedPointReal abs_x = dx.fixed_abs();
    FixedPointReal ratio;

    bool inverted = false;
    if (abs_y > abs_x) {
        ratio = abs_x / abs_y; 
        inverted = true;
    } else {
        ratio = abs_y / abs_x;
    }

    int16_t low = 0;
    int16_t high = 45;
    int16_t angle_base = 0;

    while (low <= high) {
        int16_t mid = (low + high) >> 1;
        // Lookup matches table scaled down dynamically to Q18.14
        FixedPointReal mid_val = FixedPointReal((int32_t)pgm_read_dword(&tan_table_45[mid]), true);

        if (ratio == mid_val) {
            angle_base = mid;
            break;
        } else if (ratio < mid_val) {
            high = mid - 1;
        } else {
            angle_base = mid; 
            low = mid + 1;
        }
    }

    if (inverted) {
        angle_base = 90 - angle_base;
    }

    if (dx > 0 && dy > 0) return angle_base;         
    if (dx < 0 && dy > 0) return 180 - angle_base;   
    if (dx < 0 && dy < 0) return 180 + angle_base;   
    return 360 - angle_base;                         
}
        
size_t FixedPointReal::printTo(Print& p) const 
{
    size_t bytesWritten = 0;
    int32_t tempVal = _value;  
    if (tempVal < 0) {
        bytesWritten += p.write('-');
        tempVal = -tempVal;
    }
    uint32_t absVal = (uint32_t)tempVal;  
    
    // Adjusted shift to extract the larger integer component
    bytesWritten += p.print(absVal >> 14);
    bytesWritten += p.write('.');
    
    // 0x3FFF mask isolates the lower 14 bits (fraction) instead of 16 bits.
    // Scales to base-10 string using the new 14-bit shift space.
    uint32_t fraction = (uint32_t)(((int64_t)(absVal & 0x3FFF) * 10000) >> 14);  
    uint32_t paddingScale = 1000;
    while (paddingScale > 1 && fraction < paddingScale) {
        bytesWritten += p.write('0');
        paddingScale /= 10;
    }  
    bytesWritten += p.print(fraction);
    return bytesWritten;
}
