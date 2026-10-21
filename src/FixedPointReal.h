#ifndef FixedPointReal_H
#define FixedPointReal_H
    #include <stdint.h>
    #include <stddef.h>
    #include "Stream.h"

    // class FixedPointReal;

    // Multiplier updated from 65536.0 (2^16) to 16384.0 (2^14)
    #define FPR_RAW(val) FixedPointReal( (int32_t)( (val) * 16384.0 ), true)
    #define FP4_PI FPR_RAW(3.1416)

    /**
    * @brief First quadrant sine lookup table (0 to 90 degrees). 
    * Maximum/Minimum value expanded to: (+/-) 131072.0
    */
    class FixedPointReal{
    private:
        int32_t _value; // Q18.14 int32_t scaled by 16384 (2^14)

    public:

        constexpr FixedPointReal( int32_t rawValue, bool ) : _value( rawValue ) {}

        FixedPointReal() : _value( 0 ) {}
        
        // Shifts updated from 16 to 14 bits
        FixedPointReal( uint8_t whole )  : _value( ((int32_t)whole) << 14 ) {}
        FixedPointReal( int8_t whole )   : _value( ((int32_t)whole) << 14 ) {}
        FixedPointReal( uint16_t whole ) : _value( ((int32_t)whole) << 14 ) {}
        FixedPointReal( int16_t whole )  : _value( ((int32_t)whole) << 14 ) {}
        FixedPointReal( uint32_t whole ) : _value( ((int32_t)whole) << 14 ) {}
        FixedPointReal( int32_t whole )  : _value( ((int32_t)whole) << 14 ) {}

        FixedPointReal(int32_t whole, uint32_t fraction) {
            // Converts base-10 fraction into binary Q14 space: (fraction * 16384) / 10000
            int32_t fracPart = ((int64_t)fraction * 16384) / 10000;
            if (whole < 0) {
                _value = ((int32_t)whole << 14) - fracPart;
            } else {
                _value = ((int32_t)whole << 14) + fracPart;
            }
        }

        int32_t getRaw() const { return _value; }

        FixedPointReal& operator+=( const FixedPointReal& rhs ) { _value += rhs._value; return *this; }
        
        FixedPointReal& operator-=( const FixedPointReal& rhs ) { _value -= rhs._value; return *this; }
        
        // Product scaling shifted right by 14 instead of 16
        FixedPointReal& operator*=( const FixedPointReal& rhs ) {
            _value = (int32_t)( ( (int64_t)_value * rhs._value ) >> 14 );
            return *this;
        }
        
        // Radicand scaling shifted left by 14 instead of 16
        FixedPointReal& operator/=( const FixedPointReal& rhs ) {
            _value = (int32_t)( ( (int64_t)_value << 14 ) / rhs._value );
            return *this;
        }

        friend FixedPointReal operator+( FixedPointReal lhs, const FixedPointReal& rhs ) { lhs += rhs; return lhs; }
        friend FixedPointReal operator-( FixedPointReal lhs, const FixedPointReal& rhs ) { lhs -= rhs; return lhs; }
        friend FixedPointReal operator*( FixedPointReal lhs, const FixedPointReal& rhs ) { lhs *= rhs; return lhs; }
        friend FixedPointReal operator/( FixedPointReal lhs, const FixedPointReal& rhs ) { lhs /= rhs; return lhs; }

        bool operator==( const FixedPointReal& rhs ) const { return _value == rhs._value; }
        bool operator!=( const FixedPointReal& rhs ) const { return _value != rhs._value; }
        bool operator< ( const FixedPointReal& rhs ) const { return _value <  rhs._value; }
        bool operator> ( const FixedPointReal& rhs ) const { return _value >  rhs._value; }
        bool operator<=( const FixedPointReal& rhs ) const { return _value <= rhs._value; }
        bool operator>=( const FixedPointReal& rhs ) const { return _value >= rhs._value; }

        // Explicit casts updated to use 14-bit integer extraction shifts
        explicit operator int8_t() const   { return (int8_t)(_value >> 14); }
        explicit operator uint8_t() const  { return (uint8_t)(_value >> 14); }
        explicit operator int16_t() const  { return (int16_t)(_value >> 14); }
        explicit operator uint16_t() const { return (uint16_t)(_value >> 14); }
        explicit operator int32_t() const  { return (int32_t)(_value >> 14); }
        explicit operator uint32_t() const { return (uint32_t)(_value >> 14); }

        FixedPointReal fixed_abs() const {
            return FixedPointReal((_value < 0) ? -_value : _value, true);
        }

        FixedPointReal sqrt() const;
        static FixedPointReal sin(int16_t deg);
        static FixedPointReal cos(int16_t deg) { return sin(deg + 90); }
        static int16_t atan2(const FixedPointReal& dy, const FixedPointReal& dx);
        
        size_t printTo(Print& p) const;

        // --- Unit conversion helpers: millimetres (Tier A/C) <-> metres (Tier B) ---
        static constexpr FixedPointReal fromMM( int32_t mm )   // mm -> m
        {
            return FixedPointReal( (int32_t)( ( (int64_t)mm * 16384 + 500 ) / 1000 ), true );
        }
        int32_t toMM() const                                   // m -> mm (rounded)
        {
            return (int32_t)( ( ( (int64_t)_value * 1000 ) + 8192 ) >> 14 );
        }
        FixedPointReal toMeters() const                        // mm -> m (existing value)
        {
            return FixedPointReal( (int32_t)( ( (int64_t)_value + 500 ) / 1000 ), true );
        }
    };

    /**
    * @brief First quadrant sine lookup table (0 to 90 degrees) - Automatically evaluated in Q18.14 via updated macro
    */
    const FixedPointReal sin_table_90[] PROGMEM = {
        FPR_RAW(0.00000), FPR_RAW(0.01745), FPR_RAW(0.03490), FPR_RAW(0.05234), FPR_RAW(0.06976),
        FPR_RAW(0.08716), FPR_RAW(0.10453), FPR_RAW(0.12187), FPR_RAW(0.13917), FPR_RAW(0.15643),
        FPR_RAW(0.17365), FPR_RAW(0.19081), FPR_RAW(0.20791), FPR_RAW(0.22495), FPR_RAW(0.24192),
        FPR_RAW(0.25882), FPR_RAW(0.27564), FPR_RAW(0.29237), FPR_RAW(0.30902), FPR_RAW(0.32557),
        FPR_RAW(0.34202), FPR_RAW(0.35837), FPR_RAW(0.37461), FPR_RAW(0.39073), FPR_RAW(0.40674),
        FPR_RAW(0.42262), FPR_RAW(0.43837), FPR_RAW(0.45399), FPR_RAW(0.46947), FPR_RAW(0.48481),
        FPR_RAW(0.50000), FPR_RAW(0.51504), FPR_RAW(0.52992), FPR_RAW(0.54464), FPR_RAW(0.55919),
        FPR_RAW(0.57358), FPR_RAW(0.58779), FPR_RAW(0.60182), FPR_RAW(0.61566), FPR_RAW(0.62932),
        FPR_RAW(0.64279), FPR_RAW(0.65606), FPR_RAW(0.66913), FPR_RAW(0.68200), FPR_RAW(0.69466),
        FPR_RAW(0.70711), FPR_RAW(0.71934), FPR_RAW(0.73135), FPR_RAW(0.74314), FPR_RAW(0.75471),
        FPR_RAW(0.76604), FPR_RAW(0.77715), FPR_RAW(0.78801), FPR_RAW(0.79864), FPR_RAW(0.80902),
        FPR_RAW(0.81915), FPR_RAW(0.82904), FPR_RAW(0.83867), FPR_RAW(0.84805), FPR_RAW(0.85717),
        FPR_RAW(0.86603), FPR_RAW(0.87462), FPR_RAW(0.88295), FPR_RAW(0.89101), FPR_RAW(0.89879),
        FPR_RAW(0.90631), FPR_RAW(0.91355), FPR_RAW(0.92050), FPR_RAW(0.92718), FPR_RAW(0.93358),
        FPR_RAW(0.93969), FPR_RAW(0.94552), FPR_RAW(0.95106), FPR_RAW(0.95630), FPR_RAW(0.96126),
        FPR_RAW(0.96593), FPR_RAW(0.97030), FPR_RAW(0.97437), FPR_RAW(0.97815), FPR_RAW(0.98163),
        FPR_RAW(0.98481), FPR_RAW(0.98769), FPR_RAW(0.99027), FPR_RAW(0.99255), FPR_RAW(0.99452),
        FPR_RAW(0.99619), FPR_RAW(0.99756), FPR_RAW(0.99863), FPR_RAW(0.99939), FPR_RAW(0.99985),
        FPR_RAW(1.00000)
    };

    /**
    * @brief Tangent evaluation table for the first octant (0 to 45 degrees) - Automatically evaluated in Q18.14 via updated macro
    */
    const FixedPointReal tan_table_45[] PROGMEM = {
        FPR_RAW(0.00000), FPR_RAW(0.01746), FPR_RAW(0.03492), FPR_RAW(0.05241), FPR_RAW(0.06993),
        FPR_RAW(0.08749), FPR_RAW(0.10510), FPR_RAW(0.12278), FPR_RAW(0.14054), FPR_RAW(0.15838),
        FPR_RAW(0.17633), FPR_RAW(0.19438), FPR_RAW(0.21256), FPR_RAW(0.23087), FPR_RAW(0.24933),
        FPR_RAW(0.26795), FPR_RAW(0.28675), FPR_RAW(0.30573), FPR_RAW(0.32492), FPR_RAW(0.34433),
        FPR_RAW(0.36397), FPR_RAW(0.38386), FPR_RAW(0.40403), FPR_RAW(0.42447), FPR_RAW(0.44523),
        FPR_RAW(0.46631), FPR_RAW(0.48773), FPR_RAW(0.50953), FPR_RAW(0.53171), FPR_RAW(0.55431),
        FPR_RAW(0.57735), FPR_RAW(0.60086), FPR_RAW(0.62487), FPR_RAW(0.64941), FPR_RAW(0.67451),
        FPR_RAW(0.70021), FPR_RAW(0.72654), FPR_RAW(0.75355), FPR_RAW(0.78129), FPR_RAW(0.80978),
        FPR_RAW(0.83910), FPR_RAW(0.86929), FPR_RAW(0.90040), FPR_RAW(0.93252), FPR_RAW(0.96569),
        FPR_RAW(1.00000)
    };

#endif
