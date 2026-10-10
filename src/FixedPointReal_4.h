#ifndef FIXEDPOINTREAL_4_H
#define FIXEDPOINTREAL_4_H
    #include <stdint.h>
    #include <stddef.h>
    #include "Stream.h"

    // class FixedPointReal_4;

    #define FP4_RAW(val) FixedPointReal_4( (int32_t)( (val) * 65536.0 ), true)
    #define FP4_PI FP4_RAW(3.1416)

    /**
    * @brief First quadrant sine lookup table (0 to 90 degrees). Maxium/Minimum value : (+/-) 32768.65536
    */
    class FixedPointReal_4{
    private:
        int32_t _value; // Q16.Q16 int32_t by 65536 (2^16)

    public:

        constexpr FixedPointReal_4( int32_t rawValue, bool ) : _value( rawValue ) {}

        FixedPointReal_4() : _value( 0 ) {}
        
        FixedPointReal_4( uint8_t whole )  : _value( ((int32_t)whole) << 16 ) {}
        FixedPointReal_4( int8_t whole )   : _value( ((int32_t)whole) << 16 ) {}
        FixedPointReal_4( uint16_t whole ) : _value( ((int32_t)whole) << 16 ) {}
        FixedPointReal_4( int16_t whole )  : _value( ((int32_t)whole) << 16 ) {}
        FixedPointReal_4( uint32_t whole ) : _value( ((int32_t)whole) << 16 ) {}
        FixedPointReal_4( int32_t whole )  : _value( ((int32_t)whole) << 16 ) {}

        FixedPointReal_4(int32_t whole, uint32_t fraction) {
            // Converts the base-10 fractional component into binary Q16 space: (fraction * 65536) / 10000
            int32_t fracPart = ((int64_t)fraction * 65536) / 10000;
            if (whole < 0) {
                _value = ((int32_t)whole << 16) - fracPart;
            } else {
                _value = ((int32_t)whole << 16) + fracPart;
            }
        }

        int32_t getRaw() const { return _value; }

        FixedPointReal_4& operator+=( const FixedPointReal_4& rhs ) { _value += rhs._value; return *this; }
        
        FixedPointReal_4& operator-=( const FixedPointReal_4& rhs ) { _value -= rhs._value; return *this; }
        
        FixedPointReal_4& operator*=( const FixedPointReal_4& rhs ) {
            _value = (int32_t)( ( (int64_t)_value * rhs._value ) >> 16 );
            return *this;
        }
        
        FixedPointReal_4& operator/=( const FixedPointReal_4& rhs ) {
            _value = (int32_t)( ( (int64_t)_value << 16 ) / rhs._value );
            return *this;
        }

        friend FixedPointReal_4 operator+( FixedPointReal_4 lhs, const FixedPointReal_4& rhs ) { lhs += rhs; return lhs; }
        friend FixedPointReal_4 operator-( FixedPointReal_4 lhs, const FixedPointReal_4& rhs ) { lhs -= rhs; return lhs; }
        friend FixedPointReal_4 operator*( FixedPointReal_4 lhs, const FixedPointReal_4& rhs ) { lhs *= rhs; return lhs; }
        friend FixedPointReal_4 operator/( FixedPointReal_4 lhs, const FixedPointReal_4& rhs ) { lhs /= rhs; return lhs; }

        bool operator==( const FixedPointReal_4& rhs ) const { return _value == rhs._value; }
        bool operator!=( const FixedPointReal_4& rhs ) const { return _value != rhs._value; }
        bool operator< ( const FixedPointReal_4& rhs ) const { return _value <  rhs._value; }
        bool operator> ( const FixedPointReal_4& rhs ) const { return _value >  rhs._value; }
        bool operator<=( const FixedPointReal_4& rhs ) const { return _value <= rhs._value; }
        bool operator>=( const FixedPointReal_4& rhs ) const { return _value >= rhs._value; }

        explicit operator int8_t() const   { return (int8_t)(_value >> 16); }
        explicit operator uint8_t() const  { return (uint8_t)(_value >> 16); }
        explicit operator int16_t() const  { return (int16_t)(_value >> 16); }
        explicit operator uint16_t() const { return (uint16_t)(_value >> 16); }
        explicit operator int32_t() const  { return (int32_t)(_value >> 16); }
        explicit operator uint32_t() const { return (uint32_t)(_value >> 16); }

        FixedPointReal_4 fixed_abs() const {
            return FixedPointReal_4((_value < 0) ? -_value : _value, true);
        }

        FixedPointReal_4 sqrt() const;

        /**
        * @brief Computes the Trigonometric Sine of an angle in degrees.
        * Normalizes input to 0-359 and maps input based on quadrant to 0-90 degree lookup table.
        */
        static FixedPointReal_4 sin(int16_t deg);

        /**
        * @brief Computes the Trigonometric Cosine of an angle in degrees.
        * Implements a 90-degree phase shift to convert cos into sin, then solve for sin.
        */
        static FixedPointReal_4 cos(int16_t deg) {
            return sin(deg + 90);
        }

        /**
        * @brief Computes the Trigonometric Arc-Tangent of an angle in degrees.
        * Reduces the ratio to a 0.0 to 1.0 limit to represent the first octant (0-45 deg), 
        * runs a 5-step Binary Search across the Flash tangent matrix, then tracks heading signs 
        * to map output angles from 0 to 359 degrees.
        */
        static int16_t atan2(const FixedPointReal_4& dy, const FixedPointReal_4& dx);
        
        size_t printTo(Print& p) const;
        
    };

    /**
    * @brief First quadrant sine lookup table (0 to 90 degrees)
    */
    const FixedPointReal_4 sin_table_90[] PROGMEM = {
        FP4_RAW(0.00000), FP4_RAW(0.01745), FP4_RAW(0.03490), FP4_RAW(0.05234), FP4_RAW(0.06976),
        FP4_RAW(0.08716), FP4_RAW(0.10453), FP4_RAW(0.12187), FP4_RAW(0.13917), FP4_RAW(0.15643),
        FP4_RAW(0.17365), FP4_RAW(0.19081), FP4_RAW(0.20791), FP4_RAW(0.22495), FP4_RAW(0.24192),
        FP4_RAW(0.25882), FP4_RAW(0.27564), FP4_RAW(0.29237), FP4_RAW(0.30902), FP4_RAW(0.32557),
        FP4_RAW(0.34202), FP4_RAW(0.35837), FP4_RAW(0.37461), FP4_RAW(0.39073), FP4_RAW(0.40674),
        FP4_RAW(0.42262), FP4_RAW(0.43837), FP4_RAW(0.45399), FP4_RAW(0.46947), FP4_RAW(0.48481),
        FP4_RAW(0.50000), FP4_RAW(0.51504), FP4_RAW(0.52992), FP4_RAW(0.54464), FP4_RAW(0.55919),
        FP4_RAW(0.57358), FP4_RAW(0.58779), FP4_RAW(0.60182), FP4_RAW(0.61566), FP4_RAW(0.62932),
        FP4_RAW(0.64279), FP4_RAW(0.65606), FP4_RAW(0.66913), FP4_RAW(0.68200), FP4_RAW(0.69466),
        FP4_RAW(0.70711), FP4_RAW(0.71934), FP4_RAW(0.73135), FP4_RAW(0.74314), FP4_RAW(0.75471),
        FP4_RAW(0.76604), FP4_RAW(0.77715), FP4_RAW(0.78801), FP4_RAW(0.79864), FP4_RAW(0.80902),
        FP4_RAW(0.81915), FP4_RAW(0.82904), FP4_RAW(0.83867), FP4_RAW(0.84805), FP4_RAW(0.85717),
        FP4_RAW(0.86603), FP4_RAW(0.87462), FP4_RAW(0.88295), FP4_RAW(0.89101), FP4_RAW(0.89879),
        FP4_RAW(0.90631), FP4_RAW(0.91355), FP4_RAW(0.92050), FP4_RAW(0.92718), FP4_RAW(0.93358),
        FP4_RAW(0.93969), FP4_RAW(0.94552), FP4_RAW(0.95106), FP4_RAW(0.95630), FP4_RAW(0.96126),
        FP4_RAW(0.96593), FP4_RAW(0.97030), FP4_RAW(0.97437), FP4_RAW(0.97815), FP4_RAW(0.98163),
        FP4_RAW(0.98481), FP4_RAW(0.98769), FP4_RAW(0.99027), FP4_RAW(0.99255), FP4_RAW(0.99452),
        FP4_RAW(0.99619), FP4_RAW(0.99756), FP4_RAW(0.99863), FP4_RAW(0.99939), FP4_RAW(0.99985),
        FP4_RAW(1.00000)
    };

    /**
    * @brief Tangent evaluation table for the first octant (0 to 45 degrees)
    */
    const FixedPointReal_4 tan_table_45[] PROGMEM = {
        FP4_RAW(0.00000), FP4_RAW(0.01746), FP4_RAW(0.03492), FP4_RAW(0.05241), FP4_RAW(0.06993),
        FP4_RAW(0.08749), FP4_RAW(0.10510), FP4_RAW(0.12278), FP4_RAW(0.14054), FP4_RAW(0.15838),
        FP4_RAW(0.17633), FP4_RAW(0.19438), FP4_RAW(0.21256), FP4_RAW(0.23087), FP4_RAW(0.24933),
        FP4_RAW(0.26795), FP4_RAW(0.28675), FP4_RAW(0.30573), FP4_RAW(0.32492), FP4_RAW(0.34433),
        FP4_RAW(0.36397), FP4_RAW(0.38386), FP4_RAW(0.40403), FP4_RAW(0.42447), FP4_RAW(0.44523),
        FP4_RAW(0.46631), FP4_RAW(0.48773), FP4_RAW(0.50953), FP4_RAW(0.53171), FP4_RAW(0.55431),
        FP4_RAW(0.57735), FP4_RAW(0.60086), FP4_RAW(0.62487), FP4_RAW(0.64941), FP4_RAW(0.67451),
        FP4_RAW(0.70021), FP4_RAW(0.72654), FP4_RAW(0.75355), FP4_RAW(0.78129), FP4_RAW(0.80978),
        FP4_RAW(0.83910), FP4_RAW(0.86929), FP4_RAW(0.90040), FP4_RAW(0.93252), FP4_RAW(0.96569),
        FP4_RAW(1.00000)
    };

#endif