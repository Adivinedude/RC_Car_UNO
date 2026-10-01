#ifndef FIXEDPOINTREAL_4_H
#define FIXEDPOINTREAL_4_H
    #include <stdint.h>
    #include <stddef.h>
    #include "Stream.h"


    #define FP4_RAW(val) FixedPointReal_4( (int32_t)( (val) * 65536.0 ), true)
    #define FP4_PI FP4_RAW(3.1416)

    class FixedPointReal_4{
    private:
        int32_t _value; ///< Internal raw binary representation scaled by 65536 (2^16)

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

        FixedPointReal_4 fixed_sqrt() const {
            if (_value <= 0) return FixedPointReal_4(0, true);

            uint64_t op = ((uint64_t)_value) << 16; ///< Scaled evaluation accumulator
            uint64_t res = 0;                       ///< Result register tracking root progression
            uint64_t one = (uint64_t)1 << 62;       ///< Evaluation bit mask starting at highest power of 4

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

        static FixedPointReal_4 fixed_sin(int16_t deg);

        static FixedPointReal_4 fixed_cos(int16_t deg);

        static int16_t fixed_atan2(const FixedPointReal_4& dy, const FixedPointReal_4& dx);
        
        size_t printTo(Print& p) const {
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
    };
#endif