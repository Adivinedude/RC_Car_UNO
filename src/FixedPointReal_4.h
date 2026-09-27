#ifndef FIXEDPOINTREAL_4_H
#define FIXEDPOINTREAL_4_H
    #include <stdint.h>
    #include <stddef.h>
    #include "Stream.h"

    /**
     * @brief Compile-time macro converter for raw float values.
     * Multiplies the literal parameter by 65536.0 (2^16) at compile time.
     * This guarantees absolute precision transitions with ZERO runtime CPU overhead.
     */
    #define FP4_RAW(val) FixedPointReal_4( (int32_t)( (val) * 65536.0 ), true)

    /**
     * @class FixedPointReal_4
     * @brief High-efficiency Q16.16 Fixed-Point Math Engine.
     * Statically maps a 32-bit integer payload: the upper 16 bits manage the whole integer number, 
     * while the lower 16 bits manage the fractional remainder (scaling denominator = 65536).
     * Bypasses floating-point computation emulation penalties on the 8-bit AVR architecture.
     */
    class FixedPointReal_4 : public Printable {
    private:
        int32_t _value; ///< Internal raw binary representation scaled by 65536 (2^16)

    public:
        // ==========================================
        // SYSTEM CONSTRUCTORS & INITIALIZERS
        // ==========================================

        /**
         * @brief Safe Direct Raw Constructor.
         * Bypasses scaling calculations when loading pre-computed raw integer bits.
         */
        constexpr FixedPointReal_4( int32_t rawValue, bool ) : _value( rawValue ) {}

        /**
         * @brief Default Constructor. Initializes the coordinate or tracking variable to zero.
         */
        FixedPointReal_4() : _value( 0 ) {}
        
        /**
         * @brief Integer Promotion Overloads.
         * Replaces costly numeric base multiplication with an instant, single-cycle 
         * hardware bitwise shift left (`<< 16`) to move whole values into the upper Q16 window.
         */
        FixedPointReal_4( uint8_t whole )  : _value( ((int32_t)whole) << 16 ) {}
        FixedPointReal_4( int8_t whole )   : _value( ((int32_t)whole) << 16 ) {}
        FixedPointReal_4( uint16_t whole ) : _value( ((int32_t)whole) << 16 ) {}
        FixedPointReal_4( int16_t whole )  : _value( ((int32_t)whole) << 16 ) {}
        FixedPointReal_4( uint32_t whole ) : _value( ((int32_t)whole) << 16 ) {}
        FixedPointReal_4( int32_t whole )  : _value( ((int32_t)whole) << 16 ) {}

        /**
         * @brief Dynamic Mixed Splitting Constructor.
         * Accepts a base integer paired with a fractional payload pre-scaled out of 10000 
         * to easily parse standard 4-digit numeric values.
         */
        FixedPointReal_4(int32_t whole, uint32_t fraction) {
            // Converts the base-10 fractional component into binary Q16 space: (fraction * 65536) / 10000
            int32_t fracPart = ((int64_t)fraction * 65536) / 10000;
            if (whole < 0) {
                _value = ((int32_t)whole << 16) - fracPart;
            } else {
                _value = ((int32_t)whole << 16) + fracPart;
            }
        }

        /**
         * @brief Direct Raw Value Retrieval.
         * Allows adjacent internal kinematic drivers or path navigators to inspect the internal bits.
         */
        int32_t getRaw() const { return _value; }

        // ==========================================
        // COMPOUND ALGEBRAIC OPERATORS
        // ==========================================

        /**
         * @brief In-Place Addition. Pure hardware operation with no scaling penalties.
         */
        FixedPointReal_4& operator+=( const FixedPointReal_4& rhs ) { _value += rhs._value; return *this; }
        
        /**
         * @brief In-Place Subtraction. Performs standard direct arithmetic tracking.
         */
        FixedPointReal_4& operator-=( const FixedPointReal_4& rhs ) { _value -= rhs._value; return *this; }
        
        /**
         * @brief In-Place Multiplication.
         * Intercepts 32-bit values, upcasts to a temporary 64-bit space to safely handle overflow,
         * then drops the scale window down 16 bits (`>> 16`) to maintain the Q16.16 format.
         */
        FixedPointReal_4& operator*=( const FixedPointReal_4& rhs ) {
            _value = (int32_t)( ( (int64_t)_value * rhs._value ) >> 16 );
            return *this;
        }
        
        /**
         * @brief In-Place Division.
         * Pre-scales the numerator left by 16 bits (`<< 16`) within a 64-bit accumulator,
         * preventing precision loss before executing the integer hardware division instruction.
         */
        FixedPointReal_4& operator/=( const FixedPointReal_4& rhs ) {
            _value = (int32_t)( ( (int64_t)_value << 16 ) / rhs._value );
            return *this;
        }

        // ==========================================
        // BINARY MATHEMATICAL OPERATORS
        // ==========================================
        friend FixedPointReal_4 operator+( FixedPointReal_4 lhs, const FixedPointReal_4& rhs ) { lhs += rhs; return lhs; }
        friend FixedPointReal_4 operator-( FixedPointReal_4 lhs, const FixedPointReal_4& rhs ) { lhs -= rhs; return lhs; }
        friend FixedPointReal_4 operator*( FixedPointReal_4 lhs, const FixedPointReal_4& rhs ) { lhs *= rhs; return lhs; }
        friend FixedPointReal_4 operator/( FixedPointReal_4 lhs, const FixedPointReal_4& rhs ) { lhs /= rhs; return lhs; }

        // ==========================================
        // SPATIAL COMPARISON OPERATORS
        // ==========================================
        bool operator==( const FixedPointReal_4& rhs ) const { return _value == rhs._value; }
        bool operator!=( const FixedPointReal_4& rhs ) const { return _value != rhs._value; }
        bool operator< ( const FixedPointReal_4& rhs ) const { return _value <  rhs._value; }
        bool operator> ( const FixedPointReal_4& rhs ) const { return _value >  rhs._value; }
        bool operator<=( const FixedPointReal_4& rhs ) const { return _value <= rhs._value; }
        bool operator>=( const FixedPointReal_4& rhs ) const { return _value >= rhs._value; }

        // ==========================================
        // TYPE CASTING DOWN-CONVERSIONS
        // ==========================================
        
        /**
         * @brief Downcast Operators.
         * Drops the fractional 16-bit remainder using a fast arithmetic bit shift right (`>> 16`).
         * This converts the value back to a standard whole integer value instantly.
         */
        explicit operator int8_t() const   { return (int8_t)(_value >> 16); }
        explicit operator uint8_t() const  { return (uint8_t)(_value >> 16); }
        explicit operator int16_t() const  { return (int16_t)(_value >> 16); }
        explicit operator uint16_t() const { return (uint16_t)(_value >> 16); }
        explicit operator int32_t() const  { return (int32_t)(_value >> 16); }
        explicit operator uint32_t() const { return (uint32_t)(_value >> 16); }

        // ==========================================
        // ADVANCED MATH UTILITIES
        // ==========================================

        /**
         * @brief Absolute Value Calculator.
         * Uses a conditional check to flip negative values, ensuring positive metrics.
         * @return A new positive FixedPointReal_4 instance.
         */
        FixedPointReal_4 fixed_abs() const {
            return FixedPointReal_4((_value < 0) ? -_value : _value, true);
        }

        /**
         * @brief High-Speed Digit-by-Digit Square Root (Lee's Binary Search Method).
         * Calculates the square root of Q16.16 values using integer shifts and subtractions.
         * Shifts the internal value left by 16 bits (`<< 16`) inside a 64-bit container to match 
         * the Q16 formatting windows, completely bypassing float calculations.
         * @return The square root value wrapped inside a FixedPointReal_4 object.
         */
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

        /**
         * @brief Forward Trigonometric Sine Interface.
         * Maps global tracking orientations cleanly by extracting matching values from Flash tables.
         * @param deg The target geometric angle tracking variable (constrained from 0 to 359).
         * @return The resulting directional factor wrapped inside a FixedPointReal_4 container.
         */
        static FixedPointReal_4 fixed_sin(int16_t deg);

        /**
         * @brief Forward Trigonometric Cosine Interface.
         * Shifts the requested angle by 90 degrees to calculate the projection factor via the sine array.
         * @param deg The target geometric angle tracking variable (constrained from 0 to 359).
         */
        static FixedPointReal_4 fixed_cos(int16_t deg);

        /**
         * @brief Inverse Coordinate Arc-Tangent Evaluator.
         * Compares local change ratios dy and dx to identify the target path vector angle.
         * @return An absolute integer angle heading in degrees (ranging from 0 to 359).
         */
        static int16_t fixed_atan2(const FixedPointReal_4& dy, const FixedPointReal_4& dx);
        
        /*** @brief Virtual Serial Output Interface.
        * Implements the internal Printable hook configuration to handle output formatting.
        * Extracts the whole number, places the radix dot, and appends the pre-scaled 4-digit fraction.*/
        virtual size_t printTo(Print& p) const override {
            size_t bytesWritten = 0;
            int32_t tempVal = _value;  // Format negative numbers cleanly on the terminal
            if (tempVal < 0) {
                bytesWritten += p.write('-');
                tempVal = -tempVal;
            }
            uint32_t absVal = (uint32_t)tempVal;  // Extract and output the whole integer part (upper 16 bits)
            bytesWritten += p.print(absVal >> 16);
            bytesWritten += p.write('.');
            // Re-scale the binary fractional portion back to base-10 text coordinates
            uint32_t fraction = (uint32_t)(((int64_t)(absVal & 0xFFFF) * 10000) >> 16);  
            // Append explicit leading zeroes for fractions less than 1000 (e.g., 0.0045)
            uint32_t paddingScale = 1000;
            while (paddingScale > 1 && fraction < paddingScale) {
                bytesWritten += p.write('0');
                paddingScale /= 10;
            }  // Output the remaining fractional string payload
            bytesWritten += p.print(fraction);
            return bytesWritten;
        }
    };
#endif