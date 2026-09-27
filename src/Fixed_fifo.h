 #ifndef FIXED_FIFO_H
 #define FIXED_FIFO_H
    #include <stddef.h>
    template <typename T, size_t Size>
    class FixedFIFO {
        // Compile-time check: Size must be greater than 0 AND a power of 2 to allow to the modulo optimization
        static_assert(Size > 0 && (Size & (Size - 1)) == 0, "FIFO Size must be a power of 2!");

    private:
        T buffer[Size];
        size_t head;
        size_t tail;
        size_t count;

        // Bitwise mask helper: "Introduction to Embedded Systems" by Edward Ashford Lee and Sanjit Arunkumar Seshia
        static constexpr size_t Mask = Size - 1;

    public:
        FixedFIFO() : head(0), tail(0), count(0) {}
        
        bool isFull() const { return count == Size; }
        bool isEmpty() const { return count == 0; }
        size_t getCount() const { return count; }

        bool push(const T &data) {
            if (isFull()) {
                return false;
            }
            buffer[head] = data;
            
            // OPTIMIZED: Bitwise masking replaces the slow modulo operator
            head = (head + 1) & Mask; 
            count++;
            return true;
        }

        bool pop(T &data) {
            if (isEmpty()) {
                return false;
            }
            data = buffer[tail];
            
            // OPTIMIZED: Bitwise masking replaces the slow modulo operator
            tail = (tail + 1) & Mask;
            count--;
            return true;
        }

        void clear() {
            T d;
            while (pop(d)) {};
        }
    };
#endif