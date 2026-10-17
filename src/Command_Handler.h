#ifndef COMMAND_HANDLER_H
#define COMMAND_HANDLER_H
    #include "../config.h"
    #include "FixedPointReal.h"
    #include "Fixed_fifo.h"
    #include "TB6612.h"

    #ifndef COMMAND_HANDLER_FIFO_SIZE
        #define COMMAND_HANDLER_FIFO_SIZE 8
    #endif

    // Compile-time configuration for the transaction registry array depth
    #ifndef REGISTRY_MAX_PENDING
        #define REGISTRY_MAX_PENDING 4
    #endif

    /**
     * @enum eSOURCE_IDENTIFIERS
     * @brief Identifies the functional block requesting an operation.
     */
enum eSOURCE_IDENTIFIERS : uint8_t
    {
        SRC_NONE = 0,
        SRC_SERIAL,
        SRC_IR,
        SRC_US_SCANNER,
        SRC_AUTOPILOT
    };

    enum DIRECTION_IDENTIFIERS : uint8_t
    {
        CH_LEFT_DIRECTION_BIT = 0x01,
        CH_RIGHT_DIRECTION_BIT = 0X02
    };

    enum SPEED_CONTROL_IDENTIFIERS : uint8_t
    {
        CH_DIRECTION_BITS = 0,
        CH_SPEED_LEFT,
        CH_SPEED_RIGHT
    };

    /**
     * @enum eSYSTEM_COMMANDS
     * @brief System commands sequential expansion starting directly from the drive list EOL.
     */
    enum eSYSTEM_COMMANDS : uint8_t
    {
        CMD_SERVO_JOG = DRIVE_EOL + 1,
        CMD_SERVO_MOVE,
        CMD_ULTRASONIC_CHECK,
        SYSTEM_EOL
    };

    /**
     * @struct s_command_struct
     * @brief Unified payload communication packet utilizing zero-overhead memory overlapping.
     */
    struct s_command_struct
    {
        uint8_t cmd;
        uint8_t source_id;
        
        union 
        {
            // Layout 1: Drive controls (cmd < DRIVE_EOL)
            struct {
                FixedPointReal distance;
                FixedPointReal speed;
            } drive;

            // Layout 2: Servo absolute Move (cmd == CMD_SERVO_JOG)
            struct {
                uint8_t id;
                uint8_t angle;
            } servo_angle;

            // Layout 3: Servo relitave Move (cmd == CMD_SERVO_MOVE)
            struct {
                uint8_t cmd;
            } servo_cmd;

            // Layout 4: Distance Sensors (cmd == CMD_ULTRASONIC_CHECK)
            struct {
                uint8_t type;
                FixedPointReal distance;
            } sensor;

            uint32_t raw_payload[2]; 
        };

        // 1. Default constructor: tells the compiler how to safely instantiate an empty command structure
        s_command_struct() : cmd(0), source_id(0) {
            raw_payload[0] = 0;
            raw_payload[1] = 0;
        }

        // 2. Copy Assignment Operator: allows raw memory replication inside your FixedFIFO array assignments
        s_command_struct& operator=(const s_command_struct& rhs) {
            if (this != &rhs) {
                cmd = rhs.cmd;
                source_id = rhs.source_id;
                // Explicitly copy the largest union member to replicate the raw underlying bits
                raw_payload[0] = rhs.raw_payload[0];
                raw_payload[1] = rhs.raw_payload[1];            
            }
            return *this;
        }

        // 3. Copy Constructor: defines how to clone structures onto the stack for value parameter passing
        s_command_struct(const s_command_struct& other) {
            cmd = other.cmd;
            source_id = other.source_id;
            raw_payload[0] = other.raw_payload[0];
            raw_payload[1] = other.raw_payload[1];
        }
    };

    /**
     * @struct s_pending_request
     * @brief Transaction ledger entry tracking listeners for active hardware updates.
     */
    struct s_pending_request
    {
        uint8_t source_id;
        uint8_t request_type;
    };


    class cCommand_Handler
    {
        public:
            cCommand_Handler()=delete;
            static void push( s_command_struct s );
            static uint32_t loop();

        private:
            // Input sequencing queue
            static FixedFIFO< s_command_struct, COMMAND_HANDLER_FIFO_SIZE> p_fifo;    
            static uint8_t p_state;  

            // Flat Asynchronous Transaction Registry Array
            static s_pending_request p_registry[REGISTRY_MAX_PENDING];
            static uint8_t           p_registry_count;
    };

#endif
