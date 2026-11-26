#include <stdint.h>
/*
    comm.cpp
*/

#include "esp32-hal.h"
#include <Arduino.h>
#include <SimpleFOC.h> // for commander interface
#include "comm.h"
#include "motor.h" // for motor object

static HardwareSerial SerialCTRL(UART_NR); 

MotorPacket_t rx_data = {0}; // 
static FeedbackPacket_t tx_data = {0};

static uint8_t rx_buffer[FRAME_SIZE]; 
volatile bool rx_msg_received = false; 

uint32_t last_valid_msg_time = 0;
bool comm_timeout = false;
static uint32_t last_connection_time = 0;
volatile bool connection_timer_flag = false; 


error_states_t error_state = ERR_OK;
bool sys_error = false;


// instantiate the commander
Commander command = Commander(Serial);
// Motor test mode command
bool motor_test_enabled_flag = false;
//
void doTarget(char* cmd) { 
    if (motor_test_enabled_flag) {
        command.scalar(&mot1_target, cmd);
        command.scalar(&mot2_target, cmd);
    } else {
        Serial.println("Motor Test Mode disabled. To enable it enter S command");
    }
}

// Init command
bool user_start_trigger = false;  // Init start flag (from serial)
bool foc_initialized = false;     // FOC initialized flag

void doInitMotors(char* cmd) { 
  user_start_trigger = true; 
}

// Debug command
#define SERIAL_DEBUG 1
static bool debug_enabled = false;

void doToggleDebug(char* cmd) {
  debug_enabled = !debug_enabled;
  Serial.println(debug_enabled ? "Debug ON" : "Debug OFF");
}
// Friction compensation: 'F1' on, 'F0' off, 'F' prints the state
void doFrictionComp(char* cmd) {
    if (cmd[0] == '1')      friction_comp_on = true;
    else if (cmd[0] == '0') friction_comp_on = false;
    Serial.println(friction_comp_on ? "Friction comp ON" : "Friction comp OFF");
}
void doToggleTest(char* cmd) {
  motor_test_enabled_flag = !motor_test_enabled_flag;
  Serial.println(motor_test_enabled_flag ? "Test Mode ON" : "Test Mode OFF");
}
void doStop(char* cmd) {
    state = STOP;
    Serial.println(motor_test_enabled_flag ? "Test Mode ON" : "Test Mode OFF");  // TODO
}


//////////////////////////////
void comm_init() {
#if SERIAL_DEBUG
    Serial.begin(115200);
    SimpleFOCDebug::enable(&Serial);
    
    command.add('T', doTarget, "Target current");
    command.add('D', doToggleDebug, "Toggle Debug Telemetry");
    command.add('F', doFrictionComp, "Friction comp: F1 on, F0 off");
    command.add('S', doToggleTest, "Toggle Motor Test Mode"); //
    command.add('I', doInitMotors, "Init/Start FOC"); 
    command.add('X', doStop, "Stop motors"); 
#endif

  // communication with master
  SerialCTRL.begin(COMM_BAUD, SERIAL_8N1, RX_PIN, TX_PIN);
}

void connection_timer() {
  if (millis() - last_connection_time > 50) {
      connection_timer_flag = true;
      last_connection_time = millis();
  }
}

uint8_t calculate_checksum(void* data, size_t length)
{
    if(length==0 ) return 0;

    uint8_t crc = 0;
    uint8_t* byte = (uint8_t*)data;

    for (size_t i = 0; i < length-1; i++) {
        crc ^= byte[i];
        for (uint8_t b = 0; b < 8; b++)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }

    return crc;
}

void process_commands()
{
    static uint8_t rx_state = 0; // 0 -looking for start byte, 1 - receiving data
    static uint8_t rx_index = 0;

    while (SerialCTRL.available() > 0) {
        uint8_t incoming_byte = SerialCTRL.read();

        if (rx_state == 0) {
            if (incoming_byte == 0xAA) { // Start byte found
                rx_buffer[0] = incoming_byte;
                rx_index = 1;
                rx_state = 1;
            }
        }
        else if (rx_state == 1) {
            rx_buffer[rx_index] = incoming_byte;
            rx_index++;

            // Full packet received?
            if(rx_index >= FRAME_SIZE) {
                //calcuate checksum and verify
                uint8_t checksum = calculate_checksum(rx_buffer, FRAME_SIZE);
                if (rx_buffer[FRAME_SIZE-1] == checksum) {
                    // rx_data.startByte = rx_buffer[0];
                    // rx_data.command   = rx_buffer[1];
                    // memcpy(&rx_data.value1, &rx_buffer[2], sizeof(uint16_t));
                    // memcpy(&rx_data.value1, &rx_buffer[4], sizeof(float)); // float 1
                    // memcpy(&rx_data.value2, &rx_buffer[8], sizeof(float)); // float 2
                    // rx_data.checksum  = rx_buffer[12];
                    
                    memcpy(&rx_data, rx_buffer, FRAME_SIZE);

                    rx_msg_received = true;
                }
                else {
                    // error
                }
                rx_state = 0; // Reset state to look for next packet
            }
        }
    } // while
}

static uint16_t tx_seq = 0;
void send_feedback (
    uint8_t status_cmd, uint8_t error,
    float mot1_v, float mot1_p, float mot1_A, 
    float mot2_v, float mot2_p, float mot2_A  )
{
    tx_data.startByte = 0xBB;
    tx_data.status = status_cmd;
    tx_data.error  = error;
    tx_data.rx_seq = rx_data.seq;    
    tx_data.tx_seq = tx_seq++ ;    

    tx_data.mot1_vel = MOT_DIRECTION * mot1_v;
    tx_data.mot1_pos = MOT_DIRECTION * mot1_p;  
    tx_data.mot1_A   = MOT_DIRECTION * mot1_A; 

    tx_data.mot2_vel = MOT_DIRECTION * mot2_v;
    tx_data.mot2_pos = MOT_DIRECTION * mot2_p;  
    tx_data.mot2_A   = MOT_DIRECTION * mot2_A; 

    tx_data.checksum = calculate_checksum((uint8_t*)&tx_data, sizeof(FeedbackPacket_t));

    SerialCTRL.write((uint8_t*)&tx_data, sizeof(FeedbackPacket_t));
}


static const char* getErrorText(error_states_t state)
{
    switch (state) {
        case ERR_OK:            return "OK";
        case ERR_INIT:          return "INIT_FAILED";
        case ERR_COMMUNICATION: return "COMMUNICATION_ERROR";
        case ERR_INV_COMMAND:   return "INVALID_COMMAND";
        case ERR_IS_NAN:        return "TARGET_IS_NAN";
        case ERR_COM_TIMEOUT:   return "TIMEOUT";
        case ERR_MOTOR_STALL:   return "MOTOR_STALLED";  
        case ERR_DESYNC:        return "MOTORS_DESYNC"; 
        case ERR_OPPOSITE_SPIN: return "OPPOSITE_SPIN"; 
        default:                return "UNKNOWN_ERROR";
    }
}


void telemetry() {
    if (motor_test_enabled_flag) {
        static uint32_t last_sim_telemetry_time = 0;
        // 100 Hz (every 10 ms)
        if (millis() - last_sim_telemetry_time >= 10) { 
            last_sim_telemetry_time = millis();
            

            // Format: $time,target_m1,currnet_q_m1,velocity_m1,angle_m1,target_m2,currnet_q_m2,velocity_m2,angle_m2
            Serial.print("$");
            Serial.print(millis()); Serial.print(",");
            Serial.print(mot1_target); Serial.print(",");
            Serial.print(motor1.current.q); Serial.print(",");
            Serial.print(motor1.shaft_velocity); Serial.print(",");
            Serial.print(motor1.shaft_angle); Serial.print(","); 
            Serial.print(mot2_target); Serial.print(",");
            Serial.print(motor2.current.q); Serial.print(",");
            Serial.print(motor2.shaft_velocity); Serial.print(",");
            Serial.println(motor2.shaft_angle);                  
        }
    }
    else if (debug_enabled) {
        static uint32_t last_telemetry_time = 0;
        if (millis() - last_telemetry_time > 50) { // 20 Hz
            last_telemetry_time = millis();
            if (!sys_error && !motor_test_enabled_flag ) {
                Serial.print("Mot 1 target: ");
                Serial.print(mot1_target);
                Serial.print("\tMot1 voltage q: ");
                Serial.print(motor1.voltage.q);
                Serial.print("\tMot1 voltage d: ");
                Serial.print(motor1.voltage.d);
                Serial.print("\tMot1 velocity: ");
                Serial.print(motor1.shaft_velocity);
                Serial.print("\tMot1 angle: ");
                Serial.print(motor1.shaft_angle);
                
                Serial.print("\t\tMot 2 target: ");
                Serial.print(mot2_target);
                Serial.print("\tMot2 voltage q: ");
                Serial.print(motor2.voltage.q);
                Serial.print("\tMot2 voltage d: ");
                Serial.print(motor2.voltage.d);
                Serial.print("\tMot2 velocity: ");
                Serial.print(motor2.shaft_velocity);
                Serial.print("\tMot2 angle: ");
                Serial.println(motor2.shaft_angle);
            }
            else {
                Serial.print("ERROR\t");
                Serial.print(getErrorText(error_state));
                Serial.print("\tRX Command: ");
                Serial.print(rx_data.command, HEX);
                Serial.print(" ");
                Serial.print(rx_data.value1);
                Serial.print(" ");
                Serial.print(rx_data.value2);
                Serial.print("\tTarget 1 ");
                Serial.print(mot1_target);
                Serial.print("\tMot1 velocity: ");
                Serial.print(motor1.shaft_velocity);
                Serial.print("\tTarget 2 ");
                Serial.print(mot2_target);
                Serial.print("\tMot2 velocity: ");
                Serial.print(motor2.shaft_velocity);
                Serial.println("");
            }
        }
    }
}
