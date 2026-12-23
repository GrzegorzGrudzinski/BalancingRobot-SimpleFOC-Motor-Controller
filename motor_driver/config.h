/*
    config.h

*/

#pragma once

typedef enum {
    ERR_OK,
    ERR_INIT,
    ERR_COMMUNICATION,
    ERR_INV_COMMAND,
    ERR_IS_NAN,
    ERR_COM_TIMEOUT,
    ERR_MOTOR_STALL,   
    ERR_DESYNC,        
    ERR_OPPOSITE_SPIN    
} error_states_t;

extern error_states_t error_state;
extern bool sys_error;

typedef enum {
  STANDBY,
  CONNECT,
  INIT,
  MOTOR_TEST,
  RUN,
  STOP,
  ERROR
} robot_states_t; 

extern robot_states_t state;
// =====================================
// COMMUNICATION
// =====================================
#define RX_PIN 16  // ESP32 RX Pin 
#define TX_PIN 17  // ESP32 TX Pin
#define UART_NR 2

#define COMM_TIMEOUT_MS 50 // 0.05 sec

// =====================================
// ENCODERS
// =====================================
// ABI
#define ENC1_A  18
#define ENC1_B  19
#define ENC1_PPR    1000

#define ENC2_A  5
#define ENC2_B  23
#define ENC2_PPR    1000

// SPI
#define HSPI_MISO 19 // MISO (Master In Slave Out)
#define HSPI_MOSI 23 // MOSI (Master Out Slave In)
#define HSPI_SCLK 18 // CLOCK (SCK)
#define HSPI1_SS  5  // Chip Select (CS) for motor 1
#define HSPI2_SS  15 // Chip Select (CS) for motor 2

// =====================================
// MOTORS & DRIVERS
// =====================================
// M0
#define M1_PP   7
#define M1_A    32
#define M1_B    33
#define M1_C    25
#define M1_EN   22

// M1
#define M2_PP   7
#define M2_A    26
#define M2_B    27
#define M2_C    14
#define M2_EN   12

#define DRIVER_V_LIMIT 6
#define MOT_A_LIMIT 6.0f
#define MOT_V_LIMIT 2.0f
#define MOT_V_ALIGN_LIMIT 0.9f
// #define MOT_TORQUE_CTRL_TYPE TorqueControlType::estimated_current
// #define MOT_TORQUE_CTRL_TYPE TorqueControlType::voltage

#define MOT_CURRENT_CONTROL 1
#define MOT_VOLTAGE_CONTROL 0

#define MOT_CONTROL_TYPE MOT_CURRENT_CONTROL
#define MOT_KV  360.0f
#define MOT_R   0.27f

#define MOT_VEL_FILTER  0.05f

#define MOT_DIRECTION_CW  1
#define MOT_DIRECTION_CCW -1
#define MOT_DIRECTION     MOT_DIRECTION_CCW

// =====================================
// SAFETY LIMITS
// =====================================
#define MOT_LIMIT          4.0f  // Motor target limit

#define STALL_TORQUE_MIN   2.0f    // Min target (A / V) leading to movement 
#define STALL_VEL_MAX      1.0f   // Max vel. considered as no movement
#define STALL_TIMEOUT_MS   500   // Timeout (in ms) of stall before throwing error

#define MAX_DESYNC_VEL_RAD    35.0f  // Max vel difference between wheels
#define MAX_OPPOSITE_VEL_RAD  15.0f  // 
#define SPIN_TIMEOUT_MS       200   // 

#define MOT_K_SYNC_WHEELS   0.2f  // [A/rad]
#define MOT_D_SYNC_WHEELS   0.02f   // [A/(rad/s)] ??

#define MOT_SYNC_MAX        0.5f    // [A]
#define MOT_SYNC_IN_RUN     1       // 1: wheel sync in RUN, 0: off, the STM yaw loop holds the heading

#define SYNC_TURN_ENTER 0.08f   // above -> turning
#define SYNC_TURN_EXIT  0.04f   // below -> going

#define DESYNC_TIMEOUT  100     // timer to ignore noise

// =====================================
// FRICTION COMPENSATION (step 14.12)
// =====================================
#define FRIC_COMP_DEFAULT   1        // state after boot: 0 off, 1 on; 'F0'/'F1' over USB changes it
#define FRIC_I_COULOMB      0.215f   // [A] kinetic friction (both motors 0.21-0.22 A)
#define FRIC_K_KINETIC      0.7f     // [-] share compensated while turning (< 1: no negative damping)
#define FRIC_W_SMOOTH       0.5f     // [rad/s] tanh width
#define FRIC_W_STUCK        0.3f     // [rad/s] below: wheel counts as stuck
#define FRIC_I_BREAKAWAY    0.15f    // [A] well below the smallest break-away (0.35 A)
#define FRIC_I_DEAD         0.05f    // [A] no help for smaller commands
#define FRIC_I_RAMP         0.15f    // [A] help reaches full value at FRIC_I_DEAD + FRIC_I_RAMP


