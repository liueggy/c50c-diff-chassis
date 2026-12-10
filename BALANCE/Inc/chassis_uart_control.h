#ifndef __CHASSIS_UART_CONTROL_H
#define __CHASSIS_UART_CONTROL_H

#include <stdint.h>

#define CHASSIS_UART_FRAME_SIZE                 11U
#define CHASSIS_UART_RX_RING_SIZE               128U
#define CHASSIS_UART_INTERBYTE_TIMEOUT_MS       50U
#define CHASSIS_UART_COMMAND_TIMEOUT_MS         500U
#define CHASSIS_UART_MAX_LINEAR_MM_S            700
#define CHASSIS_UART_MAX_ANGULAR_MRAD_S         1000
#define CHASSIS_UART_MAX_LINEAR_M_S             0.7f
#define CHASSIS_UART_MAX_ANGULAR_RAD_S          1.0f
/* vy field doubles as the lift-platform command: sign selects direction,
 * zero means hold (dynamic brake). Kept within the vy envelope. */
#define CHASSIS_UART_MAX_LIFT_MM_S              1000
#define CHASSIS_LIFT_UP                         (+1)
#define CHASSIS_LIFT_DOWN                       (-1)
#define CHASSIS_LIFT_HOLD                       0

#define CHASSIS_UART_STATUS_WAIT_ZERO           0U
#define CHASSIS_UART_STATUS_ACTIVE              1U
#define CHASSIS_UART_STATUS_TIMEOUT             2U
#define CHASSIS_UART_STATUS_PHYSICAL_DISABLED   3U
#define CHASSIS_UART_STATUS_RX_ERROR            4U

#define CHASSIS_COMMAND_DRIVE                     0x00U
#define CHASSIS_COMMAND_RELEASE                   0x10U
#define CHASSIS_COMMAND_BLE_TAKEOVER              0x11U
#define CHASSIS_COMMAND_GIMBAL_JOG_NEG            0x20U
#define CHASSIS_COMMAND_GIMBAL_JOG_POS            0x21U
#define CHASSIS_COMMAND_GIMBAL_POS                0x22U
#define CHASSIS_COMMAND_GIMBAL_VEL                0x23U

#define CHASSIS_GIMBAL_MAX_POS_MRAD               2950
#define CHASSIS_GIMBAL_MAX_VEL_MRAD_S             1200
#define CHASSIS_GIMBAL_DEFAULT_SPEED_CRAD_S       50U
#define CHASSIS_GIMBAL_MAX_SPEED_CRAD_S           120U

#define CHASSIS_GIMBAL_MODE_IDLE                  0U
#define CHASSIS_GIMBAL_MODE_JOG                   1U
#define CHASSIS_GIMBAL_MODE_POS                   2U
#define CHASSIS_GIMBAL_MODE_VEL                   3U
#define CHASSIS_GIMBAL_MODE_STOP                  4U

#define CHASSIS_GIMBAL_VEL_SUBMODE_RUN            0x00U
#define CHASSIS_GIMBAL_VEL_SUBMODE_DISABLE        0x01U

#define CHASSIS_SOURCE_NONE                       0U
#define CHASSIS_SOURCE_UART3                      3U
#define CHASSIS_SOURCE_BLUETOOTH                  4U

typedef struct
{
    uint8_t mode;
    int8_t jog;
    float target_rad;
    float speed_rad_s;
    float vel_rad_s;
    uint32_t updated_ms;
    uint32_t seq;
} ChassisGimbalCommand;

void ChassisUart_Reset(void);
void ChassisUart_PushByte(uint8_t byte, uint32_t now_ms);
void ChassisUart_RxError(void);
uint8_t ChassisUart_Step(uint32_t now_ms, uint8_t physical_allowed,
                      float *vx, float *wz, int8_t *lift);
uint8_t ChassisUart_Status(void);

void ChassisBluetooth_PushByte(uint8_t byte, uint32_t now_ms);
void ChassisBluetooth_RxError(void);
/* lift out: +1 up, -1 down, 0 hold (dynamic brake). */
int8_t ChassisControl_DamiaoJog(uint32_t now);
void ChassisControl_DamiaoCommand(uint32_t now, ChassisGimbalCommand *out);
uint8_t ChassisControl_Step(uint32_t now_ms, uint8_t physical_allowed, float *vx, float *wz,
                         int8_t *lift);
uint8_t ChassisControl_Status(void);
uint8_t ChassisControl_Source(void);
/* Display-only UART3 valid-command activity, 1 second grace period. */
uint8_t ChassisUart_LinkOnline(uint32_t now_ms);

#endif
