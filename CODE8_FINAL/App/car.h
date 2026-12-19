#ifndef CAR_H
#define CAR_H
#include "stm32f10x.h"
#include "control_config.h"

#define BT_BAUD         9600u
#define DUTY_LIMIT      634
/* 位掩码：bit0=左前 bit1=左后 bit2=右前 bit3=右后，实测左前/右前/右后反转故设为 0x0D */
#define MOTOR_INVERT    0x0D
/* 经12月12日实车日志交叉验证：左右电机与MPU6050 Z轴极性均无需软件翻转(MOTOR_SWAP_LR=0, GYRO_Z_INVERT=0) */
#define MOTOR_SWAP_LR   0
#define GYRO_Z_INVERT   0
#define ENC_LEFT_INVERT  1
#define ENC_RIGHT_INVERT 0
/* 开启左右速度闭环后不再需要手动硬砍右轮 PWM，恢复 1000 对称 */
#define LEFT_TRIM       1000
#define RIGHT_TRIM      1000

void board_init(uint8_t bluetooth_enabled);
void motor_set(uint8_t ch, int16_t pwm);
void motor_brake_all(void);
void motor_stop_all(void);
int16_t motor_get_left(void);
int16_t motor_get_right(void);

int32_t enc_get_left(void);
int32_t enc_get_right(void);
void enc_reset(void);

uint8_t sensor_read(void);
uint8_t sensor_mask(void);
uint8_t sensor_raw(void);
uint8_t sensor_blue(void);
void sensor_restore_calibration(uint8_t blue, uint8_t right_channel);
void sensor_start_calibration(void);
uint8_t sensor_learned_count(void);
uint8_t sensor_right_channel(void);
uint8_t sensor_align_right(void);

void bt_send_sensor_bits(uint8_t raw);
void bt_send_sensor_detail(void);
uint8_t bt_getc(char *c);
uint8_t bt_tx_idle(void);
uint32_t bt_get_dropped(void);
void bt_send_num(int32_t v);
void bt_send_char(char c);
void bt_send_mask(uint8_t mask);
void bt_send_str(const char *s);

uint8_t mpu_is_ok(void);
void mpu_calibrate(void);
void mpu_auto_zero_idle(void);
void mpu_update_10ms(void);
int16_t mpu_get_gz_dps10(void);
int32_t mpu_get_yaw_deg10(void);
void mpu_reset_yaw(void);

void led_on(void);
void led_off(void);
void led_toggle(void);
void delay_ms(uint32_t ms);
uint32_t millis(void);

#endif
