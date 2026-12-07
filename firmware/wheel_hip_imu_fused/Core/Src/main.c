/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Wheel + hip + IMU balance
  ******************************************************************************
 * The still IMU reading is level. Hips move 20 deg and hold within 5 deg
 * before the wheels are allowed to drive the body back to that level.
 * Gains and signs are in balance.h.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "usbd_cdc_if.h"
#include "robstride.h"
#include "bno085.h"
#include "motor.h"
#include "balance.h"
extern USBD_HandleTypeDef hUsbDeviceFS;
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  ST_WAIT_IMU = 0,
  ST_HOLD,
  ST_HIP,
  ST_RUN,
  ST_FAULT
} run_state_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define N_MOTORS              2
#define COUNTS_PER_WHEEL_REV  (11 * 4 * 50) /* 11 PPR, x4 edges, 50:1 gearbox */
#define HIP_REPLY_TIMEOUT_MS  1000u
#define IMU_START_TIMEOUT_MS  3000u
#define HIP_SAMPLE_MS         500u
#define HIP_SAMPLE_MIN        8u
#define CYCLE_TICKS           (BAL_PERIOD_US * 170u) /* SYSCLK = 170 MHz */
#define DIAG_PERIOD_MS        50u    /* RUN diagnostics, 20 lines per second */
#define SETPOINT_MAX_DEG      30.0f  /* stays inside the 37 deg fall cutoff */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
FDCAN_HandleTypeDef hfdcan1;
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;
SPI_HandleTypeDef hspi2;

/* USER CODE BEGIN PV */
static const uint8_t motor_ids[N_MOTORS] = {1, 2};

static BNO085_Data imu;
static run_state_t state = ST_WAIT_IMU;
static const char *fault_why = "startup";

static bool got_quat;
static bool got_gyro;
static float tilt_roll;
static float tilt_pitch;
static float tilt_sel;
static float rate_sel;
static float upright_zero;
static float setpoint_rad = -0.096;       /* s= command, added to the armed level */
static char cmd_line[24];
static uint8_t cmd_len;
static bool ack_pending;
static bool ack_ok;
static uint32_t last_imu_ms;
static uint32_t wait_imu_t0;
static uint32_t last_print_ms;

static bool still_timing;
static uint32_t still_since;
static float sum_tilt;
static uint32_t n_tilt;

static float sum_hip[N_MOTORS];
static uint32_t n_hip[N_MOTORS];
static uint32_t hip_t0;
static float rest_rad[N_MOTORS];
static float angle_rad[N_MOTORS];
static uint32_t last_rx_ms[N_MOTORS];
static bool angle_ok[N_MOTORS];
static uint8_t hip_faults[N_MOTORS];   /* fault bits seen since power-up */
static uint8_t hip_mode[N_MOTORS];     /* 0 Reset, 1 Cali, 2 Run (latest) */

static uint32_t enc_prev_a;
static uint16_t enc_prev_b;
static uint32_t cyc_prev;
static uint32_t t_next;
static bool wheels_released;
static bool enc_learned;
static uint32_t hip_engage_ms;
static uint32_t probe_t0;
static uint32_t probe_cnt_a;
static uint16_t probe_cnt_b;
static float enc_sign_a;
static float enc_sign_b;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
static void MX_SPI2_Init(void);
/* USER CODE BEGIN PFP */
static void service_imu(void);
static void compute_tilt(void);
static bool imu_is_still(void);
static void enter_fault(const char *why);
static void begin_hip_sample(void);
static void start_run(void);
static void run_once(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static int iround(float x)
{
  return (int)(x >= 0.0f ? x + 0.5f : x - 0.5f);
}

static int16_t iround16(float x)
{
  return (int16_t)iround(x);
}

/* CDC_Transmit_FS dereferences the class data; skip the print if USB is down. */
static void cdc_send(char *buf, int n)
{
  if (n <= 0 || hUsbDeviceFS.pClassData == NULL) {
    return;
  }
  if (n > 240) {
    n = 240;
  }
  CDC_Transmit_FS((uint8_t *)buf, (uint16_t)n);
}

/* printf float support is off in this build, so print x as "-12.34". */
static const char *f2(char *b, float x)
{
  int c = iround(x * 100.0f);
  const char *sign = (c < 0) ? "-" : "";
  if (c < 0) {
    c = -c;
  }
  snprintf(b, 16, "%s%d.%02d", sign, c / 100, c % 100);
  return b;
}

/* One command line: p=, i=, d= set the balance gains, s= the setpoint in
 * degrees from the armed level. The reply goes out at the next print slot,
 * so it does not collide with a diagnostics line still being sent. */
static void run_command(void)
{
  char *end;
  float x;
  float kp, ki, kd;
  char c = cmd_line[0];

  ack_pending = true;
  ack_ok = false;
  if (cmd_len < 3 || cmd_line[1] != '=') {
    return;
  }
  x = strtof(&cmd_line[2], &end);
  if (end == &cmd_line[2]) {
    return;
  }
  Balance_GetGains(&kp, &ki, &kd);
  if ((c == 'p' || c == 'i' || c == 'd') && x < 0.0f) {
    return;
  }
  if (c == 'p') {
    kp = x;
  } else if (c == 'i') {
    ki = x;
  } else if (c == 'd') {
    kd = x;
  } else if (c == 's') {
    if (x > SETPOINT_MAX_DEG || x < -SETPOINT_MAX_DEG) {
      return;
    }
    setpoint_rad = x * BAL_DEG2RAD;
  } else {
    return;
  }
  Balance_SetGains(kp, ki, kd);
  ack_ok = true;
}

/* Collect USB bytes into a line; Enter (CR or LF) runs it. */
static void service_serial(void)
{
  uint8_t c;

  while (CDC_ReadByte(&c)) {
    if (c == '\r' || c == '\n') {
      if (cmd_len > 0) {
        cmd_line[cmd_len] = '\0';
        run_command();
        cmd_len = 0;
      }
    } else if (c != ' ' && cmd_len < sizeof cmd_line - 1u) {
      cmd_line[cmd_len++] = (char)((c >= 'A' && c <= 'Z') ? c + 32 : c);
    }
  }
}

/* RobStride fault bits, manual 4.1.3 (type 2 ID bits 16-21), shifted to
 * bit 0: 0 undervoltage, 1 overcurrent, 2 overtemp, 3 magnetic encoder,
 * 4 HALL encoder, 5 uncalibrated. Prints e.g. "UV+OC", or "ok". */
static const char *fault_str(char *b, uint8_t bits)
{
  static const char *const name[6] = {"UV", "OC", "OT", "MAG", "HALL", "UNCAL"};
  int n = 0;

  b[0] = '\0';
  for (int k = 0; k < 6; k++) {
    if (bits & (1u << k)) {
      n += snprintf(b + n, (size_t)(24 - n), "%s%s", n ? "+" : "", name[k]);
    }
  }
  return n ? b : "ok";
}

static void print_ack(void)
{
  static char m[120];
  char a[16], b[16], d[16], s[16];
  float kp, ki, kd;
  int n;

  Balance_GetGains(&kp, &ki, &kd);
  n = snprintf(m, sizeof m, "%s kp=%s ki=%s kd=%s sp=%s deg\r\n",
               ack_ok ? "OK" : "ERR use p= i= d= (>=0) or s= (+/-30).",
               f2(a, kp), f2(b, ki), f2(d, kd), f2(s, setpoint_rad * BAL_RAD2DEG));
  ack_pending = false;
  cdc_send(m, n);
}

static void service_imu(void)
{
  uint32_t now;

  BNO085_Service(&imu);
  now = HAL_GetTick();
  if (imu.new_quat) {
    got_quat = true;
    last_imu_ms = now;
    imu.new_quat = false;
  }
  if (imu.new_gyro) {
    got_gyro = true;
    last_imu_ms = now;
    imu.new_gyro = false;
  }
}

static void compute_tilt(void)
{
  float s;

  tilt_roll = atan2f(2.0f * (imu.qr * imu.qi + imu.qj * imu.qk),
                     1.0f - 2.0f * (imu.qi * imu.qi + imu.qj * imu.qj));
  s = 2.0f * (imu.qr * imu.qj - imu.qk * imu.qi);
  if (s > 1.0f) s = 1.0f;
  if (s < -1.0f) s = -1.0f;
  tilt_pitch = asinf(s);

  if (BAL_TILT_AXIS == BAL_AXIS_ROLL) {
    tilt_sel = BAL_TILT_SIGN * tilt_roll;
    rate_sel = BAL_TILT_SIGN * imu.gx;
  } else {
    tilt_sel = BAL_TILT_SIGN * tilt_pitch;
    rate_sel = BAL_TILT_SIGN * imu.gy;
  }
}

/* Level is whatever pose this returns true in. No check against 0 deg. */
static bool imu_is_still(void)
{
  if (rate_sel > BAL_ARM_RATE || rate_sel < -BAL_ARM_RATE) {
    return false;
  }
  return true;
}

static void enter_fault(const char *why)
{
  if (state == ST_FAULT) {
    return;
  }
  state = ST_FAULT;
  fault_why = why;
  Motor_Brake(MOTOR_A);
  Motor_Brake(MOTOR_B);
  RS_Stop(&hfdcan1, motor_ids[0]);
  RS_Stop(&hfdcan1, motor_ids[1]);
}

static void flush_rx(void)
{
  FDCAN_RxHeaderTypeDef h;
  uint8_t d[8];

  while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0) {
    if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &h, d) != HAL_OK) {
      break;
    }
  }
}

static void absorb_hip(void)
{
  uint8_t rid;
  uint16_t idx;
  float v;

  while (RS_GetParamReply(&hfdcan1, &rid, &idx, &v)) {
    if (idx != RS_PARAM_MECHPOS) {
      continue;
    }
    for (int i = 0; i < N_MOTORS; i++) {
      if (rid == motor_ids[i]) {
        sum_hip[i] += v;
        n_hip[i]++;
      }
    }
  }
}

static void poll_feedback(void)
{
  RS_Feedback f;
  uint32_t now = HAL_GetTick();

  while (RS_GetFeedback(&hfdcan1, &f)) {
    for (int i = 0; i < N_MOTORS; i++) {
      if (f.id == motor_ids[i]) {
        angle_rad[i] = f.pos_rad;
        angle_ok[i] = true;
        hip_faults[i] |= f.faults;
        hip_mode[i] = f.mode;
        last_rx_ms[i] = now;
      }
    }
  }
}

static bool arm_one(uint8_t id)
{
  if (RS_Stop(&hfdcan1, id) != HAL_OK) {
    return false;
  }
  HAL_Delay(2);
  if (RS_SetRunMode(&hfdcan1, id, 0) != HAL_OK) {
    return false;
  }
  HAL_Delay(2);
  if (RS_WriteFloat(&hfdcan1, id, RS_PARAM_LIMIT_TORQUE, HIP_TORQUE_LIMIT_NM) != HAL_OK) {
    return false;
  }
  HAL_Delay(2);
  if (RS_Enable(&hfdcan1, id) != HAL_OK) {
    return false;
  }
  HAL_Delay(2);
  return true;
}

static void begin_hip_sample(void)
{
  sum_hip[0] = sum_hip[1] = 0.0f;
  n_hip[0] = n_hip[1] = 0;
  hip_t0 = HAL_GetTick();
  flush_rx();
  state = ST_HIP;
}

static void command_hips(const float target[2])
{
  for (int i = 0; i < N_MOTORS; i++) {
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0) {
      return;
    }
    RS_Control(&hfdcan1, motor_ids[i], target[i], 0.0f,
               HIP_KP_NM_PER_RAD, HIP_KD_NM_S_PER_RAD, 0.0f);
  }
}

static void start_run(void)
{
  float base0 = rest_rad[0] - HIP_STANCE_DEG * BAL_DEG2RAD;
  float base1 = rest_rad[1] + HIP_STANCE_DEG * BAL_DEG2RAD;
  float hip[2];
  static char m[80];
  int n;
  uint32_t now;

  if (base0 > BAL_POS_MAX || base0 < -BAL_POS_MAX ||
      base1 > BAL_POS_MAX || base1 < -BAL_POS_MAX) {
    enter_fault("hip target out of range");
    return;
  }
  if (!arm_one(motor_ids[0]) || !arm_one(motor_ids[1])) {
    RS_Stop(&hfdcan1, motor_ids[0]);
    RS_Stop(&hfdcan1, motor_ids[1]);
    enter_fault("hip enable failed");
    return;
  }

  Balance_Reset(rest_rad);
  Balance_HipBase(hip);
  flush_rx();
  command_hips(hip);

  enc_prev_a = __HAL_TIM_GET_COUNTER(&htim2);
  enc_prev_b = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  cyc_prev = 0;
  t_next = CYCLE_TICKS;

  now = HAL_GetTick();
  last_rx_ms[0] = last_rx_ms[1] = now;
  last_imu_ms = now;
  angle_ok[0] = angle_ok[1] = false;
  wheels_released = false;
  enc_learned = false;
  enc_sign_a = ENC_SIGN_A;
  enc_sign_b = ENC_SIGN_B;
  hip_engage_ms = now;
  state = ST_RUN;

  n = snprintf(m, sizeof m,
               "LEVEL %d cdg. hips to %d deg, wheels in %lu ms.\r\n",
               iround(upright_zero * BAL_RAD2DEG * 100.0f),
               (int)HIP_STANCE_DEG,
               (unsigned long)WHEEL_START_DELAY_MS);
  cdc_send(m, n);
}

static void read_wheels(float dt, float wheel_rad_s[2])
{
  uint32_t now_a = __HAL_TIM_GET_COUNTER(&htim2);
  uint16_t now_b = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  int32_t da = (int32_t)(now_a - enc_prev_a);
  int32_t db = (int16_t)(uint16_t)(now_b - enc_prev_b);
  float scale;

  enc_prev_a = now_a;
  enc_prev_b = now_b;
  scale = (6.2831853f / (float)COUNTS_PER_WHEEL_REV) / dt;
  wheel_rad_s[0] = enc_sign_a * (float)da * scale;
  wheel_rad_s[1] = enc_sign_b * (float)db * scale;
}

/* +Motor_SetSpeed must read as +speed. The pulse duties are WHEEL_FWD times
 * a positive effort, which is the same frame the balance loop uses. */
static void learn_encoder_signs(int16_t duty_a, int16_t duty_b)
{
  uint32_t now_a = __HAL_TIM_GET_COUNTER(&htim2);
  uint16_t now_b = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  int32_t da = (int32_t)(now_a - probe_cnt_a);
  int32_t db = (int16_t)(uint16_t)(now_b - probe_cnt_b);
  static char m[96];
  int n;

  if (da > WHEEL_PROBE_MIN_COUNTS || da < -WHEEL_PROBE_MIN_COUNTS) {
    enc_sign_a = ((duty_a > 0) == (da > 0)) ? 1.0f : -1.0f;
  }
  if (db > WHEEL_PROBE_MIN_COUNTS || db < -WHEEL_PROBE_MIN_COUNTS) {
    enc_sign_b = ((duty_b > 0) == (db > 0)) ? 1.0f : -1.0f;
  }
  n = snprintf(m, sizeof m,
               "wheels opposite. enc %d %d counts %ld %ld\r\n",
               (enc_sign_a < 0.0f) ? -1 : 1,
               (enc_sign_b < 0.0f) ? -1 : 1,
               (long)da, (long)db);
  cdc_send(m, n);
}

/* Diagnostics, one line per DIAG_PERIOD_MS. Angles are degrees from the
 * armed level, the same frame as s=. vcmd is the balance PID output and
 * vmeas the filtered wheel speed, both rad/s. duty is motor A, per-mille. */
static void print_run(const BalanceMeas *meas, const BalanceCmd *cmd,
                      int16_t duty_a, int16_t duty_b)
{
  static char m[240];
  char a[16], sp[16], e[16], vc[16], vm[16], h0[16], h1[16];
  char f0[24], f1[24], a0[16], a1[16];
  float hip0 = 0.0f;
  float hip1 = 0.0f;
  int n;

  if (angle_ok[0] && angle_ok[1]) {
    float target[2];
    Balance_HipBase(target);
    hip0 = (angle_rad[0] - target[0]) * BAL_RAD2DEG;
    hip1 = (angle_rad[1] - target[1]) * BAL_RAD2DEG;
  }
  n = snprintf(m, sizeof m,
               "%s t=%lu ang=%s sp=%s err=%s rate=%d vcmd=%s vmeas=%s duty=%d/%d hiperr=%s/%s hf=%s/%s hm=%d/%d hip=%s/%s\r\n",
               !wheels_released ? "HIP" : (BAL_WHEELS_ON ? "RUN" : "DRY"),
               (unsigned long)HAL_GetTick(),
               f2(a, (tilt_sel - upright_zero) * BAL_RAD2DEG),
               f2(sp, setpoint_rad * BAL_RAD2DEG),
               f2(e, meas->tilt_err_rad * BAL_RAD2DEG),
               iround(meas->tilt_rate * BAL_RAD2DEG),
               f2(vc, cmd ? cmd->v_cmd : 0.0f),
               f2(vm, cmd ? cmd->v_meas : 0.0f),
               (int)duty_a, (int)duty_b,
               f2(h0, hip0), f2(h1, hip1),
               fault_str(f0, hip_faults[0]), fault_str(f1, hip_faults[1]),
               (int)hip_mode[0], (int)hip_mode[1],
               f2(a0, angle_rad[0] * BAL_RAD2DEG), f2(a1, angle_rad[1] * BAL_RAD2DEG));
  if (n >= (int)sizeof m) {
    n = (int)sizeof m - 1;
  }
  cdc_send(m, n);
}

#if WHEEL_TUNE
/* One CSV line for the wheel step test, plottable with SerialPlot. */
static void print_tune(const BalanceCmd *cmd)
{
  static char m[96];
  char a[16], h0[16], h1[16];
  int n = snprintf(m, sizeof m, "%lu,%d,%d,%d,%s,%s,%s\r\n",
                   (unsigned long)HAL_GetTick(),
                   iround(cmd->v_cmd * 100.0f),
                   iround(cmd->v_meas * 100.0f),
                   iround(cmd->effort),
                   f2(a, (tilt_sel - upright_zero) * BAL_RAD2DEG),
                   f2(h0, angle_rad[0] * BAL_RAD2DEG),
                   f2(h1, angle_rad[1] * BAL_RAD2DEG));
  cdc_send(m, n);
}
#endif

static void run_once(void)
{
  uint32_t now_cyc;
  float dt;
  BalanceMeas meas;
  BalanceCmd cmd;
  int16_t duty_a;
  int16_t duty_b;
  uint32_t now;

  while ((int32_t)(DWT->CYCCNT - t_next) < 0) {
    service_imu();
  }
  if ((int32_t)(DWT->CYCCNT - t_next) > (int32_t)(2u * CYCLE_TICKS)) {
    t_next = DWT->CYCCNT;
  }
  t_next += CYCLE_TICKS;

  now_cyc = DWT->CYCCNT;
  dt = (float)(now_cyc - cyc_prev) / 170000000.0f;
  cyc_prev = now_cyc;
  if (dt < 0.001f) dt = 0.001f;
  if (dt > 0.05f) dt = 0.05f;

  service_imu();
  compute_tilt();

  service_serial();
  meas.tilt_err_rad = tilt_sel - upright_zero - setpoint_rad;
  meas.tilt_rate = rate_sel;
  read_wheels(dt, meas.wheel_rad_s);

  poll_feedback();
  now = HAL_GetTick();
  if ((now - last_imu_ms) > BAL_IMU_TIMEOUT_MS) {
    enter_fault("IMU data stopped");
    return;
  }
  if ((now - last_rx_ms[0]) > HIP_REPLY_TIMEOUT_MS ||
      (now - last_rx_ms[1]) > HIP_REPLY_TIMEOUT_MS) {
    enter_fault("hip feedback stopped");
    return;
  }

  /* Hips are already enabled. Wheels stay coasting until
   * WHEEL_START_DELAY_MS after that enable. */
  if (!wheels_released) {
    float hip[2];
    Balance_HipBase(hip);
    Motor_Coast(MOTOR_A);
    Motor_Coast(MOTOR_B);
    command_hips(hip);
    if ((now - hip_engage_ms) >= WHEEL_START_DELAY_MS) {
      wheels_released = true;
      enc_learned = false;
      probe_t0 = now;
      probe_cnt_a = __HAL_TIM_GET_COUNTER(&htim2);
      probe_cnt_b = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    }
    if ((now - last_print_ms) >= DIAG_PERIOD_MS) {
      last_print_ms = now;
      if (ack_pending) print_ack(); else print_run(&meas, NULL, 0, 0);
    }
    return;
  }

  /* Opposite duties, same magnitude, long enough to see each encoder's
   * direction. Balance starts after this so a backwards count cannot
   * run one wheel away from the other. */
  if (!enc_learned) {
    float hip[2];
    int16_t probe_a = (WHEEL_FWD_A > 0.0f) ? WHEEL_PROBE_DUTY
                                           : (int16_t)(-WHEEL_PROBE_DUTY);
    int16_t probe_b = (WHEEL_FWD_B > 0.0f) ? WHEEL_PROBE_DUTY
                                           : (int16_t)(-WHEEL_PROBE_DUTY);
    Balance_HipBase(hip);
    Motor_SetSpeed(MOTOR_A, probe_a);
    Motor_SetSpeed(MOTOR_B, probe_b);
    command_hips(hip);
    if ((now - probe_t0) >= WHEEL_PROBE_MS) {
      learn_encoder_signs(probe_a, probe_b);
      enc_learned = true;
      Balance_ReleaseWheels();
      enc_prev_a = __HAL_TIM_GET_COUNTER(&htim2);
      enc_prev_b = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    }
    if ((now - last_print_ms) >= DIAG_PERIOD_MS) {
      last_print_ms = now;
      if (ack_pending) print_ack(); else print_run(&meas, NULL, probe_a, probe_b);
    }
    return;
  }

  /* Cutoff is measured from the armed level, not the setpoint, so s= can
   * not move it. */
  if (BAL_WHEELS_ON &&
      ((tilt_sel - upright_zero) > BAL_FALL_RAD ||
       (tilt_sel - upright_zero) < -BAL_FALL_RAD)) {
    enter_fault("leaned past the cutoff");
    return;
  }

  Balance_Step(&meas, dt, &cmd);
  duty_a = iround16(cmd.duty[0]);
  duty_b = iround16(cmd.duty[1]);
  if (BAL_WHEELS_ON) {
    Motor_SetSpeed(MOTOR_A, duty_a);
    Motor_SetSpeed(MOTOR_B, duty_b);
  } else {
    Motor_Coast(MOTOR_A);
    Motor_Coast(MOTOR_B);
  }
  command_hips(cmd.hip_rad);

#if WHEEL_TUNE
  if ((now - last_print_ms) >= WHEEL_TUNE_LOG_MS) {
    last_print_ms = now;
    print_tune(&cmd);
  }
#else
  if ((now - last_print_ms) >= DIAG_PERIOD_MS) {
    last_print_ms = now;
    if (ack_pending) print_ack(); else print_run(&meas, &cmd, duty_a, duty_b);
  }
#endif
}

static void print_idle(void)
{
  static char m[180];
  int n = 0;
  uint32_t held = still_timing ? (HAL_GetTick() - still_since) : 0u;

  if (state == ST_FAULT) {
    char f0[24], f1[24];
    n = snprintf(m, sizeof m, "FAULT %s hf=%s/%s hm=%d/%d\r\n", fault_why,
                 fault_str(f0, hip_faults[0]), fault_str(f1, hip_faults[1]),
                 (int)hip_mode[0], (int)hip_mode[1]);
  } else if (state == ST_WAIT_IMU) {
    n = snprintf(m, sizeof m, "WAIT imu quat %d gyro %d\r\n",
                 got_quat ? 1 : 0, got_gyro ? 1 : 0);
  } else if (state == ST_HIP) {
    n = snprintf(m, sizeof m, "HIPS n %lu %lu pitch %d roll %d cdg\r\n",
                 (unsigned long)n_hip[0], (unsigned long)n_hip[1],
                 iround(tilt_pitch * BAL_RAD2DEG * 100.0f),
                 iround(tilt_roll * BAL_RAD2DEG * 100.0f));
  } else {
    n = snprintf(m, sizeof m,
                 "LEVEL pitch %d roll %d cdg gy %d gx %d dps still %lu\r\n",
                 iround(tilt_pitch * BAL_RAD2DEG * 100.0f),
                 iround(tilt_roll * BAL_RAD2DEG * 100.0f),
                 iround(imu.gy * BAL_RAD2DEG),
                 iround(imu.gx * BAL_RAD2DEG),
                 (unsigned long)held);
  }
  cdc_send(m, n);
}

static void finish_hip_sample(void)
{
  if (n_hip[0] < HIP_SAMPLE_MIN && n_hip[1] < HIP_SAMPLE_MIN) {
    enter_fault("both hips did not answer");
    return;
  }
  if (n_hip[0] < HIP_SAMPLE_MIN) {
    enter_fault("hip 1 did not answer");
    return;
  }
  if (n_hip[1] < HIP_SAMPLE_MIN) {
    enter_fault("hip 2 did not answer");
    return;
  }
  rest_rad[0] = sum_hip[0] / (float)n_hip[0];
  rest_rad[1] = sum_hip[1] / (float)n_hip[1];
  start_run();
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_USB_Device_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_SPI2_Init();
  /* USER CODE BEGIN 2 */
  /* PB5 LOW enables buffer U6 so the transceiver's RXD reaches PB8.
   * PA15 LOW puts the TCAN1042 in Normal mode (HIGH = Standby). */
  HAL_GPIO_WritePin(BOOT_SELECTION_GPIO_Port, BOOT_SELECTION_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(CAN_STB_GPIO_Port, CAN_STB_Pin, GPIO_PIN_RESET);

  Motor_Init();
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

  HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_ACCEPT_IN_RX_FIFO0,
                               FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
    Error_Handler();
  }

  if (!BNO085_Init(5000)) { /* 5000 us = 200 Hz reports */
    enter_fault("BNO085 did not answer after reset");
  } else {
    state = ST_WAIT_IMU;
    wait_imu_t0 = HAL_GetTick();
  }

  {
    static char banner[160];
    int n = snprintf(banner, sizeof banner,
                     "level = still IMU pose. hips +/-%d deg, wheels 5 s later. axis %s sign %d. cmds p= i= d= s=\r\n",
                     (int)HIP_STANCE_DEG,
                     BAL_AXIS_NAME,
                     (BAL_TILT_SIGN < 0.0f) ? -1 : 1);
    cdc_send(banner, n);
  }
  last_print_ms = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (state == ST_RUN) {
      run_once();
      continue;
    }

    service_imu();
    compute_tilt();
    service_serial();

    switch (state) {
    case ST_WAIT_IMU:
      if (got_quat && got_gyro) {
        state = ST_HOLD;
        still_timing = false;
      } else if ((HAL_GetTick() - wait_imu_t0) > IMU_START_TIMEOUT_MS) {
        enter_fault("IMU reports did not start");
      }
      break;

    case ST_HOLD:
      if (imu_is_still()) {
        uint32_t now = HAL_GetTick();
        if (!still_timing) {
          still_timing = true;
          still_since = now;
          sum_tilt = 0.0f;
          n_tilt = 0;
        }
        sum_tilt += tilt_sel;
        n_tilt++;
        if ((now - still_since) >= BAL_ARM_HOLD_MS && n_tilt >= 20u) {
          upright_zero = sum_tilt / (float)n_tilt;
          still_timing = false;
          begin_hip_sample();
        }
      } else {
        still_timing = false;
      }
      break;

    case ST_HIP:
      if (!imu_is_still()) {
        state = ST_HOLD;
        still_timing = false;
        break;
      }
      absorb_hip();
      if ((HAL_GetTick() - hip_t0) >= HIP_SAMPLE_MS) {
        absorb_hip();
        finish_hip_sample();
      } else {
        RS_RequestParam(&hfdcan1, motor_ids[0], RS_PARAM_MECHPOS);
        RS_RequestParam(&hfdcan1, motor_ids[1], RS_PARAM_MECHPOS);
      }
      break;

    case ST_FAULT:
      Motor_Brake(MOTOR_A);
      Motor_Brake(MOTOR_B);
      RS_Stop(&hfdcan1, motor_ids[0]);
      RS_Stop(&hfdcan1, motor_ids[1]);
      break;

    case ST_RUN:
      break;
    }

    /* Arming happens inside the switch. Don't spend another 10 ms before
     * the first wheel command. */
    if (state == ST_RUN) {
      continue;
    }

    if ((HAL_GetTick() - last_print_ms) >= 200u) {
      last_print_ms = HAL_GetTick();
      if (ack_pending) print_ack(); else print_idle();
    }
    HAL_Delay(10);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_CRSInitTypeDef pInit = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable the SYSCFG APB clock
  */
  __HAL_RCC_CRS_CLK_ENABLE();

  /** Configures CRS
  */
  pInit.Prescaler = RCC_CRS_SYNC_DIV1;
  pInit.Source = RCC_CRS_SYNC_SOURCE_USB;
  pInit.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  pInit.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000,1000);
  pInit.ErrorLimitValue = 34;
  pInit.HSI48CalibrationValue = 32;

  HAL_RCCEx_CRSConfig(&pInit);
}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = ENABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 1;
  hfdcan1.Init.NominalSyncJumpWidth = 34;
  hfdcan1.Init.NominalTimeSeg1 = 135;
  hfdcan1.Init.NominalTimeSeg2 = 34;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.StdFiltersNbr = 0;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 33999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, IN1_Pin|IN2_Pin|CAN_STB_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, IN3_Pin|IN4_Pin|BOOT_SELECTION_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, BNO_RST_Pin|BNO_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : IN1_Pin IN2_Pin CAN_STB_Pin */
  GPIO_InitStruct.Pin = IN1_Pin|IN2_Pin|CAN_STB_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : IN3_Pin IN4_Pin BOOT_SELECTION_Pin BNO_RST_Pin BNO_CS_Pin */
  GPIO_InitStruct.Pin = IN3_Pin|IN4_Pin|BOOT_SELECTION_Pin|BNO_RST_Pin|BNO_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : BNO_INT_Pin */
  GPIO_InitStruct.Pin = BNO_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BNO_INT_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
