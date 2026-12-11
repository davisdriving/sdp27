/* balance.h - upright PID for the wheeled biped.
 *
 * The IMU pose recorded while the robot is held still is level. The wheel
 * PID drives the tilt back to that pose.
 *
 * Hips first move HIP_STANCE_DEG from the angle they were sampled at
 * (motor 1 minus, motor 2 plus, same frame as robstride_read). The wheels
 * stay off for WHEEL_START_DELAY_MS after the hips are enabled, then the
 * balance loop starts. The hip angle is not a gate.
 *
 * The wheels are mirrored. One shared speed loop produces a single effort,
 * then WHEEL_FWD applies opposite signs, so the motors always turn opposite
 * ways at the same duty. Two independent loops do not: a mirrored encoder
 * makes that wheel's loop positive feedback, it slams to full duty, and the
 * robot yaws. Flipping one setpoint only reverses the slam.
 *
 * WHEEL_FWD_A and WHEEL_FWD_B stay opposite. Swap both together if the robot
 * rolls straight but away from the lean. ENC_SIGN_* is only the fallback
 * used when the startup pulse sees no encoder counts; a moving wheel's sign
 * is learned so +Motor_SetSpeed reads as +speed.
 *
 * Signs:
 *   BAL_TILT_SIGN   flip if a forward lean makes err negative
 *   WHEEL_FWD_*     opposite signs, one per motor, for a positive tilt command
 *
 * BAL_WHEELS_ON 0 still runs the PID and prints duty, but the wheels stay
 * coasting. Use that for the first flash: hold the robot, tilt it, and read
 * the USB line before the wheels are allowed to turn.
 *
 * WHEEL_DUTY_MAX is PWM per-mille of the 24 V rail. 900 is 90 percent,
 * about 21.6 V average. The motors and the L298N are on 24 V.
 */
#ifndef BALANCE_H
#define BALANCE_H

#include <stdbool.h>
#include <stdint.h>

#define BAL_AXIS_ROLL   0
#define BAL_AXIS_PITCH  1

/* BN0_SPI prints both. Whichever number changes when the robot leans
 * forward is the one to select. Pitch is rotation about the IMU Y axis. */
#define BAL_TILT_AXIS   BAL_AXIS_ROLL
#define BAL_TILT_SIGN   -1.0f

#define BAL_WHEELS_ON   1

#define ENC_SIGN_A      1.0f
#define ENC_SIGN_B      1.0f
#define WHEEL_FWD_A     1.0f
#define WHEEL_FWD_B    -1.0f
#define WHEEL_PROBE_DUTY 350
#define WHEEL_PROBE_MS   180u
#define WHEEL_PROBE_MIN_COUNTS 30

/* Tilt (rad, rad/s) to wheel speed (rad/s). These are the power-up values;
 * p=, i=, d= over USB change them live (see main.c, service_serial).
 * KP/KD are high so a few degrees, or a quick pitch rate, commands a
 * large wheel speed before the body has fallen far. */
#define BAL_KP          120.0f   /* MDR value */
#define BAL_KI          350.0f   /* Must stay above m*g*l / (I_wheels + M*r^2 + m*l*r): about 197
                                  * for prototype 2 in the simulation model (lower CoM, lighter rotor). */
#define BAL_KD          0.4f     /* MDR value */
#define BAL_V_MAX       20.0f

/* Wheel speed error (rad/s) to PWM per-mille. */
#define WHEEL_KP        680.0f
#define WHEEL_KI        1400.0f
#define WHEEL_DUTY_MAX  950.0f
#define SPEED_ALPHA     0.25f
#define WHEEL_RAMP_S    0.15f

/* Velocity and position feedback (added after MDR). The tilt PID alone does
 * not know how fast the robot rolls or how far it went, so any difference
 * between s= and the real balance point makes it speed up forward or backward
 * until it falls. These terms shift the upright target with the ground speed
 * and with the distance rolled since the wheels were released, so the robot
 * stops and comes back. Keep BAL_KP * BAL_VEL_K * WHEEL_RADIUS_M below about 1
 * (here 0.72): above that the speed term fights the wheel PI and the wheels
 * chatter. Set both to 0 to get the MDR behaviour back. */
#define WHEEL_RADIUS_M  0.04f

/* PROTOTYPE 2 PROPOSAL (simulation only, not on any robot yet): RobStride 05
 * wheel motors over CAN instead of the gear motors + L298N. Balance_Step sends
 * the wheel speed (cmd->v_cmd, rad/s) to both RS05 in MIT mode with kp = 0 and
 * kd = WHEEL_RS05_KD, plus a torque feed-forward cmd->effort = WHEEL_RS05_KP x
 * (integral of the commanded speed - wheel angle): together they act like the
 * wheel PI of the gear motors (kd = proportional, kp = integral). The duty is
 * not used. Each RS05 reports its own speed, so both wheels are used. */
#define WHEEL_RS05          1
#define WHEEL_RS05_KD       0.5f   /* N*m per rad/s of wheel speed error */
#define WHEEL_RS05_KP       1.5f   /* N*m per rad of wheel angle error */
#define WHEEL_RS05_POS_MAX  0.5f   /* rad, clamp of that angle error (anti-windup) */
#define BAL_VEL_K       0.15f    /* rad of tilt per m/s */
#define BAL_POS_K       0.08f    /* rad of tilt per m   */

/* Wheel speed PI tuning. WHEEL_TUNE 1 replaces the balance PID output with
 * a stepped speed command: 0, +STEP, 0, -STEP, each held HOLD_S. Hold the
 * robot upright with the wheels off the ground. Instead of the text line,
 * USB prints "t_ms,v_cmd,v_meas,effort" every WHEEL_TUNE_LOG_MS
 * (speeds in rad/s x100, effort in PWM per-mille). Set back to 0 to balance. */
#define WHEEL_TUNE         0
#define WHEEL_TUNE_STEP    3.0f   /* rad/s, about 29 rpm */
#define WHEEL_TUNE_HOLD_S  1.0f
#define WHEEL_TUNE_LOG_MS  20u    /* 50 lines per second */

/* Hip trim stays at 0: the hips hold the 20 deg pose. The wheels correct
 * the body. HIP_SIGN / HIP_KP / HIP_KD are here if a tilt trim is added later. */
#define HIP_SIGN        1.0f
#define HIP_KP          0.0f
#define HIP_KD          0.0f
#define HIP_TRIM_MAX    0.0f
#define HIP_STANCE_DEG  0.0f
#define WHEEL_START_DELAY_MS 5000u

/* RobStride operation-control gains sent with every hip target. */
#define HIP_KP_NM_PER_RAD    80.0f
#define HIP_KD_NM_S_PER_RAD  1.0f
#define HIP_TORQUE_LIMIT_NM  12.0f

#define BAL_PERIOD_US   5000u
#define BAL_ARM_RATE     0.50f   /* rad/s; still enough to record level */
#define BAL_ARM_HOLD_MS  700u
#define BAL_FALL_RAD     0.65f   /* about 37 deg from the armed zero */
#define BAL_IMU_TIMEOUT_MS 300u
#define BAL_POS_MAX      12.566371f

#define BAL_DEG2RAD     0.01745329252f
#define BAL_RAD2DEG     57.29577951f

#if BAL_TILT_AXIS == BAL_AXIS_ROLL
#define BAL_AXIS_NAME "roll"
#else
#define BAL_AXIS_NAME "pitch"
#endif

typedef struct {
  float tilt_err_rad;    /* selected axis minus the upright zero */
  float tilt_rate;       /* rad/s, same sign as tilt_err_rad */
  float wheel_rad_s[2];  /* after ENC_SIGN, so + matches + Motor_SetSpeed */
} BalanceMeas;

typedef struct {
  float duty[2];         /* PWM per-mille in the pin frame, A then B */
  float hip_rad[2];      /* absolute RobStride radians, motor 1 then 2 */
  float v_cmd;           /* wheel speed command before WHEEL_FWD, rad/s */
  float v_meas;          /* filtered wheel speed the PI saw, same frame */
  float effort;          /* PI output before WHEEL_FWD, PWM per-mille */
} BalanceCmd;

void Balance_Reset(const float rest_rad[2]);
void Balance_ReleaseWheels(void);
void Balance_HipBase(float hip_rad[2]);
void Balance_Step(const BalanceMeas *meas, float dt, BalanceCmd *cmd);
void Balance_SetGains(float kp, float ki, float kd);
void Balance_GetGains(float *kp, float *ki, float *kd);

#endif /* BALANCE_H */
