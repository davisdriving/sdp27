/* balance.c - pitch PID for the wheels, PD trim for the hips.
 * See balance.h for the sign conventions and the starting gains. */
#include "balance.h"

static float hip_base[2];
static float pitch_i;
static float wheel_i;
static float speed_f[2];
static float ramp_s;
static bool speed_init;
static float wheel_pos;      /* PROPUESTA: giro acumulado de las ruedas desde que se liberan (rad) */

static float clampf(float x, float lo, float hi)
{
  if (x > hi) return hi;
  if (x < lo) return lo;
  return x;
}

void Balance_Reset(const float rest_rad[2])
{
  hip_base[0] = clampf(rest_rad[0] - HIP_STANCE_DEG * BAL_DEG2RAD,
                       -BAL_POS_MAX, BAL_POS_MAX);
  hip_base[1] = clampf(rest_rad[1] + HIP_STANCE_DEG * BAL_DEG2RAD,
                       -BAL_POS_MAX, BAL_POS_MAX);
  pitch_i = 0.0f;
  wheel_i = 0.0f;
  speed_f[0] = speed_f[1] = 0.0f;
  ramp_s = 0.0f;
  speed_init = false;
  wheel_pos = 0.0f;
}

void Balance_HipBase(float hip_rad[2])
{
  hip_rad[0] = hip_base[0];
  hip_rad[1] = hip_base[1];
}

/* Called when the wheels are allowed to balance, after the direction pulse,
 * so the ramp and integrators do not include that pulse. */
void Balance_ReleaseWheels(void)
{
  pitch_i = 0.0f;
  wheel_i = 0.0f;
  ramp_s = 0.0f;
  speed_init = false;
  wheel_pos = 0.0f;
}

/* Speed PI in the pin frame. Integrator stays put while the output is
 * against the stop, and for the whole startup ramp. */
static float wheel_pi(float *integ, float target, float measured,
                      float dt, bool allow_i)
{
  float err = target - measured;
  float u = WHEEL_KP * err + WHEEL_KI * (*integ);
  float sat = clampf(u, -WHEEL_DUTY_MAX, WHEEL_DUTY_MAX);

  if (allow_i && WHEEL_KI > 0.0f) {
    if ((sat < WHEEL_DUTY_MAX && sat > -WHEEL_DUTY_MAX) || (err * u < 0.0f)) {
      *integ += err * dt;
    }
    *integ = clampf(*integ, -WHEEL_DUTY_MAX / WHEEL_KI, WHEEL_DUTY_MAX / WHEEL_KI);
  }
  return sat;
}

void Balance_Step(const BalanceMeas *meas, float dt, BalanceCmd *cmd)
{
  float err;
  float rate;
  float v;
  float v_sat;
  float trim;
  float ramp;
  bool allow_i;

  if (dt < 0.001f) dt = 0.001f;
  if (dt > 0.05f) dt = 0.05f;

  if (!speed_init) {
    speed_f[0] = meas->wheel_rad_s[0];
    speed_f[1] = meas->wheel_rad_s[1];
    speed_init = true;
  } else {
    speed_f[0] += SPEED_ALPHA * (meas->wheel_rad_s[0] - speed_f[0]);
    speed_f[1] += SPEED_ALPHA * (meas->wheel_rad_s[1] - speed_f[1]);
  }

  ramp_s += dt;
  ramp = ramp_s / WHEEL_RAMP_S;
  if (ramp > 1.0f) ramp = 1.0f;
  allow_i = (ramp >= 1.0f);

  err = meas->tilt_err_rad;
  rate = meas->tilt_rate;

  /* PROPUESTA: velocidad y posicion del robot sobre el piso (m). */
  {
    float fwd_now = 0.5f * (WHEEL_FWD_A * speed_f[0] + WHEEL_FWD_B * speed_f[1]);
    float v_suelo, x_suelo;
    wheel_pos += fwd_now * dt;
    v_suelo = WHEEL_RADIUS_M * (fwd_now + rate);
    x_suelo = WHEEL_RADIUS_M * (wheel_pos + err);
    err += BAL_VEL_K * v_suelo + BAL_POS_K * x_suelo;
  }
  v = BAL_KP * err + BAL_KI * pitch_i + BAL_KD * rate;
  v_sat = clampf(v, -BAL_V_MAX, BAL_V_MAX);
  if (allow_i && BAL_KI > 0.0f) {
    if ((v_sat < BAL_V_MAX && v_sat > -BAL_V_MAX) || (err * v < 0.0f)) {
      pitch_i += err * dt;
    }
    pitch_i = clampf(pitch_i, -BAL_V_MAX / BAL_KI, BAL_V_MAX / BAL_KI);
  }

  /* One effort for both wheels. WHEEL_FWD only changes the motor sign,
   * so the duties stay equal in magnitude and opposite in sign. */
  cmd->v_cmd = v_sat;
  {
    float fwd = 0.5f * (WHEEL_FWD_A * speed_f[0] + WHEEL_FWD_B * speed_f[1]);
    float u = wheel_pi(&wheel_i, v_sat, fwd, dt, allow_i) * ramp;
    cmd->duty[0] = WHEEL_FWD_A * u;
    cmd->duty[1] = WHEEL_FWD_B * u;
  }

  trim = HIP_SIGN * (HIP_KP * err + HIP_KD * rate);
  trim = clampf(trim, -HIP_TRIM_MAX, HIP_TRIM_MAX) * ramp;
  cmd->hip_rad[0] = clampf(hip_base[0] - trim, -BAL_POS_MAX, BAL_POS_MAX);
  cmd->hip_rad[1] = clampf(hip_base[1] + trim, -BAL_POS_MAX, BAL_POS_MAX);
}
