"""
firmware_sil.py - Corre SU firmware en C dentro de la simulacion ("software in the loop").

No hay una traduccion a Python del controlador: se compila el balance.c REAL de
    ../firmware/wheel_hip_imu_fused/Core/Src/balance.c   (+ Inc/balance.h)
y se llama a Balance_Reset / Balance_ReleaseWheels / Balance_Step igual que main.c.
Lo que hace main.c alrededor de esas llamadas esta copiado aqui, en Python, en la clase
MainC (mismos nombres que en main.c):

  compute_tilt()   inclinacion y velocidad de inclinacion del IMU (con BAL_TILT_SIGN)
  armado           upright_zero = promedio de la inclinacion mientras esta quieto
  read_wheels()    cuentas del encoder / dt, en el marco del pin (rueda B espejada)
  run_once()       corte por caida (BAL_FALL_RAD) -> Balance_Step -> Motor_SetSpeed

Armado y setpoint (como en el robot real, desde el MDR):
  - el robot real se arma sostenido NIVELADO (upright_zero = lo que lee el IMU asi) y despues
    balancea en  tilt - upright_zero = setpoint_rad  (main.c arranca con -0.08 rad = -4.58 deg).
    Aqui: armado "nivel" (upright_zero = 0 + error_armado_deg) y el setpoint se lee de main.c.
  - signo_real: en la simulacion + es hacia la cara. Supuesto: en el robot real el firmware
    tiene el signo al reves (s = -4.58 deg = inclinado hacia la cara, que es hacia donde la
    simulacion dice que esta el equilibrio). Si en el robot real se inclina hacia ATRAS al
    balancear, poner signo_real = +1 en config.py.

Diferencias con el robot (todas antes de que corra el balance):
  - no se simulan los 5 s de WHEEL_START_DELAY_MS ni el pulso de prueba de las ruedas:
    la simulacion empieza con las ruedas ya liberadas (Balance_ReleaseWheels);
  - el armado no espera 700 ms quieto;
  - las caderas: la simulacion no sabe cual es el angulo de "reposo" del robot real, asi
    que se le pasa a Balance_Reset un rest_rad tal que hip_base = la postura inicial de
    la simulacion (Balance_Reset le resta/suma HIP_STANCE_DEG).

Los #define se pueden cambiar SIN tocar sus archivos: config.py, "firmware_defines".
Se compila una copia en .firmware_build/ con esos valores; sus archivos no se modifican.

Necesita un compilador de C: en Mac, "xcode-select --install" (una sola vez).
"""
import ctypes
import hashlib
import os
import re
import shutil
import subprocess
import sys

import numpy as np

import config as config_mod
from controllers import Output

HERE = os.path.dirname(os.path.abspath(__file__))
FIRMWARE_DIR = os.path.normpath(os.path.join(HERE, "..", "firmware", "wheel_hip_imu_fused", "Core"))
BUILD_DIR = os.path.join(HERE, ".firmware_build")


class BalanceMeas(ctypes.Structure):
    _fields_ = [("tilt_err_rad", ctypes.c_float),
                ("tilt_rate", ctypes.c_float),
                ("wheel_rad_s", ctypes.c_float * 2)]


class BalanceCmd(ctypes.Structure):
    """Debe coincidir campo por campo con BalanceCmd de balance.h. Si el equipo agrega
    campos al struct, hay que agregarlos aqui (si no, Balance_Step escribe fuera de la memoria)."""
    _fields_ = [("duty", ctypes.c_float * 2),
                ("hip_rad", ctypes.c_float * 2),
                ("v_cmd", ctypes.c_float),
                ("v_meas", ctypes.c_float),      # agregado en balance.h el 7 dic (33543b2)
                ("effort", ctypes.c_float)]


# ======================================================================
def leer_defines(texto):
    return {m.group(1): m.group(2).strip() for m in
            re.finditer(r"^\s*#define\s+(\w+)\s+([^/\n]+?)\s*(?:/\*.*)?$", texto, re.M)}


def compilar(defines=None, firmware_dir=None):
    """Compila balance.c con los #define de balance.h (o los de `defines`) y devuelve
    (libreria, defines_usados)."""
    fdir = firmware_dir or FIRMWARE_DIR
    src_c = os.path.join(fdir, "Src", "balance.c")
    src_h = os.path.join(fdir, "Inc", "balance.h")
    if not (os.path.exists(src_c) and os.path.exists(src_h)):
        sys.exit(f"No encuentro balance.c / balance.h en {fdir}.\n"
                 "firmware_sil.py espera estar en sdp27/Simulation/ junto a sdp27/firmware/.")
    h = open(src_h).read()
    c = open(src_c).read()
    defines = {k: v for k, v in (defines or {}).items() if v is not None}
    orig = leer_defines(h)
    for k, v in defines.items():
        o = orig.get(k, "")
        if isinstance(v, (int, float)) and o and "." not in o and not o.rstrip("uU").endswith(("f", "F")):
            val = f"{int(v)}" + ("u" if o.endswith(("u", "U")) else "")   # entero (#if, contadores)
        elif isinstance(v, (int, float)):
            val = f"{float(v)!r}f"
        else:
            val = str(v)
        h, n = re.subn(rf"^(\s*#define\s+{k}\s+)[^/\n]+?(\s*(?:/\*.*)?)$", rf"\g<1>{val}\g<2>", h, flags=re.M)
        if n == 0:
            sys.exit(f"firmware_defines: {k} no existe en balance.h")
    clave = hashlib.sha1((h + c).encode()).hexdigest()[:12]
    os.makedirs(BUILD_DIR, exist_ok=True)
    lib = os.path.join(BUILD_DIR, f"libbalance_{clave}.so")
    if not os.path.exists(lib):
        bdir = os.path.join(BUILD_DIR, clave)
        os.makedirs(bdir, exist_ok=True)
        open(os.path.join(bdir, "balance.h"), "w").write(h)
        open(os.path.join(bdir, "balance.c"), "w").write(c)
        cc = os.environ.get("CC") or shutil.which("cc") or shutil.which("clang") or shutil.which("gcc")
        if cc is None:
            sys.exit("No hay compilador de C. En Mac: xcode-select --install")
        tmp = f"{lib}.{os.getpid()}.tmp"
        cmd = [cc, "-O2", "-shared", "-fPIC", "-I", bdir, os.path.join(bdir, "balance.c"), "-o", tmp]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            sys.exit("Error compilando balance.c:\n" + r.stderr)
        os.replace(tmp, lib)          # atomico: varios procesos pueden compilar a la vez
    so = ctypes.CDLL(lib)
    so.Balance_Reset.argtypes = [ctypes.POINTER(ctypes.c_float * 2)]
    so.Balance_ReleaseWheels.argtypes = []
    so.Balance_HipBase.argtypes = [ctypes.POINTER(ctypes.c_float * 2)]
    so.Balance_Step.argtypes = [ctypes.POINTER(BalanceMeas), ctypes.c_float, ctypes.POINTER(BalanceCmd)]
    for f in (so.Balance_Reset, so.Balance_ReleaseWheels, so.Balance_HipBase, so.Balance_Step):
        f.restype = None
    if hasattr(so, "Balance_SetGains"):                  # balance.c desde el 7 dic: p= i= d= por USB
        so.Balance_SetGains.argtypes = [ctypes.c_float] * 3
        so.Balance_SetGains.restype = None
    if "v_meas" not in h:
        sys.exit("Este balance.h no tiene v_meas/effort en BalanceCmd: es anterior al 7 dic.\n"
                 "Usa firmware_sil.py de esa version, o actualiza el firmware desde GitHub.")
    return so, leer_defines(h)


def num(d, k):
    return float(d[k].rstrip("fFuU"))


def setpoint_main_c(firmware_dir=None):
    """Valor inicial de setpoint_rad en main.c (lo que usa el robot real si no se manda s=).
    firmware_propuesta no tiene main.c: se usa el del repo."""
    for fdir in (firmware_dir, FIRMWARE_DIR):
        if not fdir:
            continue
        path = os.path.join(fdir, "Src", "main.c")
        if os.path.exists(path):
            m = re.search(r"static\s+float\s+setpoint_rad\s*=\s*([-+0-9.eE]+)f?\s*;", open(path).read())
            if m:
                return float(m.group(1)), path
    return 0.0, None


# ======================================================================
class MainC:
    """Lo que hace main.c alrededor de balance.c, cada 5 ms (BAL_PERIOD_US)."""

    def __init__(self, cfg, leg_table, motor):
        self.cfg, self.motor, self.leg = cfg, motor, leg_table
        fdir = cfg.get("firmware_dir")
        if fdir and not os.path.isabs(fdir):
            fdir = os.path.join(HERE, fdir)
        self.so, self.D = compilar(cfg.get("firmware_defines"), fdir)
        self.name = "firmware C (balance.c)"
        self.fall = num(self.D, "BAL_FALL_RAD")
        self.fwd = (num(self.D, "WHEEL_FWD_A"), num(self.D, "WHEEL_FWD_B"))
        self.stance = num(self.D, "HIP_STANCE_DEG") * np.pi / 180
        self.hip_kp = num(self.D, "HIP_KP_NM_PER_RAD")       # command_hips(): ganancias MIT
        self.hip_kd = num(self.D, "HIP_KD_NM_S_PER_RAD")
        self.hip_tmax = num(self.D, "HIP_TORQUE_LIMIT_NM")
        # Ruedas RobStride 05 (prototipo 2): solo con un firmware que tenga WHEEL_RS05 = 1
        self.rs05 = config_mod.es_rs05(cfg)
        fw_rs05 = "WHEEL_RS05" in self.D and int(num(self.D, "WHEEL_RS05")) == 1
        if self.rs05 and not fw_rs05:
            raise SystemExit("Este balance.c maneja el L298N, no ruedas RobStride 05 "
                             "(usa --perfil v2 o firmware_dir=firmware_v2_propuesta).")
        if fw_rs05 and not self.rs05:
            raise SystemExit("Este balance.c es para ruedas RobStride 05: pon rueda_tipo=rs05 (--perfil v2).")
        self.rs05_kd = num(self.D, "WHEEL_RS05_KD") if fw_rs05 else 0.0
        # setpoint: el de config.py (grados, marco de la simulacion) o el de main.c (s= del robot real)
        if cfg.get("setpoint_deg") is None and cfg.get("armado", "nivel") == "equilibrio":
            self.setpoint_real_deg = None        # armado en el equilibrio: el blanco es esa pose
            self.setpoint_deg = 0.0
            self.setpoint_origen = "armado equilibrio"
        elif cfg.get("setpoint_deg") is None:
            sp_rad, path = setpoint_main_c(fdir)
            self.setpoint_real_deg = float(np.degrees(sp_rad))
            self.setpoint_deg = cfg.get("signo_real", -1.0) * self.setpoint_real_deg
            self.setpoint_origen = "main.c" if path else "sin main.c"
        else:
            self.setpoint_real_deg = None
            self.setpoint_deg = float(cfg["setpoint_deg"])
            self.setpoint_origen = "config.py"
        self.reset()

    def gains_dict(self):
        return {}

    def reset(self, hip_hold=None):
        self.error_armado_extra = 0.0        # lo pone robot.reset() desde el escenario (error_armado_deg)
        self.upright_zero = None
        self.counts_prev = None
        self.fault = False
        self.hip_hold = hip_hold
        self.meas, self.cmd = BalanceMeas(), BalanceCmd()

    # main.c: armado + Balance_Reset + Balance_ReleaseWheels
    def _arranque(self, st):
        c = self.cfg
        # error_armado_deg (config o escenario): cuanto se equivoco quien lo sostuvo, + = hacia la cara
        err0 = np.radians(c.get("error_armado_deg", 0.0) + self.error_armado_extra)
        if c.get("armado", "nivel") == "nivel":
            # alguien lo sostuvo "nivelado" (a ojo). Con armado "nivel" una IMU montada torcida
            # (imu_desalineacion_grados) tambien actua como error de armado.
            self.upright_zero = err0
        else:
            self.upright_zero = st.pitch + err0   # lo sostuvieron en su punto de equilibrio
        self.hip_hold = st.hip_q.copy() if self.hip_hold is None else self.hip_hold
        # marco del RobStride: motor 2 espejado. hip_base = rest -/+ HIP_STANCE_DEG
        fw = np.array([self.hip_hold[0], -self.hip_hold[1]])
        rest = (ctypes.c_float * 2)(fw[0] + self.stance, fw[1] - self.stance)
        self.so.Balance_Reset(ctypes.byref(rest))
        self.so.Balance_ReleaseWheels()
        # main.c: "p= i= d=" por USB. balance.h arranca con BAL_KP/KI/KD (hoy 0); el robot real
        # recibe las ganancias por USB. Aqui se le mandan las de config.py, "pid_usb".
        usb = self.cfg.get("pid_usb")
        if usb is not None and hasattr(self.so, "Balance_SetGains"):
            self.so.Balance_SetGains(*[ctypes.c_float(float(x)) for x in usb])

    def step(self, st, cmd, dt):
        out = Output()
        if self.upright_zero is None:
            self._arranque(st)

        # read_wheels(): cuentas enteras / dt. Rueda B espejada en el robot: con el signo
        # del encoder ya aprendido, +Motor_SetSpeed se lee como +velocidad en cada pin.
        cpr = config_mod.cpr_rueda(self.cfg)
        counts = np.floor(st.wheel_q * cpr / (2 * np.pi))
        if self.counts_prev is None:
            self.counts_prev = counts
        w = (counts - self.counts_prev) * (2 * np.pi / cpr) / dt
        self.counts_prev = counts
        self.meas.wheel_rad_s[0] = self.fwd[0] * w[0]
        self.meas.wheel_rad_s[1] = self.fwd[1] * w[1]

        # compute_tilt(): la simulacion ya entrega la inclinacion con el signo de
        # BAL_TILT_AXIS / BAL_TILT_SIGN aplicado (+ = hacia la cara).
        # main.c: tilt_err = tilt - upright_zero - setpoint_rad ("s=" por USB).
        nivel = st.pitch - self.upright_zero
        self.meas.tilt_err_rad = nivel - np.radians(self.setpoint_deg)
        self.meas.tilt_rate = st.pitch_rate

        # El corte por caida se mide desde el nivel armado, no desde el setpoint (main.c).
        if self.fault or abs(nivel) > self.fall:
            self.fault = True                  # enter_fault("leaned past the cutoff")
            out.info = "FAULT: leaned past the cutoff (Motor_Brake)"
            fw = (ctypes.c_float * 2)()
            self.so.Balance_HipBase(ctypes.byref(fw))
            out.hip_q_des[:] = [fw[0], -fw[1]]
            out.hip_kp[:], out.hip_kd[:], out.hip_tmax = self.hip_kp, self.hip_kd, self.hip_tmax
            return out                         # 0 V en el motor = freno (bornes en corto)

        self.so.Balance_Step(ctypes.byref(self.meas), ctypes.c_float(dt), ctypes.byref(self.cmd))
        out.hip_q_des[:] = [self.cmd.hip_rad[0], -self.cmd.hip_rad[1]]
        out.hip_kp[:], out.hip_kd[:], out.hip_tmax = self.hip_kp, self.hip_kd, self.hip_tmax
        if self.rs05:
            # RS_Control(rueda, pos 0, vel = WHEEL_FWD*v_cmd, kp 0, kd WHEEL_RS05_KD, torque WHEEL_FWD*effort): en el marco
            # de la simulacion las dos ruedas avanzan con el mismo signo.
            out.wheel_mode, out.wheel_kd = "velocity", self.rs05_kd
            out.wheel_vel_des[:] = self.cmd.v_cmd
            out.tau_wheel_des[:] = self.cmd.effort        # N*m: el termino kp (angulo) de balance.c
            out.info = (f"tilt {np.degrees(self.meas.tilt_err_rad):5.1f} deg  v_cmd {self.cmd.v_cmd:5.1f} rad/s"
                        f"  v_meas {self.cmd.v_meas:5.1f}  (RS05)")
            return out
        duty = np.array([round(self.cmd.duty[0]), round(self.cmd.duty[1])], float)   # iround16
        # Motor_SetSpeed(pin) -> sentido de avance de cada rueda en la simulacion
        out.wheel_volts[:] = [self.fwd[0] * duty[0], self.fwd[1] * duty[1]]
        out.wheel_volts *= self.motor.v_rail / 1000.0
        out.info = (f"tilt {np.degrees(self.meas.tilt_err_rad):5.1f} deg  v_cmd {self.cmd.v_cmd:5.1f} rad/s"
                    f"  v_meas {self.cmd.v_meas:5.1f}  duty {duty[0]:5.0f} {duty[1]:5.0f}")
        return out
