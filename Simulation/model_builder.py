"""
model_builder.py - Genera el modelo MuJoCo (MJCF) del robot a partir de los
STL de Eleanor y de config.py.

- Lee los STL y calcula volumen, centro de masa e inercia de cada pieza.
- Ubica cada pieza segun sus agujeros (eje de cadera, rodillas, rueda).
- Arma la pierna como mecanismo de 4 barras (lazo cerrado con <connect>).
- Escribe sdp27.xml (robot + escenario) listo para abrir en MuJoCo.
"""
import os
import struct
import numpy as np

import config as config_mod

from environment import SUPERFICIES, ZONAS, N_OBSTACULOS, OBST_MEDIO_ALTO

HERE = os.path.dirname(os.path.abspath(__file__))
MESH_DIR = os.path.join(HERE, "meshes")
PHI0 = np.radians(-35.0)          # pose nominal del femur motor (angulo en el plano x-z)
PHI_MIN, PHI_MAX = np.radians(-55.0), np.radians(-14.0)

# Puntos de referencia de cada STL (mm, coordenadas de la pieza; plano y-z de la
# pieza, espesor en x). Sacados cortando cada STL a la mitad de su espesor.
FEMUR_MOTOR_HIP = np.array([177.93, 193.86])   # centro del patron de 6 tornillos del RobStride
FEMUR_MOTOR_KNEE = np.array([20.00, 19.97])
FEMUR_FREE_HOLES = (np.array([20.00, 39.04]), np.array([206.94, 99.59]))
TIBIA_A = np.array([172.59, 69.87])
TIBIA_B = np.array([200.93, 34.92])
TIBIA_WHEEL = np.array([25.19, 251.69])        # centro del patron del motor de rueda


# ---------------------------------------------------------------- STL utils
def load_stl(path):
    with open(path, "rb") as f:
        b = f.read()
    n = struct.unpack("<I", b[80:84])[0]
    if 84 + n * 50 == len(b):
        d = np.frombuffer(b[84:84 + n * 50],
                          dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
        return d["v"].reshape(-1, 3, 3).astype(float)
    # STL ASCII
    v = [list(map(float, l.split()[1:4])) for l in b.decode(errors="ignore").splitlines()
         if l.strip().startswith("vertex")]
    return np.array(v).reshape(-1, 3, 3)


def mesh_mass_props(tris):
    """Volumen, centroide e inercia (densidad 1) de una malla cerrada."""
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    v6 = np.einsum("ij,ij->i", a, np.cross(b, c))
    vol = v6.sum() / 6.0
    com = ((a + b + c) * v6[:, None]).sum(0) / (24.0 * vol)
    # segundo momento (integral de x x^T) por tetraedros desde el origen
    S = np.zeros((3, 3))
    for i in range(3):
        for j in range(3):
            S[i, j] = (v6 / 120.0 * (
                2 * (a[:, i] * a[:, j] + b[:, i] * b[:, j] + c[:, i] * c[:, j])
                + a[:, i] * b[:, j] + a[:, j] * b[:, i] + a[:, i] * c[:, j]
                + a[:, j] * c[:, i] + b[:, i] * c[:, j] + b[:, j] * c[:, i])).sum()
    S_com = S - vol * np.outer(com, com)
    I = np.trace(S_com) * np.eye(3) - S_com
    return vol, com, I


# ---------------------------------------------------------- leg kinematics
def _circle_intersect(p0, r0, p1, r1):
    d = np.linalg.norm(p1 - p0)
    if d > r0 + r1 or d < abs(r0 - r1):
        return None
    a = (r0 ** 2 - r1 ** 2 + d ** 2) / (2 * d)
    h = np.sqrt(max(r0 ** 2 - a ** 2, 0.0))
    m = p0 + a * (p1 - p0) / d
    n = np.array([-(p1 - p0)[1], (p1 - p0)[0]]) / d
    return m - h * n          # rama donde la rueda queda bajo la cadera


class Leg:
    """Cinematica plana (x, z) del mecanismo de 4 barras, en el marco del chasis."""

    def __init__(self, cfg):
        self.Hm = np.array(cfg["cadera_motor_xz"], float)
        self.Hf = np.array(cfg["cadera_libre_xz"], float)
        self.L1 = cfg["largo_femur_motor"]
        self.L2 = cfg["largo_femur_libre"]
        self.C = cfg["tibia_A_B"]
        self.T = cfg["tibia_A_rueda"]
        self.r = cfg["radio_rueda"]
        self.A0, self.B0, self.W0 = self.points(PHI0)

    def points(self, phi):
        A = self.Hm + self.L1 * np.array([np.cos(phi), np.sin(phi)])
        B = _circle_intersect(A, self.C, self.Hf, self.L2)
        if B is None:
            raise ValueError("pierna fuera de rango")
        W = A + self.T * (A - B) / self.C
        return A, B, W

    @staticmethod
    def _ang(v):
        return np.arctan2(v[1], v[0])

    def joints(self, phi):
        """Angulos de articulacion MuJoCo (cadera, rodilla, cadera libre) para phi."""
        A, B, W = self.points(phi)
        q_hip = PHI0 - phi
        beta_t = -(self._ang(W - A) - self._ang(self.W0 - self.A0))
        q_knee = beta_t - q_hip
        q_ff = -(self._ang(B - self.Hf) - self._ang(self.B0 - self.Hf))
        return q_hip, q_knee, q_ff

    def chassis_height(self, phi):
        """Altura de la cara superior de la placa base sobre el piso."""
        return self.r - self.points(phi)[2][1]

    def phi_for_height(self, h):
        lo, hi = PHI_MIN, PHI_MAX       # altura decrece cuando phi sube
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if self.chassis_height(mid) > h:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi)

    def hip_q_for_height(self, h):
        return PHI0 - self.phi_for_height(h)

    def height_for_hip_q(self, q):
        return self.chassis_height(PHI0 - q)


# ------------------------------------------------------------ math helpers
def mat2quat(R):
    R = np.asarray(R, float)
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = np.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
        elif i == 1:
            s = np.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
        else:
            s = np.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def fit_plane_pose(part_pts, body_pts, reflect):
    """Transformacion rigida 2D (opcionalmente con reflexion) que lleva puntos de la
    pieza (y,z en mm) a puntos del cuerpo (x,z en m): q = R2 @ p + t2."""
    P = np.array(part_pts, float) * 0.001
    Q = np.array(body_pts, float)
    D = np.diag([1.0, -1.0]) if reflect else np.eye(2)
    Pd = P @ D.T
    pc, qc = Pd.mean(0), Q.mean(0)
    H = (Pd - pc).T @ (Q - qc)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1] *= -1
        R = Vt.T @ U.T
    R2 = R @ D
    t2 = qc - R @ pc
    err = np.abs(P @ R2.T + t2 - Q).max()
    return R2, t2, err


def plane_to_3d(R2, t2, y_center, thick_mid_mm):
    """Pieza de pierna: espesor (x de la pieza) -> eje y del cuerpo."""
    for sigma in (1.0, -1.0):
        R3 = np.array([[0, R2[0, 0], R2[0, 1]],
                       [sigma, 0, 0],
                       [0, R2[1, 0], R2[1, 1]]], float)
        if np.linalg.det(R3) > 0:
            break
    pos = np.array([t2[0], y_center - sigma * thick_mid_mm * 0.001, t2[1]])
    return R3, pos


class Part:
    def __init__(self, name, file):
        self.name, self.file = name, file
        tris = load_stl(os.path.join(MESH_DIR, file))
        self.vol, self.com, self.I = mesh_mass_props(tris * 0.001)
        v = tris.reshape(-1, 3)
        self.bbox = (v.min(0), v.max(0))


def composite(items):
    """items: lista de (masa, com_cuerpo, I_com_cuerpo 3x3). Devuelve masa, com, I_com."""
    M = sum(m for m, _, _ in items)
    C = sum(m * np.asarray(c) for m, c, _ in items) / M
    I = np.zeros((3, 3))
    for m, c, Ic in items:
        d = np.asarray(c) - C
        I += Ic + m * (d @ d * np.eye(3) - np.outer(d, d))
    return M, C, I


def box_inertia(m, size):
    a, b, c = size
    return m / 12.0 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])


def cyl_inertia_y(m, r, length):
    """Cilindro con eje en y."""
    ia = 0.5 * m * r * r
    it = m * (3 * r * r + length * length) / 12.0
    return np.diag([it, ia, it])


def fmt(v, n=6):
    return " ".join(f"{x:.{n}f}" for x in np.ravel(v))


def inertial_xml(M, C, I):
    I = 0.5 * (I + I.T)
    return (f'<inertial pos="{fmt(C)}" mass="{M:.5f}" '
            f'fullinertia="{I[0,0]:.4e} {I[1,1]:.4e} {I[2,2]:.4e} {I[0,1]:.4e} {I[0,2]:.4e} {I[1,2]:.4e}"/>')


# ------------------------------------------------------------- the builder
def build(cfg, out_path=None, with_scene=True):
    leg = Leg(cfg)
    r = cfg["radio_rueda"]

    parts = {
        "base": Part("base", "Base_plate.STL"),
        "panel_L": Part("panel_L", "left_side_panel.STL"),
        "panel_R": Part("panel_R", "right_side_panel.STL"),
        "front": Part("front", "front_plate.STL"),
        "back": Part("back", "back_plate.STL"),
        "fm": Part("fm", "Femur_motor_1.0.STL"),
        "ff": Part("ff", "Femur_free_1.0.STL"),
        "tib": Part("tib", "Tibula_1.0.STL"),
        "case": Part("case", "Hip_Motor_Case.STL"),
    }

    # --- placas del chasis: (R que lleva coords de pieza en mm -> cuerpo, desplazamiento en m)
    chassis_place = {
        "base": (np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]]), np.array([-0.122, -0.130, 0.0])),
        "panel_L": (np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]]), np.array([-0.117, 0.130, 0.0])),
        "panel_R": (np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]]), np.array([-0.117, -0.115, 0.0])),
        # la placa frontal (la "cara", con ojos y boca) va del lado opuesto a las piernas
        "front": (np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]]), np.array([-0.117, -0.115, 0.0])),
        "back": (np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]]), np.array([0.109, -0.115, 0.0])),
    }
    # Todo lo anterior esta en el "marco de la pierna" (las piernas se extienden hacia +x).
    # Giramos 180 grados en z para que en el modelo final x = hacia la cara = ADELANTE.
    RZ = np.diag([-1.0, -1.0, 1.0])
    chassis_place = {k: (RZ @ R, RZ @ t) for k, (R, t) in chassis_place.items()}

    # --- masas de las placas: tabla del equipo (la inercia sale de la forma del STL)
    plate_mass = {"base": cfg["masa_placa_base"], "panel_L": cfg["masa_panel_lateral"],
                  "panel_R": cfg["masa_panel_lateral"], "front": cfg["masa_placa_frontal"],
                  "back": cfg["masa_placa_trasera"]}
    chassis_items = []
    for k, (R, t) in chassis_place.items():
        p = parts[k]
        m = plate_mass[k]
        chassis_items.append((m, R @ p.com + t, R @ (p.I * m / p.vol) @ R.T))
    # --- cajas de los motores de cadera (Hip_Motor_Case): el cilindro de 80 mm abraza al
    # RobStride, la pared con el agujero de 50 mm queda al ras de la cara exterior del panel.
    # (coordenadas ya en el marco final: x = adelante)
    case_bore = np.array([16.0, 47.5, 61.1])          # mm: centro del agujero de 80 mm
    case_place = {}
    for side, sgn in (("L", 1.0), ("R", -1.0)):
        R = np.array([[0, 0, sgn], [sgn, 0, 0], [0, 1, 0]], float)
        wall_y = sgn * 0.130                           # cara exterior del panel lateral
        p_ref = np.array([32.0, case_bore[1], case_bore[2]]) * 0.001   # cara exterior de la pared, en el eje
        t = np.array([0.0, wall_y, cfg["cadera_motor_xz"][1]]) - R @ p_ref
        case_place[side] = (R, t)
        pc = parts["case"]
        m = cfg["masa_caja_motor"]
        chassis_items.append((m, R @ pc.com + t, R @ (pc.I * m / pc.vol) @ R.T))
    # --- tornilleria: 70 g en el chasis (cerca de las caderas) y 40 g por pierna
    for sgn in (1.0, -1.0):
        chassis_items.append((cfg["masa_tornilleria"] * 70 / 300, np.array([-0.045, sgn * 0.12, 0.06]), np.eye(3) * 1e-7))
    hz = cfg["cadera_motor_xz"][1]
    ym = cfg["y_motor_cadera"]
    for s in (1, -1):
        chassis_items.append((cfg["masa_motor_cadera"], np.array([0, s * ym, hz]),
                              cyl_inertia_y(cfg["masa_motor_cadera"], 0.039, 0.040)))
    bat_pos = np.array([cfg["bateria_x"], cfg["bateria_y"], cfg["bateria_z"]])
    ele_pos = np.array([cfg["electronica_x"], cfg["electronica_y"], cfg["electronica_z"]])
    if cfg.get("bateria_a_bordo", True):
        chassis_items.append((cfg["masa_bateria"], bat_pos, box_inertia(cfg["masa_bateria"], cfg["bateria_tamano"])))
    chassis_items.append((cfg["masa_electronica"], ele_pos, box_inertia(cfg["masa_electronica"], cfg["electronica_tamano"])))
    chassis_inertial = inertial_xml(*composite(chassis_items))
    bat_geom = (f'<geom name="bateria" type="box" pos="{fmt(bat_pos)}" size="{fmt(np.array(cfg["bateria_tamano"]) / 2)}" '
                f'rgba="0.2 0.35 0.8 1" class="visual_box"/>') if cfg.get("bateria_a_bordo", True) else ""

    # --- piezas de la pierna: tabla del equipo + 40 g de tornilleria por pierna
    tq = cfg["masa_tornilleria"] / 0.150      # reparto de la tornilleria: 70 g chasis, 40 g por pierna
    leg_mass = {"fm": cfg["masa_femur_motor"] + 0.010 * tq, "ff": cfg["masa_femur_libre"] + 0.010 * tq,
                "tib": cfg["masa_tibia"] + 0.020 * tq}
    Hm, Hf, A0, B0, W0 = leg.Hm, leg.Hf, leg.A0, leg.B0, leg.W0

    # femur motor: cuerpo con origen en la cadera motor
    R2, t2, e1 = fit_plane_pose([FEMUR_MOTOR_HIP, FEMUR_MOTOR_KNEE], [[0, 0], A0 - Hm], False)
    fm_pose2 = (R2, t2)
    # femur libre: probamos combinaciones y elegimos la que se curva lejos del femur motor
    best = None
    for holes in (FEMUR_FREE_HOLES, FEMUR_FREE_HOLES[::-1]):
        for refl in (False, True):
            R2, t2, e = fit_plane_pose(list(holes), [[0, 0], B0 - Hf], refl)
            if e > 0.002:
                continue
            c = R2 @ (parts["ff"].com[[1, 2]]) + t2 + Hf          # centro de la pieza en x-z del chasis
            u = (A0 - Hm) / np.linalg.norm(A0 - Hm)
            d = c - Hm
            dist = u[0] * d[1] - u[1] * d[0]                          # lado respecto del femur motor
            if best is None or dist > best[0]:
                best = (dist, R2, t2, e)
    ff_pose2 = best[1:3]
    R2, t2, e3 = fit_plane_pose([TIBIA_A, TIBIA_B, TIBIA_WHEEL], [[0, 0], B0 - A0, W0 - A0], False)
    R2b, t2b, e3b = fit_plane_pose([TIBIA_A, TIBIA_B, TIBIA_WHEEL], [[0, 0], B0 - A0, W0 - A0], True)
    tib_pose2 = (R2, t2) if e3 <= e3b else (R2b, t2b)

    thick = {k: 0.5 * (parts[k].bbox[0][0] + parts[k].bbox[1][0]) for k in ("fm", "ff", "tib")}

    def leg_geom_and_inertia(key, pose2, y_center, extra=()):
        R3, pos = plane_to_3d(pose2[0], pose2[1], y_center, thick[key])
        p = parts[key]
        m = leg_mass[key]
        items = [(m, R3 @ p.com + pos, R3 @ (p.I * m / p.vol) @ R3.T)] + list(extra)
        return R3, pos, composite(items)

    # --- XML
    rgba_print = "0.95 0.42 0.12 1"     # naranja, como el video
    rgba_al = "0.75 0.76 0.78 1"
    rgba_dark = "0.15 0.15 0.17 1"
    fr = 0.05            # la friccion la decide el piso (MuJoCo usa el maximo de las dos)
    W_wheel = cfg["ancho_rueda"]
    dt = cfg["paso_tiempo"]
    h0 = leg.chassis_height(PHI0)

    def leg_xml(side):
        # en el marco de la pierna la izquierda queda en -y; tras el giro de 180 grados queda en +y
        s = -1 if side == "L" else 1
        yff, yfm, yt, yw = (s * cfg["y_femur_libre"], s * cfg["y_femur_motor"],
                            s * cfg["y_tibia"], s * cfg["y_rueda"])
        Rfm, pfm, ifm = leg_geom_and_inertia("fm", fm_pose2, 0.0)
        Rff, pff, iff = leg_geom_and_inertia("ff", ff_pose2, 0.0)
        # motor de rueda (estator) en la tibia, del lado de adentro
        wm_len = 0.060
        wm_y = yt - s * (0.003 + wm_len / 2) - yt      # relativo al cuerpo tibia (y=yt)
        wm_center = np.array([W0[0] - A0[0], wm_y, W0[1] - A0[1]])
        Rtb, ptb, itb = leg_geom_and_inertia(
            "tib", tib_pose2, 0.0,
            extra=[(config_mod.masa_motor_rueda(cfg), wm_center, cyl_inertia_y(config_mod.masa_motor_rueda(cfg), 0.0185, wm_len))])
        wheel_I = cyl_inertia_y(cfg["masa_rueda"], r, W_wheel)
        from hardware import wheel_joint_params
        _wj = wheel_joint_params(cfg)
        wheel_rel = np.array([W0[0] - A0[0], yw - yt, W0[1] - A0[1]])
        cap_fm = f'0 0 0 {A0[0]-Hm[0]:.4f} 0 {A0[1]-Hm[1]:.4f}'
        cap_tb = f'{B0[0]-A0[0]:.4f} 0 {B0[1]-A0[1]:.4f} {W0[0]-A0[0]:.4f} 0 {W0[1]-A0[1]:.4f}'
        return f'''
      <body name="femur_motor_{side}" pos="{-Hm[0]:.4f} {-yfm:.4f} {Hm[1]:.4f}" quat="0 0 0 1">
        <joint name="hip_{side}" type="hinge" axis="0 1 0" range="-0.37 0.35" limited="true" damping="0.02" armature="{cfg['rs01_inercia_reflejada']}" frictionloss="{cfg['rs01_friccion']}"/>
        {inertial_xml(*ifm)}
        <geom type="mesh" mesh="femur_motor" pos="{fmt(pfm)}" quat="{fmt(mat2quat(Rfm))}" class="visual_print"/>
        <geom type="capsule" fromto="{cap_fm}" size="0.012" class="collision"/>
        <body name="tibia_{side}" pos="{A0[0]-Hm[0]:.4f} {yt-yfm:.4f} {A0[1]-Hm[1]:.4f}">
          <joint name="knee_{side}" type="hinge" axis="0 1 0" damping="0.01"/>
          {inertial_xml(*itb)}
          <geom type="mesh" mesh="tibia" pos="{fmt(ptb)}" quat="{fmt(mat2quat(Rtb))}" class="visual_print"/>
          <geom type="cylinder" pos="{fmt(wm_center)}" quat="0.7071068 0.7071068 0 0" size="0.0185 {wm_len/2:.4f}" class="visual_dark"/>
          <geom type="capsule" fromto="{cap_tb}" size="0.012" class="collision"/>
          <site name="loop_{side}" pos="{B0[0]-A0[0]:.5f} 0 {B0[1]-A0[1]:.5f}" size="0.004" rgba="0 0.6 1 1"/>
          <body name="wheel_{side}" pos="{fmt(wheel_rel)}">
            <joint name="wheel_{side}" type="hinge" axis="0 -1 0" damping="0.002" armature="{_wj[1]}" frictionloss="{_wj[0]:.4f}"/>
            <inertial pos="0 0 0" mass="{cfg['masa_rueda']}" diaginertia="{wheel_I[0,0]:.4e} {wheel_I[1,1]:.4e} {wheel_I[2,2]:.4e}"/>
            <geom name="wheel_{side}" type="cylinder" size="{r} {W_wheel/2}" quat="0.7071068 0.7071068 0 0"
                  friction="{fr} 0.001 0.00001" condim="3" contype="2" conaffinity="1" rgba="0.1 0.1 0.1 1" group="3"/>
            <geom type="cylinder" size="{r} {W_wheel/2}" quat="0.7071068 0.7071068 0 0" class="visual_dark"/>
            <geom type="cylinder" size="{0.7*r:.4f} {W_wheel/2+0.0008:.4f}" quat="0.7071068 0.7071068 0 0" class="visual_print"/>
            <geom type="box" size="{0.6*r:.4f} {W_wheel/2+0.0012:.4f} 0.004" class="visual_al"/>
          </body>
        </body>
      </body>
      <body name="femur_free_{side}" pos="{-Hf[0]:.4f} {-yff:.4f} {Hf[1]:.4f}" quat="0 0 0 1">
        <joint name="fhip_{side}" type="hinge" axis="0 1 0" damping="0.01"/>
        {inertial_xml(*iff)}
        <geom type="mesh" mesh="femur_free" pos="{fmt(pff)}" quat="{fmt(mat2quat(Rff))}" class="visual_print"/>
      </body>'''

    plate_geoms = []
    names = {"base": "base_plate", "panel_L": "panel_L", "panel_R": "panel_R", "front": "front_plate", "back": "back_plate"}
    for k, (R, t) in chassis_place.items():
        cls = "visual_al" if k in ("base", "front", "back") else "visual_print"
        plate_geoms.append(f'<geom type="mesh" mesh="{names[k]}" pos="{fmt(t)}" quat="{fmt(mat2quat(R))}" class="{cls}"/>')
    for side, (R, t) in case_place.items():
        plate_geoms.append(f'<geom type="mesh" mesh="hip_case" pos="{fmt(t)}" quat="{fmt(mat2quat(R))}" class="visual_print"/>')
    plate_geoms = "\n      ".join(plate_geoms)
    imu = cfg["imu_xyz"]

    eqs = "\n    ".join(
        f'<connect name="lazo_{s}" body1="tibia_{s}" body2="femur_free_{s}" '
        f'anchor="{B0[0]-A0[0]:.5f} 0 {B0[1]-A0[1]:.5f}" solref="0.004 1"/>' for s in ("L", "R"))
    robot = f'''
    <body name="chassis" pos="0 0 {h0 + 0.001:.4f}">
      <freejoint name="root"/>
      {chassis_inertial}
      {plate_geoms}
      <geom type="cylinder" pos="0 {ym:.4f} {hz}" quat="0.7071068 0.7071068 0 0" size="0.039 0.020" class="visual_dark"/>
      <geom type="cylinder" pos="0 {-ym:.4f} {hz}" quat="0.7071068 0.7071068 0 0" size="0.039 0.020" class="visual_dark"/>
      {bat_geom}
      <geom name="electronica" type="box" pos="{fmt(ele_pos)}" size="{fmt(np.array(cfg['electronica_tamano'])/2)}" rgba="0.1 0.55 0.25 1" class="visual_box"/>
      <geom name="chasis_col" type="box" pos="0 0 0.071" size="0.122 0.130 0.079" class="collision"/>
      <site name="imu" pos="{fmt(imu)}" size="0.008" rgba="1 0 0 1"/>
      <camera name="lado" mode="trackcom" pos="0.25 -1.7 0.35" xyaxes="1 0 0 0 0.15 1"/>
      <camera name="perspectiva" mode="trackcom" pos="1.2 -1.2 0.6" xyaxes="0.707 0.707 0 -0.25 0.25 0.93"/>
      {leg_xml("L")}
      {leg_xml("R")}
    </body>'''

    scene = ""
    if with_scene:
        ramp_ang = np.radians(10.0)
        rl = 0.8
        rise = rl * np.sin(ramp_ang)
        th = 0.05
        x0 = 2.0
        cx_up = x0 + rl * np.cos(ramp_ang) / 2
        x_top0 = x0 + rl * np.cos(ramp_ang)
        cz = rise / 2 - th / 2 * np.cos(ramp_ang)
        x_top1 = x_top0 + 0.6
        cx_dn = x_top1 + rl * np.cos(ramp_ang) / 2
        qa = (np.cos(-ramp_ang / 2), 0, np.sin(-ramp_ang / 2), 0)
        qb = (np.cos(ramp_ang / 2), 0, np.sin(ramp_ang / 2), 0)
        scene = f'''
    <!-- Pista de pruebas a 3 m a la izquierda del inicio: escalon de 2 cm y rampa de 10 grados -->
    <geom name="escalon" type="box" pos="0.95 {3.0 + 0.33} 0.01" size="0.15 0.22 0.01" rgba="0.55 0.55 0.6 1" contype="1" conaffinity="1" friction="0.8 0.001 0.00001"/>
    <!-- Rampa de 10 grados, meseta y bajada -->
    <geom name="rampa_subida" type="box" pos="{cx_up:.4f} 3.0 {cz:.4f}" quat="{fmt(qa)}" size="{rl/2:.4f} 0.6 {th/2}" rgba="0.55 0.55 0.6 1" contype="1" conaffinity="1" friction="0.8 0.001 0.00001"/>
    <geom name="meseta" type="box" pos="{(x_top0+x_top1)/2:.4f} 3.0 {rise/2:.4f}" size="0.31 0.6 {rise/2:.4f}" rgba="0.6 0.6 0.65 1" contype="1" conaffinity="1" friction="0.8 0.001 0.00001"/>
    <geom name="rampa_bajada" type="box" pos="{cx_dn:.4f} 3.0 {cz:.4f}" quat="{fmt(qb)}" size="{rl/2:.4f} 0.6 {th/2}" rgba="0.55 0.55 0.6 1" contype="1" conaffinity="1" friction="0.8 0.001 0.00001"/>'''
        zonas = ["    <!-- Zona de superficies a 3 m a la derecha: alfombra, piso mojado, cable, umbral -->"]
        for name, surf, typ, pos, size, quat in ZONAS:
            mu = SUPERFICIES[surf]["mu"]
            rgba = SUPERFICIES[surf]["rgba"] if name.startswith("zona") else "0.12 0.12 0.12 1"
            q = f' quat="{fmt(quat)}"' if quat else ""
            zonas.append(f'    <geom name="{name}" type="{typ}" pos="{fmt(pos)}" size="{fmt(size)}"{q} rgba="{rgba}" '
                         f'contype="1" conaffinity="1" friction="{mu} 0.001 0.00001"/>')
        zonas.append("    <!-- Obstaculos que mueve el aleatorizador (escondidos bajo el piso) -->")
        for i in range(N_OBSTACULOS):
            zonas.append(f'    <geom name="obst_{i}" type="box" pos="{20 + i} 20 {-0.5}" size="0.02 0.35 {OBST_MEDIO_ALTO}" '
                         f'rgba="0.15 0.15 0.15 1" contype="1" conaffinity="1" friction="0.8 0.001 0.00001"/>')
        scene += "\n" + "\n".join(zonas)

    xml = f'''<mujoco model="sdp27_team27_wheeled_biped">
  <!-- Generado por model_builder.py a partir de los STL del equipo y config.py. No editar a mano. -->
  <compiler angle="radian" meshdir="meshes" autolimits="true"/>
  <option timestep="{dt}" integrator="implicitfast" cone="elliptic" impratio="10"
          density="{cfg['aire_densidad']}" viscosity="{cfg['aire_viscosidad']}" wind="{cfg['viento_medio'][0]} {cfg['viento_medio'][1]} 0"/>
  <visual>
    <global offwidth="1280" offheight="720"/>
    <headlight ambient="0.45 0.45 0.45" diffuse="0.6 0.6 0.6" specular="0.1 0.1 0.1"/>
    <quality shadowsize="4096"/>
  </visual>
  <default>
    <default class="visual_print"><geom contype="0" conaffinity="0" group="1" rgba="{rgba_print}" mass="0"/></default>
    <default class="visual_al"><geom contype="0" conaffinity="0" group="1" rgba="{rgba_al}" mass="0"/></default>
    <default class="visual_dark"><geom contype="0" conaffinity="0" group="1" rgba="{rgba_dark}" mass="0"/></default>
    <default class="visual_box"><geom contype="0" conaffinity="0" group="1" mass="0"/></default>
    <default class="collision"><geom contype="2" conaffinity="1" group="3" rgba="1 0 0 0.3" mass="0" friction="0.6 0.005 0.0001"/></default>
  </default>
  <asset>
    <mesh name="base_plate" file="Base_plate.STL" scale="0.001 0.001 0.001"/>
    <mesh name="panel_L" file="left_side_panel.STL" scale="0.001 0.001 0.001"/>
    <mesh name="panel_R" file="right_side_panel.STL" scale="0.001 0.001 0.001"/>
    <mesh name="front_plate" file="front_plate.STL" scale="0.001 0.001 0.001"/>
    <mesh name="back_plate" file="back_plate.STL" scale="0.001 0.001 0.001"/>
    <mesh name="femur_motor" file="Femur_motor_1.0.STL" scale="0.001 0.001 0.001"/>
    <mesh name="femur_free" file="Femur_free_1.0.STL" scale="0.001 0.001 0.001"/>
    <mesh name="tibia" file="Tibula_1.0.STL" scale="0.001 0.001 0.001"/>
    <mesh name="hip_case" file="Hip_Motor_Case.STL" scale="0.001 0.001 0.001"/>
    <texture name="cuadros" type="2d" builtin="checker" rgb1="0.93 0.93 0.93" rgb2="0.12 0.12 0.14" width="300" height="300"/>
    <material name="piso" texture="cuadros" texrepeat="1 1" texuniform="true" reflectance="0.05"/>
    <texture name="cielo" type="skybox" builtin="gradient" rgb1="1 1 1" rgb2="0.85 0.88 0.92" width="256" height="256"/>
  </asset>
  <worldbody>
    <light pos="0 -1 4" dir="0 0.25 -1" diffuse="0.6 0.6 0.6" castshadow="true"/>
    <geom name="piso" type="plane" size="0 0 0.05" material="piso" contype="1" conaffinity="1" friction="{SUPERFICIES[cfg['superficie']]['mu']} 0.001 0.00001"/>
    {scene}
    {robot}
  </worldbody>
  <equality>
    {eqs}
  </equality>
  <actuator>
    <motor name="hip_L" joint="hip_L" ctrlrange="-17 17"/>
    <motor name="hip_R" joint="hip_R" ctrlrange="-17 17"/>
    <motor name="wheel_L" joint="wheel_L" ctrlrange="-10 10"/>
    <motor name="wheel_R" joint="wheel_R" ctrlrange="-10 10"/>
    <!-- Comandos para los deslizadores del panel "Control" (no aplican fuerza) -->
    <general name="cmd_velocidad" joint="wheel_L" gainprm="0" ctrlrange="-0.44 0.44"/>
    <general name="cmd_giro" joint="wheel_L" gainprm="0" ctrlrange="-2 2"/>
    <general name="cmd_altura" joint="wheel_L" gainprm="0" ctrlrange="0.12 0.37"/>
  </actuator>
  <sensor>
    <framequat name="imu_quat" objtype="site" objname="imu"/>
    <gyro name="imu_gyro" site="imu"/>
    <accelerometer name="imu_acc" site="imu"/>
    <jointpos name="hip_L_pos" joint="hip_L"/>
    <jointpos name="hip_R_pos" joint="hip_R"/>
    <jointvel name="wheel_L_vel" joint="wheel_L"/>
    <jointvel name="wheel_R_vel" joint="wheel_R"/>
  </sensor>
</mujoco>
'''
    out_path = out_path or os.path.join(HERE, "sdp27.xml")
    with open(out_path, "w") as f:
        f.write(xml)
    info = {"leg": leg, "fit_errors_m": (e1, best[3], min(e3, e3b)), "h0": h0}
    return out_path, info


if __name__ == "__main__":
    from config import CONFIG
    p, info = build(dict(CONFIG))
    print("Modelo escrito en", p)
    leg = info["leg"]
    for h in (0.12, 0.2, 0.265, 0.33, 0.37):
        print(f"altura chasis {h:.3f} m -> cadera q = {np.degrees(leg.hip_q_for_height(h)):6.1f} grados")
