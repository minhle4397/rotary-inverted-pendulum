"""Generate C headers (and the Gazebo model) from the Python parameter set (single source of truth).

Outputs
  firmware/App/config/rip_params_autogen.h   -> used by the firmware
  host/sil/sil_plant_autogen.h               -> plant constants for the SIL test and the Gazebo plugin
  gazebo/models/rotary_pendulum/model.sdf    -> 3D plant for Gazebo (links, joints, inertias)

The output is deterministic (no timestamps) so CI can verify that the
committed files are up to date:  python sim/01_verify_design.py --check-headers
"""
from __future__ import annotations

import json
from pathlib import Path

from .params import ControllerParams, PlantParams

ROOT = Path(__file__).resolve().parents[2]
FW_HEADER = ROOT / "firmware/App/config/rip_params_autogen.h"
SIL_HEADER = ROOT / "host/sil/sil_plant_autogen.h"
GZ_MODEL = ROOT / "gazebo/models/rotary_pendulum/model.sdf"
GZ_MESHES = ROOT / "gazebo/models/rotary_pendulum/meshes/meshes.json"  # from gazebo/step_to_gazebo.py

_BANNER = """/*
 * AUTO-GENERATED FILE - DO NOT EDIT BY HAND.
 * Source : sim/rip_sim/params.py   (thesis Table 3.15 / Table 3.16)
 * Tool   : python3 sim/01_verify_design.py --write-headers [--preset improved|original]
 */
"""


def _f(v: float) -> str:
    return f"({v:.9e}f)"


def _d(v: float) -> str:
    return f"({v:.12e})"


def firmware_header(pp: PlantParams, cp: ControllerParams, K, preset: str = "improved") -> str:
    k = [float(x) for x in K]
    lines = [_BANNER, "#ifndef RIP_PARAMS_AUTOGEN_H", "#define RIP_PARAMS_AUTOGEN_H", ""]
    lines += ["/* ---- Model constants used by the controller (Table 3.15) ---- */",
              f"#define RIP_P_JP0          {_f(pp.Jp0)}   /* kg m^2                 */",
              f"#define RIP_P_MGL          {_f(pp.mgl)}   /* mp*g*lp  [N m]         */",
              f"#define RIP_P_MLL          {_f(pp.mp * pp.lp * pp.Lr)}   /* mp*lp*Lr [kg m^2]      */",
              f"#define RIP_P_JEQ          {_f(pp.Jeq)}   /* Jr + mp*Lr^2 [kg m^2]  */",
              f"#define RIP_P_KV           {_f(pp.kv)}   /* N m / V                */",
              f"#define RIP_P_BE           {_f(pp.be)}   /* N m s / rad            */",
              "",
              f"/* ---- Controller defaults, preset '{preset}' ---- */",
              f"#define RIP_PRESET_NAME    \"{preset}\"",
              f"#define RIP_C_TS           {_f(cp.Ts)}   /* s     */",
              f"#define RIP_C_FC_HZ        {_f(cp.fc)}   /* Hz    */",
              f"#define RIP_C_ER           {_f(cp.Er)}   /* J     */",
              f"#define RIP_C_KE           {_f(cp.kE)}   /* rad/s^2/J */",
              f"#define RIP_C_AMAX         {_f(cp.amax)}   /* rad/s^2 */",
              f"#define RIP_C_KTHETA       {_f(cp.ktheta)}   /* 1/s^2 */",
              f"#define RIP_C_KOMEGA       {_f(cp.komega)}   /* 1/s   */",
              f"#define RIP_C_THETA_LIM    {_f(cp.theta_lim)}   /* rad   */",
              f"#define RIP_C_PFL          ({1 if cp.pfl else 0})   /* 0: eq. (3.58), 1: partial feedback linearisation */",
              f"#define RIP_C_ALPHA_CATCH  {_f(cp.alpha_catch)}   /* rad   */",
              f"#define RIP_C_ALPHA_REL    {_f(cp.alpha_release)}   /* rad   */",
              f"#define RIP_C_VMAX         {_f(cp.vmax)}   /* V     */",
              f"#define RIP_C_VDZ          {_f(cp.vdz)}   /* V     */",
              f"#define RIP_C_EPS          {_f(cp.eps)}   /* V     */",
              "",
              f"/* LQR gain, Q = diag{tuple(cp.Q)}, R = {cp.R}  ->  V = -K x,  x = [theta alpha dtheta dalpha] */",
              f"#define RIP_C_K0           {_f(k[0])}",
              f"#define RIP_C_K1           {_f(k[1])}",
              f"#define RIP_C_K2           {_f(k[2])}",
              f"#define RIP_C_K3           {_f(k[3])}",
              "",
              "/* ---- Safety (constant, not tunable at run time) ---- */",
              f"#define RIP_S_THETA_TRIP   {_f(cp.theta_trip)}   /* rad (45 deg) */",
              "",
              "/* ---- Sensor ---- */",
              f"#define RIP_ENC_CPR        ({cp.cpr}u)   /* counts per revolution (x4) */",
              "",
              "#endif /* RIP_PARAMS_AUTOGEN_H */",
              ""]
    return "\n".join(lines)


def sil_header(pp: PlantParams) -> str:
    lines = [_BANNER, "#ifndef SIL_PLANT_AUTOGEN_H", "#define SIL_PLANT_AUTOGEN_H", "",
             "/* Nominal plant constants (double precision) for the SIL plant model */"]
    for name in ("Lr", "lp", "mp", "Jp0", "Jr", "g", "Rm", "ke", "u", "kv", "be", "Br", "Bp"):
        lines.append(f"#define SIL_P_{name.upper():<6} {_d(getattr(pp, name))}")
    lines += ["", "#endif /* SIL_PLANT_AUTOGEN_H */", ""]
    return "\n".join(lines)


GZ_ARM_HEIGHT = 0.50  # [m] pivot height without CAD meshes (visual only, room for the hanging pendulum)


def _g(v: float) -> str:
    return f"{v:.9g}"


def gazebo_model(pp: PlantParams) -> str:
    """SDF of the rotary pendulum with the same rigid-body dynamics as model.py.

    Kinematics chosen so that Gazebo reproduces eqs. (3.43)/(3.44) exactly:
      * arm_joint      : axis +z (world), joint position = theta (positive counter-clockwise from above)
      * pendulum_joint : axis +x of the arm (radially outward), joint position = alpha - pi
                         (0 = hanging, the natural rest pose), pivot at radius Lr
    With this orientation the coupling term of the mass matrix is -mp*lp*Lr*cos(alpha), as in model.py.

    Inertias
      * arm      : Izz = Jr about the main shaft, centre of mass on the shaft (its mass then plays no role)
      * pendulum : mass mp, centre of mass lp below the pivot, Ixx = Iyy = Jp0 - mp*lp^2 about the
                   centre of mass. The axial inertia (Izz) must be > 0 for the physics engine; the
                   solid-rod value used here adds ~1e-4 relative error to the arm inertia.
    Viscous friction Br/Bp goes to the joint damping. The motor (kv, be) is applied by the
    firmware plugin (gazebo/src/rip_firmware_system.cc), not here.

    Looks: with gazebo/models/rotary_pendulum/meshes/meshes.json (made from the SolidWorks STEP by
    gazebo/step_to_gazebo.py) the links show the CAD meshes and the pivot height is the CAD one;
    without it, simple shapes. The meshes never change the dynamics.
    """
    meshes = json.loads(GZ_MESHES.read_text()) if GZ_MESHES.exists() else None
    lp, mp, Lr, Lp = pp.lp, pp.mp, pp.Lr, pp.Lp
    j_cm = pp.Jp0 - mp * lp * lp
    if j_cm <= 0.0:
        raise ValueError("Jp0 must exceed mp*lp^2 (pendulum inertia about its centre of mass)")
    rod_r = 0.006
    j_ax = 0.5 * mp * rod_r * rod_r
    z = meshes["pivot_height"] if meshes else GZ_ARM_HEIGHT
    col_h = z - 0.02 - 0.075  # column from the base plate to the motor
    bar_len = Lr + 0.025      # arm bar from 4 cm behind the shaft to 1.5 cm before the pivot
    bar_x = (Lr - 0.055) / 2.0

    def material(r, g, b):
        return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
                f"<specular>0.3 0.3 0.3 1</specular></material>")

    grey, alu, black, blue, red = (material(0.25, 0.25, 0.27), material(0.75, 0.76, 0.78),
                                   material(0.08, 0.08, 0.08), material(0.15, 0.35, 0.75),
                                   material(0.90, 0.30, 0.10))
    looks = (f"  Looks  : CAD meshes from {meshes['source']} (gazebo/step_to_gazebo.py), "
             f"CAD Lr = {meshes['lr_cad'] * 1e3:.2f} mm\n" if meshes else "  Looks  : simple shapes\n")
    banner = ("<!--\n  AUTO-GENERATED FILE - DO NOT EDIT BY HAND.\n"
              "  Source : sim/rip_sim/params.py   (thesis Table 3.15)\n" + looks +
              "  Tool   : python3 sim/01_verify_design.py, option write-headers\n"
              "  (no double hyphen allowed inside an XML comment)\n-->")
    if meshes:
        def mesh(body):
            return (f'      <visual name="cad">\n        <geometry><mesh><uri>model://rotary_pendulum/meshes/'
                    f'{body}.glb</uri></mesh></geometry>\n      </visual>')
        base_visuals, arm_visuals, pend_visuals = mesh("base"), mesh("arm"), mesh("pendulum")
    else:
        base_visuals = f"""      <visual name="plate">
        <pose>0 0 0.01 0 0 0</pose>
        <geometry><box><size>0.30 0.30 0.02</size></box></geometry>
        {grey}
      </visual>
      <visual name="column">
        <pose>0 0 {_g(0.02 + col_h / 2)} 0 0 0</pose>
        <geometry><box><size>0.04 0.04 {_g(col_h)}</size></box></geometry>
        {alu}
      </visual>
      <visual name="motor">
        <pose>0 0 {_g(z - 0.045)} 0 0 0</pose>
        <geometry><cylinder><radius>0.0185</radius><length>0.06</length></cylinder></geometry>
        {black}
      </visual>"""
        arm_visuals = f"""      <visual name="hub">
        <geometry><cylinder><radius>0.025</radius><length>0.02</length></cylinder></geometry>
        {alu}
      </visual>
      <visual name="bar">
        <pose>{_g(bar_x)} 0 0 0 0 0</pose>
        <geometry><box><size>{_g(bar_len)} 0.03 0.01</size></box></geometry>
        {blue}
      </visual>
      <visual name="encoder">
        <pose>{_g(Lr - 0.02)} 0 0 0 1.5707963 0</pose>
        <geometry><cylinder><radius>0.019</radius><length>0.03</length></cylinder></geometry>
        {black}
      </visual>"""
        pend_visuals = f"""      <visual name="hub">
        <pose>0 0 0 0 1.5707963 0</pose>
        <geometry><cylinder><radius>0.012</radius><length>0.014</length></cylinder></geometry>
        {alu}
      </visual>
      <visual name="rod">
        <pose>0 0 {_g(-Lp / 2)} 0 0 0</pose>
        <geometry><cylinder><radius>{_g(rod_r)}</radius><length>{_g(Lp)}</length></cylinder></geometry>
        {red}
      </visual>"""
    return f"""<?xml version="1.0"?>
{banner}
<sdf version="1.9">
  <model name="rotary_pendulum">
    <self_collide>false</self_collide>

    <!-- fixed stand: base plate, column, motor -->
    <link name="base">
      <inertial><mass>2.0</mass><inertia><ixx>0.02</ixx><iyy>0.02</iyy><izz>0.02</izz></inertia></inertial>
{base_visuals}
    </link>
    <joint name="fixed_to_world" type="fixed">
      <parent>world</parent>
      <child>base</child>
    </joint>

    <!-- rotating arm, theta -->
    <link name="arm">
      <pose>0 0 {_g(z)} 0 0 0</pose>
      <inertial>
        <mass>0.3</mass>
        <inertia><ixx>{_g(pp.Jr)}</ixx><iyy>{_g(pp.Jr)}</iyy><izz>{_g(pp.Jr)}</izz></inertia>
      </inertial>
{arm_visuals}
    </link>
    <joint name="arm_joint" type="revolute">
      <parent>base</parent>
      <child>arm</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><damping>{_g(pp.Br)}</damping><friction>0</friction></dynamics>
      </axis>
    </joint>

    <!-- pendulum, alpha = joint position + pi -->
    <link name="pendulum">
      <pose relative_to="arm">{_g(Lr)} 0 0 0 0 0</pose>
      <inertial>
        <pose>0 0 {_g(-lp)} 0 0 0</pose>
        <mass>{_g(mp)}</mass>
        <inertia><ixx>{_g(j_cm)}</ixx><iyy>{_g(j_cm)}</iyy><izz>{_g(j_ax)}</izz></inertia>
      </inertial>
{pend_visuals}
    </link>
    <joint name="pendulum_joint" type="revolute">
      <parent>arm</parent>
      <child>pendulum</child>
      <axis>
        <xyz>1 0 0</xyz>
        <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><damping>{_g(pp.Bp)}</damping><friction>0</friction></dynamics>
      </axis>
    </joint>
  </model>
</sdf>
"""


def _outputs(pp, cp, K, preset):
    return ((FW_HEADER, firmware_header(pp, cp, K, preset)), (SIL_HEADER, sil_header(pp)),
            (GZ_MODEL, gazebo_model(pp)))


def write_headers(pp, cp, K, preset="improved") -> list[Path]:
    """Write every generated file (C headers and the Gazebo model)."""
    out = []
    for path, text in _outputs(pp, cp, K, preset):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        out.append(path)
    return out


def headers_up_to_date(pp, cp, K, preset="improved") -> bool:
    """True if every generated file on disk matches what the parameters produce."""
    for path, text in _outputs(pp, cp, K, preset):
        if not path.exists() or path.read_text() != text:
            return False
    return True
