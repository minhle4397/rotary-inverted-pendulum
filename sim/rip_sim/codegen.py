"""Generate C headers from the Python parameter set (single source of truth).

Outputs
  firmware/App/config/rip_params_autogen.h   -> used by the firmware
  host/sil/sil_plant_autogen.h               -> plant constants for the SIL test

The output is deterministic (no timestamps) so CI can verify that the
committed headers are up to date:  python sim/01_verify_design.py --check-headers
"""
from __future__ import annotations

from pathlib import Path

from .params import ControllerParams, PlantParams

ROOT = Path(__file__).resolve().parents[2]
FW_HEADER = ROOT / "firmware/App/config/rip_params_autogen.h"
SIL_HEADER = ROOT / "host/sil/sil_plant_autogen.h"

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


def write_headers(pp, cp, K, preset="improved") -> list[Path]:
    out = []
    for path, text in ((FW_HEADER, firmware_header(pp, cp, K, preset)), (SIL_HEADER, sil_header(pp))):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        out.append(path)
    return out


def headers_up_to_date(pp, cp, K, preset="improved") -> bool:
    for path, text in ((FW_HEADER, firmware_header(pp, cp, K, preset)), (SIL_HEADER, sil_header(pp))):
        if not path.exists() or path.read_text() != text:
            return False
    return True
