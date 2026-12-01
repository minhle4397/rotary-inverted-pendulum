"""Single source of truth for model and controller parameters.

The firmware header ``firmware/App/config/rip_params_autogen.h`` is GENERATED
from this file (see ``codegen.py``), so firmware, SIL and Python simulation
always use identical numbers.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace


@dataclass(frozen=True)
class PlantParams:
    """Physical constants of the rotary inverted pendulum (Table 3.15)."""

    Lr: float = 0.216        # arm length, main shaft -> pivot [m]
    Lp: float = 0.337        # pendulum length [m]
    lp: float = 0.156        # pivot -> pendulum centre of mass [m]
    mp: float = 0.1234       # pendulum mass [kg]
    Jp0: float = 4.071e-3    # pendulum inertia about pivot [kg m^2]
    Jr: float = 1.042e-2     # inertia of rotating part about main shaft, without pendulum [kg m^2]
    g: float = 9.81          # gravity [m/s^2]

    # DC motor JGB37-545 12 V 1:19 + belt 20/40  (Section 3.3.1 c)
    Rm: float = 3.16         # armature resistance [ohm]
    kt: float = 0.0181       # torque constant [N m/A]
    ke: float = 0.0181       # back-EMF constant [V s/rad]
    u: float = 38.0          # total gear ratio (gearbox x belt)
    kv: float = 0.1255       # torque per volt on main shaft [N m/V]      (3.46)
    be: float = 0.0862       # back-EMF damping on main shaft [N m s/rad] (3.46)

    # Friction (0 in the design, identified in Chapter 4)
    Br: float = 0.0          # viscous friction main shaft [N m s/rad]
    Bp: float = 0.0          # viscous friction pivot [N m s/rad]
    Tc_r: float = 0.0        # Coulomb friction main shaft [N m]   (robustness study only)
    Tc_p: float = 0.0        # Coulomb friction pivot [N m]        (robustness study only)

    @property
    def Jeq(self) -> float:
        """Jr + mp*Lr^2: arm inertia including pendulum mass at the pivot."""
        return self.Jr + self.mp * self.Lr ** 2

    @property
    def mgl(self) -> float:
        """mp*g*lp: gravity torque coefficient [N m]."""
        return self.mp * self.g * self.lp

    @property
    def omega0(self) -> float:
        """Natural frequency of the hanging pendulum [rad/s]."""
        return math.sqrt(self.mgl / self.Jp0)

    def scaled(self, **factors: float) -> "PlantParams":
        """Return a copy with selected parameters multiplied by a factor.

        Example: ``p.scaled(kv=0.8, Jp0=1.1)``.
        """
        return replace(self, **{k: getattr(self, k) * v for k, v in factors.items()})


@dataclass(frozen=True)
class ControllerParams:
    """Controller parameters (Table 3.16)."""

    Ts: float = 1e-3                      # control period [s]
    fc: float = 50.0                      # velocity filter cut-off [Hz]          (3.53)
    cpr: int = 8192                       # encoder counts/rev (2048 P/R x4)

    # Energy swing-up (3.54)-(3.58)
    # Defaults below = 'original' preset; the final design overrides 5 of them (see CTRL_IMPROVED)
    Er: float = 0.0                       # reference energy [J]
    kE: float = 1500.0                    # energy gain [rad/s^2/J]
    amax: float = 20.0                    # max arm acceleration [rad/s^2]
    ktheta: float = 10.0                  # arm centring P gain [1/s^2]
    komega: float = 2.0                   # arm centring D gain [1/s]
    theta_lim: float = math.radians(35)   # braking look-ahead limit [rad]
    pfl: bool = False                     # False: eq. (3.58) as in the thesis; True: partial feedback linearisation

    # LQR (3.59)-(3.61)
    Q: tuple = (10.0, 10.0, 1.0, 1.0)     # diag(Q)
    R: float = 1.0

    # Mode switching (3.3.2 c)
    alpha_catch: float = math.radians(20)    # swing-up -> LQR when |alpha| < this
    alpha_release: float = math.radians(30)  # LQR -> swing-up when |alpha| > this

    # Output shaping (3.62)
    vmax: float = 12.0                    # saturation [V]
    vdz: float = 0.0                      # dead-zone compensation [V] (measured in Ch.4)
    eps: float = 0.05                     # dead-zone threshold [V]

    # Safety (Section 3.2 / 3.3.2 c)  -- constants, NOT tunable at run time
    theta_trip: float = math.radians(45)  # hard arm limit -> motor off [rad]


@dataclass
class Scenario:
    """Options for one simulation run."""

    t_end: float = 10.0
    dt_plant: float = 2e-4                # RK4 step (thesis: 0.2 ms)
    x0: tuple = (0.0, math.pi, 0.0, 0.0)  # [theta, alpha, dtheta, dalpha]
    t_start_ctrl: float = 0.0             # time at which controller is enabled
    quantize: bool = True                 # encoder quantisation
    delay_samples: int = 0                # extra actuation delay (robustness)
    disturbance: list = field(default_factory=list)  # [(t0, duration, torque on pendulum N m)]


PLANT = PlantParams()

# Preset 'original': first draft of the design (thesis v15, eq. (3.58) without coupling).
# Kept for comparison in the robustness study (sim/03_robustness.py).
CTRL_ORIGINAL = ControllerParams()

# Preset 'improved': FINAL design = thesis Table 3.16 (v18), PFL (3.58)-(3.60)
#   * pfl          : partial feedback linearisation instead of (3.58)
#   * amax 20 -> 14: smaller arm swing during swing-up
#   * theta_lim 35 -> 25 deg: braking starts earlier, 20 deg margin to the 45 deg trip
#   * ktheta/komega 10/2 -> 60/15: stiffer arm centring when energy is close to Er
CTRL_IMPROVED = replace(CTRL_ORIGINAL, pfl=True, amax=14.0, theta_lim=math.radians(25),
                        ktheta=60.0, komega=15.0)

PRESETS = {"original": CTRL_ORIGINAL, "improved": CTRL_IMPROVED}
DEFAULT_PRESET = "improved"
CTRL = CTRL_IMPROVED
