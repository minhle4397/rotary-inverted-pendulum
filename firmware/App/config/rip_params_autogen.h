/*
 * AUTO-GENERATED FILE - DO NOT EDIT BY HAND.
 * Source : sim/rip_sim/params.py   (thesis Table 3.15 / Table 3.16)
 * Tool   : python3 sim/01_verify_design.py --write-headers [--preset improved|original]
 */

#ifndef RIP_PARAMS_AUTOGEN_H
#define RIP_PARAMS_AUTOGEN_H

/* ---- Model constants used by the controller (Table 3.15) ---- */
#define RIP_P_JP0          (4.071000000e-03f)   /* kg m^2                 */
#define RIP_P_MGL          (1.888464240e-01f)   /* mp*g*lp  [N m]         */
#define RIP_P_MLL          (4.158086400e-03f)   /* mp*lp*Lr [kg m^2]      */
#define RIP_P_JEQ          (1.617735040e-02f)   /* Jr + mp*Lr^2 [kg m^2]  */
#define RIP_P_KV           (1.255000000e-01f)   /* N m / V                */
#define RIP_P_BE           (8.620000000e-02f)   /* N m s / rad            */

/* ---- Controller defaults, preset 'improved' ---- */
#define RIP_PRESET_NAME    "improved"
#define RIP_C_TS           (1.000000000e-03f)   /* s     */
#define RIP_C_FC_HZ        (5.000000000e+01f)   /* Hz    */
#define RIP_C_ER           (0.000000000e+00f)   /* J     */
#define RIP_C_KE           (1.500000000e+03f)   /* rad/s^2/J */
#define RIP_C_AMAX         (1.400000000e+01f)   /* rad/s^2 */
#define RIP_C_KTHETA       (6.000000000e+01f)   /* 1/s^2 */
#define RIP_C_KOMEGA       (1.500000000e+01f)   /* 1/s   */
#define RIP_C_THETA_LIM    (4.363323130e-01f)   /* rad   */
#define RIP_C_PFL          (1)   /* 0: eq. (3.58), 1: partial feedback linearisation */
#define RIP_C_ALPHA_CATCH  (3.490658504e-01f)   /* rad   */
#define RIP_C_ALPHA_REL    (5.235987756e-01f)   /* rad   */
#define RIP_C_VMAX         (1.200000000e+01f)   /* V     */
#define RIP_C_VDZ          (0.000000000e+00f)   /* V     */
#define RIP_C_EPS          (5.000000000e-02f)   /* V     */

/* LQR gain, Q = diag(10.0, 10.0, 1.0, 1.0), R = 1.0  ->  V = -K x,  x = [theta alpha dtheta dalpha] */
#define RIP_C_K0           (-3.162277660e+00f)
#define RIP_C_K1           (3.742443499e+01f)
#define RIP_C_K2           (-3.109268350e+00f)
#define RIP_C_K3           (5.338284832e+00f)

/* ---- Safety (constant, not tunable at run time) ---- */
#define RIP_S_THETA_TRIP   (7.853981634e-01f)   /* rad (45 deg) */

/* ---- Sensor ---- */
#define RIP_ENC_CPR        (8192u)   /* counts per revolution (x4) */

#endif /* RIP_PARAMS_AUTOGEN_H */
