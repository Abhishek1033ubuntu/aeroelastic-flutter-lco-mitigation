import numpy as np
from scipy.optimize import minimize
from scipy.integrate import solve_ivp

# ==============================================================================
# 1. FLIGHT ENVELOPE & WING GEOMETRY (M = 0.82, h = 11,000 m ISA, AR = 16)
# ==============================================================================
M_inf = 0.82
a_inf = 295.07              # m/s (ISA tropopause 11,000 m)
rho_inf = 0.3639            # kg/m^3
V_inf = M_inf * a_inf       # ~241.96 m/s
q_cruise = 0.5 * rho_inf * V_inf**2  # ~10,653 Pa

span_total = 42.0           # m
semi_span = 21.0            # m
y_fuselage = 1.80           # m fuselage half-width (side-of-body root)
L_exp = semi_span - y_fuselage  # 19.20 m exposed semi-span
area_total = 110.25         # m^2 -> AR = 16.0
c_mac = area_total / span_total  # 2.625 m
AR = 16.0
target_CL = 0.517

sigma_w = 3.5
d_alpha_rms = np.arctan(sigma_w / V_inf)


def airfoil_cst(x, w_upper, w_lower, t_scale):
    """Class-Shape Transformation (CST) airfoil generator supporting 1D/2D arrays."""
    class_fn = (x ** 0.5) * ((1.0 - x) ** 1.0)
    b0 = (1.0 - x) ** 3
    b1 = 3.0 * x * ((1.0 - x) ** 2)
    b2 = 3.0 * (x ** 2) * (1.0 - x)
    b3 = x ** 3

    poly_u = w_upper[0] * b0 + w_upper[1] * b1 + w_upper[2] * b2 + w_upper[3] * b3
    poly_l = w_lower[0] * b0 + w_lower[1] * b1 + w_lower[2] * b2 + w_lower[3] * b3

    zu = class_fn * poly_u + 0.5 * t_scale * class_fn
    zl = class_fn * poly_l - 0.5 * t_scale * class_fn
    camber = 0.5 * (zu + zl)
    thickness = zu - zl
    return zu, zl, camber, thickness


def stage1_objective(params):
    wu, wl = params[0:4], params[4:8]
    t_scale, taper, sweep_deg = params[8], params[9], params[10]

    x = np.linspace(0.001, 0.999, 200)
    zu, zl, camber, _ = airfoil_cst(x, wu, wl, t_scale)

    d2_zu = np.gradient(np.gradient(zu, x), x)
    d2_zl = np.gradient(np.gradient(zl, x), x)
    roughness = np.mean(d2_zu ** 2 + d2_zl ** 2)

    camber_centroid = np.trapezoid(x * (camber ** 2), x) / (np.trapezoid(camber ** 2, x) + 1e-9)
    rooftop_penalty = (camber_centroid - 0.54) ** 2

    beta = np.sqrt(1.0 - M_inf ** 2)
    cl_alpha = (2.0 * np.pi / beta) / (1.0 + 2.0 / (np.pi * AR))
    alpha_zl = -2.0 * np.trapezoid(camber / (np.sqrt(x * (1.0 - x)) + 1e-4), x)
    cl_cruise_est = cl_alpha * (np.deg2rad(2.2) - alpha_zl)
    cl_match_penalty = (cl_cruise_est - target_CL) ** 2

    span_factor = 1.0 + 1.8 * (taper - 0.38) ** 2 + 0.004 * (sweep_deg - 23.0) ** 2
    dCL_gust = cl_alpha * d_alpha_rms
    shock_index = (1.0 + 12.0 * (t_scale - 0.11) ** 2) * (1.0 + 2.5 * dCL_gust) * span_factor
    cm_ac = abs(np.trapezoid(camber * (x - 0.25), x))

    return (
        1.0 * shock_index
        + 1.4 * cm_ac * (1.0 + 3.0 * dCL_gust)
        + 0.02 * roughness
        + 6.0 * rooftop_penalty
        + 15.0 * cl_match_penalty
    )


x0 = np.array([0.14, 0.16, 0.19, 0.18, -0.14, -0.08, 0.04, 0.06, 0.115, 0.38, 23.0])
bounds = [
    (0.05, 0.32), (0.05, 0.32), (0.05, 0.35), (0.05, 0.35),
    (-0.28, 0.02), (-0.22, 0.08), (-0.10, 0.18), (-0.05, 0.22),
    (0.112, 0.145),
    (0.28, 0.55),
    (18.0, 30.0)
]
res1 = minimize(stage1_objective, x0, method="L-BFGS-B", bounds=bounds, options={"ftol": 1e-10, "gtol": 1e-7})
tc_opt, taper_opt, sweep_opt = res1.x[8], res1.x[9], res1.x[10]
c_root_cl = (2.0 * area_total) / (span_total * (1.0 + taper_opt))

# Bounded non-uniform Fibonacci-modulated rib stations along exposed wing [1.80 m .. 21.00 m]
raw_pattern = np.array([3, 5, 3, 8, 5, 3, 8, 5, 3, 5, 3, 8, 5, 3, 5, 3, 5, 3, 3, 2, 2], dtype=float)
dy_bays = L_exp * (raw_pattern / np.sum(raw_pattern))
rib_y = np.concatenate([[y_fuselage], y_fuselage + np.cumsum(dy_bays)])

# ==============================================================================
# 2. MEASURE 1 (PASSIVE SUITE) VS. UNMITIGATED BASELINE PARAMETERS
# ==============================================================================
b_semi = c_mac / 2.0
e_ac = 0.18 * b_semi
ALLOW_STRAIN = 0.0045
ALLOW_SHEAR_MPA = 68.0

# Unmitigated baseline
m_u, I_u, S_u = 185.0, 42.0, 11.5
wh_u, wt_u = 2.0 * np.pi * 2.35, 2.0 * np.pi * 5.40
Kh_u, Kt_u = m_u * wh_u**2, I_u * wt_u**2
Ch_u, Ct_u = 2.0 * 0.005 * m_u * wh_u, 2.0 * 0.005 * I_u * wt_u

# Measure 1 Passive Suite: CNT-UHM wash-out layup + bounded ribs + Hf-W LE strip
m_p = 163.1
I_p = 36.5
S_p = 1.40
wh_p, wt_p = 2.0 * np.pi * 2.85, 2.0 * np.pi * 7.80
Kh_p, Kt_p = m_p * wh_p**2, I_p * wt_p**2
Kw_p = 0.24 * np.sqrt(Kh_p * Kt_p) * 0.42
Ch_p, Ct_p = 2.0 * 0.022 * m_p * wh_p, 2.0 * 0.024 * I_p * wt_p

Kh_nl = 2.4e5
Kt_nl = 1.8e6
tau_aero = 0.045


def moist_air_density(P_pa, T_kelvin, rel_humidity):
    T_c = T_kelvin - 273.15
    es_pa = 610.94 * np.exp((17.625 * T_c) / (T_c + 243.04))
    pv_pa = rel_humidity * es_pa
    pd_pa = max(P_pa - pv_pa, 1.0)
    return (pd_pa / (287.058 * T_kelvin)) + (pv_pa / (461.495 * T_kelvin))


def simulate_wing(q_val, V_val, mitigated=True, gust_amp=12.0, turb_scale=1.0, t_end=8.0):
    if mitigated:
        ms, Ith, Sst = m_p, I_p, S_p
        Kh, Kt, Kw = Kh_p, Kt_p, Kw_p
        Ch, Ct = Ch_p, Ct_p
        cla = 6.45 * 0.70
    else:
        ms, Ith, Sst = m_u, I_u, S_u
        Kh, Kt, Kw = Kh_u, Kt_u, 0.0
        Ch, Ct = Ch_u, Ct_u
        cla = 6.45

    M_inv = np.linalg.inv(np.array([[ms, Sst], [Sst, Ith]]))

    def gust_fn(t):
        w_d = gust_amp * 0.5 * (1.0 - np.cos(2.0 * np.pi * (t - 0.5) / 0.8)) if 0.5 <= t <= 1.3 else 0.0
        w_t = turb_scale * (
            1.4 * np.sin(2.0 * np.pi * 2.2 * t)
            + 1.0 * np.sin(2.0 * np.pi * 3.6 * t + 0.8)
            + 0.7 * np.sin(2.0 * np.pi * 5.2 * t + 1.7)
        )
        return (w_d + w_t) / V_val

    def rhs(t, y):
        h, dh, th, dth, x_lag = y
        alpha_qs = th + (dh / V_val) + gust_fn(t)
        dx_lag = (alpha_qs - x_lag) / tau_aero
        alpha_eff = 0.55 * alpha_qs + 0.45 * x_lag

        L_aero = q_val * c_mac * cla * alpha_eff
        M_aero = L_aero * e_ac - 1.15 * q_val * (c_mac ** 2) * (dth * b_semi / V_val)

        F_sh = Kh * h + Kh_nl * (h ** 3) + Ch * dh + Kw * th
        M_st = Kt * th + Kt_nl * (th ** 3) + Ct * dth + Kw * h

        ddh, ddth = M_inv @ np.array([-L_aero - F_sh, M_aero - M_st])
        return [dh, ddh, dth, ddth, dx_lag]

    t_eval = np.linspace(0.0, t_end, 1600)
    sol = solve_ivp(rhs, [0.0, t_end], [0.0, 0.0, 0.015, 0.0, 0.0], t_eval=t_eval, method="RK45")

    ss_idx = t_eval >= 4.5
    ss_th_deg = np.rad2deg(np.max(np.abs(sol.y[2, ss_idx])))
    ss_h_m = np.max(np.abs(sol.y[0, ss_idx]))
    max_th_deg = np.rad2deg(np.max(np.abs(sol.y[2, :])))
    max_h_m = np.max(np.abs(sol.y[0, :]))

    bend_strain = (max_h_m / (L_exp ** 2)) * (0.5 * 0.234) * 18.0
    shear_mpa = ((Kt * np.deg2rad(max_th_deg)) / (2.0 * (1.022 * 0.234) * 0.0028)) / 1e6
    return ss_th_deg, ss_h_m, max_th_deg, bend_strain, shear_mpa


if __name__ == "__main__":
    print(f"Stage 1 CST -> t/c={tc_opt:.3f}, taper={taper_opt:.3f}, sweep={sweep_opt:.1f} deg, c_root_cl={c_root_cl:.3f} m")
    print(f"Ribs -> {len(rib_y)} stations across [{rib_y[0]:.2f} m .. {rib_y[-1]:.2f} m], bay pitch [{np.min(dy_bays):.3f} .. {np.max(dy_bays):.3f}] m")

    q_sweep = np.linspace(5000.0, 22000.0, 18)
    qf_u, qf_m = None, None
    for q_v in q_sweep:
        th_u, _, _, _, _ = simulate_wing(q_v, V_inf, mitigated=False, gust_amp=2.0, turb_scale=0.3, t_end=7.0)
        th_m, _, _, _, _ = simulate_wing(q_v, V_inf, mitigated=True, gust_amp=2.0, turb_scale=0.3, t_end=7.0)
        if qf_u is None and th_u > 1.0:
            qf_u = q_v / 1000.0
        if qf_m is None and th_m > 1.0:
            qf_m = q_v / 1000.0

    exp_pct = ((qf_m - qf_u) / qf_u) * 100.0 if (qf_u and qf_m) else 0.0
    print(f"\nFlutter/LCO Onset (>1.0 deg): Unmitigated = {qf_u:.2f} kPa | Measure-1 = {qf_m:.2f} kPa | Expansion = +{exp_pct:.1f}%")

    rho_moist_3km = moist_air_density(70121.0, 308.65, 0.85)
    q_moist_3km = 0.5 * rho_moist_3km * (215.0 ** 2)
    cases = [
        ("Cold Tropopause Cruise (11 km, 216.7 K, M=0.82)", q_cruise, V_inf, 12.0, 1.0),
        ("Hot & Moist Low-Alt Gust (3 km, 308.7 K, 85% RH)", q_moist_3km, 215.0, 15.0, 1.2),
        ("Extreme High-q Stress Corner (18.0 kPa, 18 m/s gust)", 18000.0, 250.0, 18.0, 1.5),
    ]
    print("\n=== FULL STRESS VERIFICATION (MEASURE 1 PASSIVE SUITE) ===")
    for name, qs, vs, ga, ts in cases:
        ss_th, _, max_th, eps_b, tau_s = simulate_wing(qs, vs, mitigated=True, gust_amp=ga, turb_scale=ts, t_end=9.0)
        print(f"{name:52s} | MaxTh={max_th:5.2f} deg | SSTh={ss_th:4.2f} deg | Strain={eps_b*1e6:4.0f} uE | Shear={tau_s:4.2f} MPa")
