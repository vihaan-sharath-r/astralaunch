import numpy as np
import pandas as pd
from scipy.integrate import solve_ivp

# Standard physical & Earth constants (SI units)
G0 = 9.80665              # Standard gravity (m/s^2)
MU_EARTH = 3.986004418e14 # Earth standard gravitational parameter (m^3/s^2)
R_EARTH = 6.371e6         # Mean Earth radius (m)

# Simple exponential atmosphere model (illustrative up to ~120 km)
RHO_0 = 1.225             # Sea-level atmospheric density (kg/m^3)
SCALE_HEIGHT = 8500.0     # Atmospheric scale height (m)
MAX_ATMO_ALT = 120_000.0  # Cutoff altitude for exponential model (m)


def validate_inputs(payload: dict, fairing: dict, mission: dict, vehicle: dict) -> None:
    """Validate positive physical quantities before running calculations."""
    for k in ["length_m", "width_m", "height_m", "mass_kg"]:
        if payload[k] <= 0:
            raise ValueError(f"Payload '{k}' must be positive.")
    for k in ["max_diameter_m", "usable_height_m"]:
        if fairing[k] <= 0:
            raise ValueError(f"Fairing '{k}' must be positive.")
    if mission["target_altitude_km"] <= 0:
        raise ValueError("Target altitude must be positive.")
    for k in [
        "dry_mass_kg",
        "initial_propellant_kg",
        "thrust_n",
        "isp_s",
        "drag_area_m2",
        "drag_coeff",
    ]:
        if vehicle[k] <= 0:
            raise ValueError(f"Vehicle '{k}' must be positive.")
    if vehicle["sim_duration_s"] <= 0 or vehicle["sim_duration_s"] > 1800:
        raise ValueError("Simulation duration must be between 0 and 1800 seconds.")


def check_payload_fit(payload: dict, fairing: dict) -> dict:
    """Estimate rectangular payload volume and basic fairing envelope checks."""
    L, W, H = payload["length_m"], payload["width_m"], payload["height_m"]
    volume_m3 = L * W * H

    radius_m = fairing["max_diameter_m"] / 2.0
    fairing_vol_m3 = np.pi * (radius_m ** 2) * fairing["usable_height_m"]

    max_cross_diag = np.hypot(L, W)
    fits_upright = (
        max_cross_diag <= fairing["max_diameter_m"]
        and H <= fairing["usable_height_m"]
    )
    fits_volume_only = volume_m3 <= fairing_vol_m3

    return {
        "payload_volume_m3": float(volume_m3),
        "fairing_volume_m3": float(fairing_vol_m3),
        "max_horizontal_diag_m": float(max_cross_diag),
        "fits_upright_check": bool(fits_upright),
        "fits_volume_only": bool(fits_volume_only),
    }


def gravity_at_altitude(altitude_m: float) -> float:
    """Newtonian gravity g(r) = mu / r^2 where r = R_E + h."""
    h = max(0.0, float(altitude_m))
    r = R_EARTH + h
    return float(MU_EARTH / (r ** 2))


def circular_orbital_velocity(altitude_m: float) -> float:
    """Ideal circular orbital speed v_orb = sqrt(mu / (R_E + h))."""
    h = max(0.0, float(altitude_m))
    r = R_EARTH + h
    return float(np.sqrt(MU_EARTH / r))


def rocket_equation_dv(m0: float, mf: float, isp: float) -> float:
    """Ideal Tsiolkovsky delta-v: dv = Isp * g0 * ln(m0 / mf)."""
    if mf <= 0 or m0 < mf:
        raise ValueError("Require m0 >= mf > 0 for the rocket equation.")
    return float(isp * G0 * np.log(m0 / mf))


def required_propellant_for_dv(delta_v_mps: float, m_dry_plus_payload: float, isp: float) -> float:
    """Estimate ideal propellant mass needed for a given delta-v."""
    mass_ratio = np.exp(delta_v_mps / (isp * G0))
    m0_req = m_dry_plus_payload * mass_ratio
    return float(m0_req - m_dry_plus_payload)


def atmospheric_density(altitude_m: float) -> float:
    """Illustrative exponential atmosphere density model."""
    if altitude_m < 0.0:
        return RHO_0
    if altitude_m > MAX_ATMO_ALT:
        return 0.0
    return float(RHO_0 * np.exp(-altitude_m / SCALE_HEIGHT))


def propellant_mass_flow_rate(vehicle: dict) -> float:
    """Propellant mass flow rate m_dot = F / (Isp * g0)."""
    return float(vehicle["thrust_n"] / (vehicle["isp_s"] * G0))


def pitch_angle_from_vertical_rad(t: float, vehicle: dict) -> float:
    """Smoothly pitches thrust angle from vertical (0 rad) toward max_pitch_deg."""
    t0 = vehicle["pitch_over_start_s"]
    t1 = max(t0 + 1e-6, vehicle["pitch_over_end_s"])
    max_rad = np.radians(vehicle["max_pitch_deg"])

    if t <= t0:
        return 0.0
    if t >= t1:
        return float(max_rad)
    frac = (t - t0) / (t1 - t0)
    smooth_frac = 0.5 * (1.0 - np.cos(np.pi * frac))
    return float(max_rad * smooth_frac)


def compute_instantaneous_forces_and_accels(
    t: float,
    state: np.ndarray,
    payload_mass_kg: float,
    vehicle: dict,
    m_dot: float,
) -> dict:
    """Compute forces, accelerations, and mass rates at state y = [x, y, vx, vy, mp]."""
    x, y, vx, vy, mp = state
    alt = max(0.0, y)
    mp_clamped = max(0.0, mp)
    mass = vehicle["dry_mass_kg"] + payload_mass_kg + mp_clamped

    g = gravity_at_altitude(alt)
    fg_y = -mass * g

    has_propellant = (mp > 0.0) and (y >= 0.0)
    thrust_mag = vehicle["thrust_n"] if has_propellant else 0.0
    theta = pitch_angle_from_vertical_rad(t, vehicle)
    ft_x = thrust_mag * np.sin(theta)
    ft_y = thrust_mag * np.cos(theta)

    speed = float(np.hypot(vx, vy))
    rho = atmospheric_density(alt)
    drag_mag = 0.5 * rho * (speed ** 2) * vehicle["drag_coeff"] * vehicle["drag_area_m2"]
    if speed > 1e-6:
        fd_x = -drag_mag * (vx / speed)
        fd_y = -drag_mag * (vy / speed)
    else:
        fd_x, fd_y = 0.0, 0.0

    fx_net = ft_x + fd_x
    fy_net = ft_y + fg_y + fd_y
    ax = fx_net / mass
    ay = fy_net / mass
    a_mag = float(np.hypot(ax, ay))

    mp_dot = -m_dot if has_propellant else 0.0
    q_pa = 0.5 * rho * (speed ** 2)

    return {
        "x": float(x),
        "y": float(y),
        "vx": float(vx),
        "vy": float(vy),
        "mp": float(mp_clamped),
        "mass": float(mass),
        "g": float(g),
        "thrust_mag": float(thrust_mag),
        "drag_mag": float(drag_mag),
        "ax": float(ax),
        "ay": float(ay),
        "a_mag": float(a_mag),
        "speed": float(speed),
        "q_pa": float(q_pa),
        "mp_dot": float(mp_dot),
    }


def simulate_ascent(
    payload_mass_kg: float,
    vehicle: dict,
    t_eval_step: float = 2.0,
) -> pd.DataFrame:
    """Integrate simplified 2D ascent dynamics using SciPy solve_ivp."""
    m_dot = propellant_mass_flow_rate(vehicle)
    y0 = np.array(
        [0.0, 0.0, 0.0, 0.0, vehicle["initial_propellant_kg"]],
        dtype=float,
    )

    def rhs(t, y):
        info = compute_instantaneous_forces_and_accels(
            t, y, payload_mass_kg, vehicle, m_dot
        )
        mp_rate = info["mp_dot"] if y[4] > 0.0 else 0.0
        return [y[2], y[3], info["ax"], info["ay"], mp_rate]

    def hit_ground(t, y):
        return y[1] if t > 2.0 else 1.0

    hit_ground.terminal = True
    hit_ground.direction = -1

    step = max(0.5, float(t_eval_step))
    t_span = (0.0, float(vehicle["sim_duration_s"]))
    t_eval = np.arange(0.0, float(vehicle["sim_duration_s"]) + step * 0.5, step)

    sol = solve_ivp(
        rhs,
        t_span=t_span,
        y0=y0,
        t_eval=t_eval,
        events=hit_ground,
        method="RK45",
        rtol=1e-6,
        atol=1e-8,
    )

    records = []
    for idx, t_val in enumerate(sol.t):
        state_vec = sol.y[:, idx].copy()
        state_vec[4] = max(0.0, state_vec[4])
        diag = compute_instantaneous_forces_and_accels(
            t_val, state_vec, payload_mass_kg, vehicle, m_dot
        )
        records.append(
            {
                "t_s": float(t_val),
                "x_m": diag["x"],
                "y_alt_m": diag["y"],
                "vx_mps": diag["vx"],
                "vy_mps": diag["vy"],
                "speed_mps": diag["speed"],
                "ax_mps2": diag["ax"],
                "ay_mps2": diag["ay"],
                "a_mag_mps2": diag["a_mag"],
                "mass_kg": diag["mass"],
                "mp_kg": diag["mp"],
                "g_mps2": diag["g"],
                "drag_n": diag["drag_mag"],
                "thrust_n": diag["thrust_mag"],
                "q_pa": diag["q_pa"],
            }
        )

    return pd.DataFrame(records)


def run_full_mission(payload: dict, fairing: dict, mission: dict, vehicle: dict) -> dict:
    """Run validation, sizing estimates, and 2D ascent simulation together."""
    validate_inputs(payload, fairing, mission, vehicle)

    fit = check_payload_fit(payload, fairing)
    target_alt_m = mission["target_altitude_km"] * 1000.0
    g_target = gravity_at_altitude(target_alt_m)
    v_orb = circular_orbital_velocity(target_alt_m)
    mission_dv = v_orb + mission["illustrative_loss_margin_mps"]

    m_dry_total = vehicle["dry_mass_kg"] + payload["mass_kg"]
    m_init_total = m_dry_total + vehicle["initial_propellant_kg"]
    max_ideal_dv = rocket_equation_dv(m_init_total, m_dry_total, vehicle["isp_s"])
    est_prop_kg = required_propellant_for_dv(mission_dv, m_dry_total, vehicle["isp_s"])

    df = simulate_ascent(payload["mass_kg"], vehicle, t_eval_step=2.0)
    final_row = df.iloc[-1]
    max_q_row = df.loc[df["q_pa"].idxmax()]

    return {
        "summary": {
            "payloadName": payload["name"],
            "payloadVolumeM3": round(fit["payload_volume_m3"], 3),
            "fairingVolumeM3": round(fit["fairing_volume_m3"], 3),
            "fitsUpright": fit["fits_upright_check"],
            "fitsVolumeOnly": fit["fits_volume_only"],
            "gravityAtTargetMps2": round(g_target, 4),
            "orbitalSpeedMps": round(v_orb, 1),
            "missionDeltaVMps": round(mission_dv, 1),
            "maxVehicleDeltaVMps": round(max_ideal_dv, 1),
            "estPropellantKg": round(est_prop_kg, 1),
            "availablePropellantKg": round(float(vehicle["initial_propellant_kg"]), 1),
            "simDurationS": round(float(final_row["t_s"]), 1),
            "finalAltitudeKm": round(float(final_row["y_alt_m"] / 1000.0), 2),
            "finalDownrangeKm": round(float(final_row["x_m"] / 1000.0), 2),
            "finalSpeedMps": round(float(final_row["speed_mps"]), 1),
            "remainingPropKg": round(float(final_row["mp_kg"]), 1),
            "maxDynamicPressureKpa": round(float(max_q_row["q_pa"] / 1000.0), 2),
        },
        "trajectory": {
            "t_s": df["t_s"].round(1).tolist(),
            "altitude_km": (df["y_alt_m"] / 1000.0).round(2).tolist(),
            "downrange_km": (df["x_m"] / 1000.0).round(2).tolist(),
            "speed_mps": df["speed_mps"].round(1).tolist(),
            "mass_t": (df["mass_kg"] / 1000.0).round(2).tolist(),
            "prop_t": (df["mp_kg"] / 1000.0).round(2).tolist(),
        },
    }
