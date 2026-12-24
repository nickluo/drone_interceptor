#!/usr/bin/env python3
"""LESO guidance core — the 2026-11 pure-Python prototype of src/leso_guidance.h.

STATUS (2026-12-24): a design record, no longer a mirror of the C++ stack. The stack has been
width-free since 2026-12-21: its observer input is scaled by b0 = 1 / R_sf with
R_sf = Vc_own / eta, the expansion comes from a slope fit of the box size, the azimuth
channel's kinematic cos(el) sits inside the a_lat_max clamp, and the axial chain is the
controller's. This file still scales b0 by a width prior (b0 = s / L_nom), filters eta
with a Kalman filter and flies its own axial chain. Its MultiRateLESO3 below already
corrects at the measurement epoch; the "correct:" paragraph of this docstring describes
the form that one replaced. The current design: doc/leso.md (requirement, principles,
scheme) and doc/leso_dev_plan.md (implementation).

What follows is the docstring as the prototype's code left it in 2026-11 (the paragraph on what it
mirrored was added 2026-12-17):

GyroDecoupledLos (camera_pose_history + pixel ray):
    pixel ray (RDF optical frame) x timestamped camera->world quaternion
    (SLERP ring; gimbal motion included in q) -> world LOS angles, ENU z-up:
        lambda_az = atan2(q_y, q_x)          (= los_az_world in the C++ node)
        lambda_el = asin(clamp(q_z))         (positive UP = cache los_el)
    Orthonormal RH LOS basis {e_R, e_az, e_el}, e_az x e_el = e_R:
        e_R  = [cos el cos az, cos el sin az, sin el]
        e_az = [-sin az, cos az, 0]
        e_el = [-sin el cos az, -sin el sin az, cos el]   (z-comp +cos el: up)
    Channel dynamics from spherical kinematics (ENU):
        ddot_lam = -b0 * a_M_perp + d,   b0 ~ 1/R,  d = a_T_perp/R + 2*eta*lam_dot
    Sign check (az=el=0): pursuer accel +e_az (+y) moves r = target - own
    toward -y => lam_az falls => the -b0*a_M term. Verified against
    advanced_hybrid_controller's lateral channel polarity.

MultiRateLESO3: 3rd-order LESO per angle channel at the IMU rate.
    predict: x1' = x2; x2' = x3 - b0*a_M_perp (measured); x3 held.
    correct: CONTINUOUS at the predict rate with the held+extrapolated
    measurement (sampled-output observer; replaces leso.md's one-shot batch
    formula which over-corrects x2/x3 at 30 Hz — dev plan 4.1):
        e = (lam_held + x2*age) - x1
        x1 += b1*e*dt; x2 += b2*e*dt; x3 += b3*e*dt,  b = [3wo, 3wo^2, wo^3]
    Dropout > 1 s: stop correcting off the stale frame, relax d-hat to 0.

EtaFilter: log-scale [xi, eta] steady-state Kalman (CV model); eta = ds/s =
1/t_go; measurement noise from the bbox size noise (sigma_xi = sigma_px/size).

LesoGuidance: three-channel law (yaw-lock with lambda_az_dot feedforward +
LESO-APN normal channels + tangential pursuit with vertical-FOV margin),
bank taper (single-axis-gimbal roll-runaway guard), spherical g-load cap,
accel -> (thrust, body rates) tail mirroring the C++ node (thrust-vector
construction, tilt cap, reference EMA + slew, two-channel rate law,
tilt-compensated throttle).

WHAT IT MIRRORS (2026-12-17): config/harness_params.yaml - the frozen ROS harness profile - and
the C++ law as it stood then. The azimuth channel's zenith guard is cos^2(el) with no
az_zenith_cos2 switch, the elevation command has no along-LOS part (leso.el_along_los), and the
GuidanceConfig defaults are the harness's (a_lat_max 12, turn_radius_cap_factor 0.8, bank taper
20/45). The vehicle's profile (config/relative_imm_ukf_params.yaml) flies other values for these
since 2026-12-17; its switches are covered by the C++ tests (leso_guidance_test,
controller_leso_along_los_test, controller_standing_start_climb_test,
controller_launch_quarantine_test), not by this mirror.

Units SI, angles rad. Timestamps seconds, strictly increasing.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

G0 = 9.80665


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


# ---------------------------------------------------------------------------
# Timestamped camera-pose ring (mirrors camera_pose_history.h: SLERP between
# bracketing samples, newest-hold 50 ms, >0.2 s bracket gap invalid)
# ---------------------------------------------------------------------------
class CameraPoseRing:
    def __init__(self, capacity: int = 200):
        self.t: deque[float] = deque(maxlen=capacity)
        self.q: deque[np.ndarray] = deque(maxlen=capacity)

    def add(self, t: float, q: np.ndarray) -> bool:
        if not math.isfinite(t) or t <= 0 or (self.t and t <= self.t[-1]):
            return False
        qn = np.asarray(q, dtype=float)
        n = float(np.linalg.norm(qn))
        if not np.all(np.isfinite(qn)) or n < 1e-6:
            return False
        self.t.append(t)
        self.q.append(qn / n)
        return True

    @staticmethod
    def _slerp(q0: np.ndarray, q1: np.ndarray, u: float) -> np.ndarray:
        d = float(np.dot(q0, q1))
        if d < 0.0:
            q1 = -q1
            d = -d
        if d > 0.9995:
            q = q0 + u * (q1 - q0)
            return q / np.linalg.norm(q)
        th0 = math.acos(clamp(d, -1.0, 1.0))
        s = math.sin(th0)
        return (math.sin((1.0 - u) * th0) / s) * q0 + (math.sin(u * th0) / s) * q1

    def at(self, t: float):
        """Camera->world quaternion at epoch t, or None when unavailable."""
        if not self.t:
            return None
        for i, ts in enumerate(self.t):
            if abs(ts - t) < 1e-6:
                return self.q[i]
        if t > self.t[-1] and t - self.t[-1] <= 0.05:
            return self.q[-1]
        for i in range(1, len(self.t)):
            if self.t[i - 1] < t < self.t[i]:
                gap = self.t[i] - self.t[i - 1]
                if gap > 0.2:
                    return None
                return self._slerp(self.q[i - 1], self.q[i], (t - self.t[i - 1]) / gap)
        return None


# ---------------------------------------------------------------------------
# LOS geometry (ENU)
# ---------------------------------------------------------------------------
@dataclass
class LosAngles:
    az: float
    el: float


def los_basis(az: float, el: float):
    ca, sa = math.cos(az), math.sin(az)
    ce, se = math.cos(el), math.sin(el)
    return (np.array([ce * ca, ce * sa, se]),
            np.array([-sa, ca, 0.0]),
            np.array([-se * ca, -se * sa, ce]))


def quat_rotate(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate v by the quaternion (scalar-first [w,x,y,z]) without a matrix."""
    w = q[0]
    vec = q[1:]
    t = 2.0 * np.cross(vec, v)
    return v + w * t + np.cross(vec, t)


def pixel_ray_rdf(u_rel: float, v_rel: float, fx: float, fy: float) -> np.ndarray:
    r = np.array([u_rel / fx, v_rel / fy, 1.0])
    return r / np.linalg.norm(r)


def decoupled_los(q_c2w: np.ndarray, ray_cam: np.ndarray) -> LosAngles:
    """Gyro+gimbal decoupled LOS angles: the parasitic loop cut. Body/gimbal
    rotation moves the pixel and the camera pose identically — the product
    (world ray) stays fixed for a static target."""
    v = quat_rotate(q_c2w / np.linalg.norm(q_c2w), ray_cam)
    return LosAngles(az=math.atan2(v[1], v[0]), el=math.asin(clamp(v[2], -1.0, 1.0)))


# ---------------------------------------------------------------------------
# Multi-rate 3rd-order LESO (per angle channel)
# ---------------------------------------------------------------------------
@dataclass
class LesoConfig:
    wo: float = 15.0            # observer bandwidth [rad/s] (sweeps: 15 beats 22/28 on
                                # tracking AND noise here; 30 Hz vision + 100 Hz IMU)
    d_max: float = 15.0         # rad/s^2 clamp on the disturbance state (true
                                # d = a_T/R + 2*eta*lam_dot <= ~10 for R > 3 m
                                # with a_T <= 15 m/s^2; 40 was pure noise headroom)
    tau_d_relax: float = 1.5    # s, d-hat relaxation on long dropout
    x2_max: float = 3.0         # rad/s sanity clamp
    b0_min: float = 0.02
    b0_max: float = 2.0
    innov_gate: float = 0.35    # rad, glitch gate on the vision innovation
    stale_hold_s: float = 1.0   # s, correction window on the held measurement
    innov_noise_ref: float = 0.02   # rad, |e| EMA considered clean
    innov_gain_floor: float = 0.15  # min correction gain scale (AirSim detector
                                    # jitter is ~0.4 rad/frame at close range)
    innov_tau: float = 0.5          # s, |e| EMA time constant
    reject_reset_streak: int = 3    # consecutive gate rejects -> soft reset
                                    # (x2=x3=0, keep x1 at the last good meas)


class MultiRateLESO3:
    """State [x1, x2, x3] = [lambda, lambda_dot, d].

    Python mirror of the C++ MultiRateLESO3 (src/leso_guidance.h), 2026-11-25.
    The observer state is at t_state; a measurement that arrives AFTER its epoch
    (a bbox lands ~87 ms after exposure in AirSim, 50 ms in the ROS harness) is
    processed AT ITS EPOCH and the state is re-propagated to now with the stored
    ownship-acceleration inputs (rewind / correct / replay):
      every predict interval records (t0, dt, u = b0*a_M_perp, x0);
      visionUpdate: find the interval holding the epoch, integrate the partial
      step, apply the pole-matched ONE-SHOT correction there
          x += K*e, K = [1-m^3, 3(1-m)^2(1+m)/(2T), (1-m)^3/T^2], m = exp(-wo*T)
      (all eigenvalues of the discrete error map at m), then replay forward.
    History: the former form took the innovation against a first-order
    retrodicted state (x1 - x2*lag) but added K to the CURRENT state; at 87 ms
    the innovation decay factor was ~0.8-1.0 instead of 0.22 and x2 was garbage
    (recorded AirSim flight: x2 error rms 0.70 rad/s for a true LOS rate of
    0.03-0.06; after the fix 0.074). Every earlier unit test used lag = 0.
    Tiered dropout policy: gap > 0.3 s resets; adaptive innovation gate;
    gap > 2 frames decays x3; per-frame state-jump caps; noise governor.
    """

    KHIST = 64

    def __init__(self, cfg: LesoConfig | None = None):
        self.cfg = cfg or LesoConfig()
        wo = self.cfg.wo
        self.x = np.zeros(3)
        self.initialized = False
        self.t_meas = -1.0
        self.t_state = -1.0
        self.innov_ema = 0.0
        self.gates_rejected = 0
        self.reject_streak = 0
        self.hist = deque()            # dicts: t0, dt, u, x0, has_m, tm, xm
        self.u_last = 0.0
        self.last_innov = 0.0
        self.last_gain_scale = 1.0

    def reset(self, lam0: float, t: float):
        self.x = np.array([lam0, 0.0, 0.0])
        self.t_meas = t
        self.t_state = t
        self.innov_ema = 0.0
        self.gates_rejected = 0
        self.reject_streak = 0
        self.hist.clear()
        self.initialized = True

    def vision_update(self, lam_meas: float, t_meas: float, t_state_now: float) -> bool:
        if not self.initialized:
            self.reset(lam_meas, t_meas)
            return True
        gap = t_meas - self.t_meas
        if gap <= 0.0:
            return False                          # duplicate / out-of-order stamp
        if gap > 0.3:
            self.reset(lam_meas, t_meas)
            return True
        x_at = list(self.x)
        k, h, u_k = None, 0.0, 0.0
        for idx in range(len(self.hist) - 1, -1, -1):       # newest first
            sn = self.hist[idx]
            if sn["t0"] <= t_meas < sn["t0"] + sn["dt"]:
                k = idx
                if sn["has_m"] and t_meas >= sn["tm"]:
                    x_at = list(sn["xm"])
                    h = t_meas - sn["tm"]
                else:
                    x_at = list(sn["x0"])
                    h = t_meas - sn["t0"]
                u_k = sn["u"]
                break
        in_history = k is not None
        lead = lag_fb = 0.0
        if in_history:
            if h > 0.0:                                        # partial step to the epoch
                x_at[0] += x_at[1] * h
                x_at[1] += (x_at[2] - u_k) * h
        elif t_meas < self.t_state:
            # older than the history: second-order retrodiction (re-propagated below)
            lag_fb = clamp(self.t_state - t_meas, 0.0, 0.2)
            x_at[0] += -x_at[1] * lag_fb + 0.5 * (x_at[2] - self.u_last) * lag_fb ** 2
            x_at[1] += -(x_at[2] - self.u_last) * lag_fb
        elif t_meas > self.t_state:
            # epoch slightly ahead of the state: innovate against the predicted state
            lead = min(t_meas - self.t_state, 0.05)
            x_at[0] += x_at[1] * lead

        e = wrap_angle(lam_meas - x_at[0])
        self.last_innov = e
        c = self.cfg
        gate = min(max(10.0 * math.sqrt(0.0015 ** 2 + (x_at[1] * gap) ** 2), 0.05), c.innov_gate)
        T = clamp(gap, 0.005, 0.3)
        if abs(e) > gate:
            self.gates_rejected += 1
            self.reject_streak += 1
            if self.reject_streak < c.reject_reset_streak:
                return False
            x_at = [lam_meas, 0.0, 0.0]                        # re-init at the epoch
            self.reject_streak = 0
            self.last_gain_scale = 0.0
        else:
            self.reject_streak = 0
            if gap > 0.067:
                x_at[2] *= math.exp(-gap / 0.5)
            a_innov = clamp(T / c.innov_tau, 0.0, 1.0)
            self.innov_ema += a_innov * (abs(e) - self.innov_ema)
            gs = clamp(c.innov_noise_ref / max(self.innov_ema, 1e-6), c.innov_gain_floor, 1.0)
            self.last_gain_scale = gs
            m = math.exp(-c.wo * T)
            k1 = gs * (1.0 - m ** 3)
            k2 = gs * 3.0 * (1.0 - m) ** 2 * (1.0 + m) / (2.0 * T)
            k3 = gs * (1.0 - m) ** 3 / (T * T)
            x_at[0] += k1 * e
            x_at[1] = clamp(clamp(x_at[1] + k2 * e, x_at[1] - 0.35, x_at[1] + 0.35), -c.x2_max, c.x2_max)
            x_at[2] = clamp(clamp(x_at[2] + k3 * e, x_at[2] - 1.5, x_at[2] + 1.5), -c.d_max, c.d_max)

        x = list(x_at)
        if in_history:
            sk = self.hist[k]
            sk["has_m"], sk["tm"], sk["xm"] = True, t_meas, list(x)
            rem = (sk["t0"] + sk["dt"]) - t_meas
            if rem > 1e-9:
                x[0] += x[1] * rem
                x[1] += (x[2] - sk["u"]) * rem
            for n in range(1, len(self.hist) - k):          # intervals after k, oldest first
                sn = self.hist[k + n]
                sn["x0"] = list(x)
                sn["has_m"] = False
                x[0] += x[1] * sn["dt"]
                x[1] += (x[2] - sn["u"]) * sn["dt"]
            x[1] = clamp(x[1], -c.x2_max, c.x2_max)
            x[2] = clamp(x[2], -c.d_max, c.d_max)
        elif lead > 0.0:
            x[0] -= x[1] * lead                              # back-date to t_state
        elif lag_fb > 0.0:
            x[0] += x[1] * lag_fb + 0.5 * (x[2] - self.u_last) * lag_fb ** 2
            x[1] = clamp(x[1] + (x[2] - self.u_last) * lag_fb, -c.x2_max, c.x2_max)
        self.x = np.array(x)
        self.t_meas = t_meas
        return True

    def step(self, dt: float, t_now: float, b0: float, a_M_perp: float):
        """One IMU-rate tick: PURE predict (a_M measured, d held); records the interval."""
        if not self.initialized or dt <= 0.0:
            self.t_state = t_now
            return
        c = self.cfg
        u = b0 * a_M_perp
        self.u_last = u
        self.hist.append({"t0": self.t_state, "dt": dt, "u": u, "x0": list(self.x),
                          "has_m": False, "tm": 0.0, "xm": [0.0, 0.0, 0.0]})
        while len(self.hist) > self.KHIST:
            self.hist.popleft()
        x1, x2, x3 = self.x
        dx3 = -x3 / c.tau_d_relax if (t_now - self.t_meas) > c.stale_hold_s else 0.0
        self.x[0] = x1 + x2 * dt
        self.x[1] = clamp(x2 + (x3 - u) * dt, -c.x2_max, c.x2_max)
        self.x[2] = clamp(x3 + dx3 * dt, -c.d_max, c.d_max)
        self.t_state = t_now

    @property
    def lam(self) -> float:
        return self.x[0]

    @property
    def lam_dot(self) -> float:
        return self.x[1]

    @property
    def d_hat(self) -> float:
        return self.x[2]


# ---------------------------------------------------------------------------
# Eta (1/t_go) filter — log-scale steady-state Kalman, CV model
# ---------------------------------------------------------------------------
@dataclass
class EtaConfig:
    eta_min: float = 0.25        # 1/s (t_go <= 4 s)
    eta_max: float = 10.0        # 1/s (t_go >= 0.1 s)
    q_eta: float = 0.02          # (1/s)^2/s process PSD of eta (HARNESS default;
                                 # AirSim yaml 0.01)
    sigma_px: float = 2.0        # px, bbox size additive 1-sigma noise
    sigma_frac: float = 0.0      # MULTIPLICATIVE size noise (HARNESS default;
                                 # AirSim yaml 0.15 — its tracker
                                 # over-bound jitter is +-15-25% of the size —
                                 # dominant at large bboxes where px noise is
                                 # relatively small; a px-only model under-
                                 # estimates r by ~5x and the eta state gets
                                 # slammed to its floor, starving PN lead:
                                 # observed 14.55 m miss, 2026-11-19)
    r_var_floor: float = 0.01    # absolute r floor


class EtaFilter:
    def __init__(self, cfg: EtaConfig | None = None):
        self.cfg = cfg or EtaConfig()
        self.xi = 0.0
        self.eta = 0.0
        self.s = 0.01               # last size = size_px/fx (~ W/R)
        self.P = np.diag([0.25, 0.25])
        self.initialized = False
        self.t_last = -1.0

    def reset(self):
        self.initialized = False
        self.t_last = -1.0
        self.s = 0.01

    def update(self, size_px: float, fx: float, t: float):
        s = max(size_px, 1.0) / max(fx, 1.0)
        self.s = s
        xi_meas = math.log(max(s, 1e-4))
        # additive combination of pixel noise and multiplicative over-bound
        # jitter: r = (sigma_px/size)^2 + sigma_frac^2. A pure MAX/floor model
        # over-weights the multiplicative term for CLEAN detectors (the harness
        # needs fast eta; AirSim needs slam resistance — the median-of-5
        # prefilter carries the impulsive part, this carries the diffuse part)
        r_var = (self.cfg.sigma_px / max(size_px, 1.0)) ** 2 + self.cfg.sigma_frac ** 2
        if not self.initialized:
            self.xi, self.eta = xi_meas, 0.3
            self.P = np.array([[r_var, 0.0], [0.0, 0.25]])
            self.initialized = True
            self.t_last = t
            return
        dt = clamp(t - self.t_last, 0.005, 0.2)
        self.t_last = t
        # predict: xi += eta*dt, eta += eta^2*dt (the latter is EXACT for a
        # constant-speed closing geometry: eta = Vc/R, R' = -Vc => eta' = eta^2.
        # A plain-CV predict under-estimates eta 30-50% mid-course, directly
        # starving the N*eta lead)
        self.xi += self.eta * dt
        self.eta = clamp(self.eta + self.eta * self.eta * dt,
                         self.cfg.eta_min, self.cfg.eta_max)
        Q = self.cfg.q_eta * np.array([[dt ** 3 / 3, dt ** 2 / 2],
                                       [dt ** 2 / 2, dt]])
        # linearized state-transition Jacobian of the eta^2 propagate
        F = np.array([[1.0, dt], [0.0, 1.0 + 2.0 * self.eta * dt]])
        self.P = F @ self.P @ F.T + Q
        y = xi_meas - self.xi
        S = self.P[0, 0] + r_var
        K = np.array([self.P[0, 0] / S, self.P[1, 0] / S])
        self.xi += K[0] * y
        self.eta += K[1] * y
        IKH = np.eye(2) - np.outer(K, [1.0, 0.0])
        self.P = IKH @ self.P @ IKH.T + np.outer(K, K) * r_var
        self.eta = clamp(self.eta, self.cfg.eta_min, self.cfg.eta_max)

    @property
    def eta_clamped(self) -> float:
        return clamp(self.eta, self.cfg.eta_min, self.cfg.eta_max)


# ---------------------------------------------------------------------------
# LESO guidance: 3-channel control law + accel -> (thrust, body rates) tail
# ---------------------------------------------------------------------------
@dataclass
class GuidanceConfig:
    # LESO-APN normal channel
    N_az: float = 5.5
    N_el: float = 5.5
    # lambda-dot-scheduled N (the C++ N_eff range-schedule analog): slow LOS
    # (precise lead against a moderate orbit) wants high N; fast LOS (close,
    # high-angular-rate target) wants low N — the observer/attitude lag makes
    # high N overshoot there. Full N below N_ldot_lo, N_low above N_ldot_hi.
    N_low: float = 4.5
    N_ldot_lo: float = 0.4       # rad/s
    N_ldot_hi: float = 1.0       # rad/s
    k_nl: float = 0.5            # m/s^2 smooth sliding-mode gain
    delta_nl: float = 0.05       # rad/s tanh width
    d_ff_gain: float = 0.0       # d-hat feedforward scale (0..1): net-negative
                                 # in sweeps (d-hat lags the orbit dynamics and
                                 # its 2*eta*lamdot content re-injects anti-phase);
                                 # kept for close-range gated experiments
    a_lat_max: float = 12.0      # m/s^2 per-channel clamp (HARNESS default;
                                 # AirSim yaml overrides to 8 — detector noise headroom)
    a_load_max_g: float = 5.0    # spherical specific-force cap (g)
    # --- endgame/noise guards (mirrors the C++ controller's close-range
    # lateral decay + v_pn_ref cap + K_apn_max_range; keyed on eta/b0 which
    # are the scale-free range proxies) ---
    eta_gain_cap: float = 2.5
    vc_own_floor: float = 6.0    # m/s, floor on ownship-closing PN speed
    apn_kr: float = 0.5          # scale-free APN bias gain: a_bias =
                                 # (N/2)*kR*R_hat*(d_hat - 2*eta*lamdot),
                                 # R_hat = Vc_own/eta (survey sim: 3.03m -> 0.05m
                                 # vs 8 m/s^2 target; kR MUST clamp <= 1 — kR=2
                                 # destabilizes). 0 disables.
    apn_a_max: float = 3.0       # m/s^2 APN bias clamp    # 1/s, cap on eta used in the N*eta*lamdot/b0
                                 # gain: N*eta ~ N*Vc/R, uncapped it hits 16/s
                                 # inside 5 m and the attitude lag destabilizes
    eta_atten_lo: float = 1.0    # eta-keyed close attenuation: full authority
    eta_atten_hi: float = 3.0    # below lo, floor (atten_floor) above hi
    atten_floor: float = 0.4     # close-range normal-authority floor
    b0_ff_gate: float = 0.10     # d-hat ff engages only when b0 > this
                                 # (b0=0.10 ~ R < 10*L_nom/W m): the observer's
                                 # x3 noise (rad/s^2) / b0 blows up at range
    a_ff_max: float = 4.0        # m/s^2, accel clamp on the d-hat feedforward
    x2_deadband: float = 0.015   # rad/s, control-side deadband on lam_dot (HARNESS
                                 # default; AirSim yaml overrides to 0.03)
    x2_ctrl_tau: float = 0.02    # s, EMA on the CONTROL-side lam_dot (the
                                 # observer's raw x2 follows the detector's
                                 # frame-to-frame jitter; the baseline survives
                                 # the same noise through its bearing-diff EMA —
                                 # mirror that conditioning here)
    stale_taper_s: float = 1.5   # s without vision -> authority taper starts
    stale_tau: float = 1.0       # s, exponential decay of authority when stale
    # far-range authority ramp keyed on b0 (scale-free range proxy): launch/
    # pitch-over delivers maximally-corrupted detections while b0~0.02 makes
    # N*eta/b0 ~70x — full authority bang-bangs the attitude (AirSim camera-
    # guard aborts within 2s of airborne). Baseline N_eff range-schedule analog.
    att_eta_on: float = 0.5      # 1/s, eta_ema at/above: full authority
    att_eta_tau: float = 0.5     # s, authority-ramp eta EMA
    quarantine_s: float = 0.0    # s after reset: accept-but-ignore vision
                                 # (launch pitch-over +-0.5 rad outliers)
    # tangential pursuit
    k_pursuit: float = 1.5
    v_des: float = 20.0
    a_pursuit_max: float = 10.0
    # speed management (mirrors the C++ turn-radius cap + terminal floor,
    # with R_est = L_nom/b0 as the scale-consistent range proxy): against a
    # fast-crossing target the full v_des closure demands more normal accel
    # than the tilt envelope provides — cap speed by maneuverability, floor a
    # kinetic punch-through speed once close.
    turn_radius_cap_factor: float = 0.8
    terminal_floor: float = 12.0   # m/s, min closing speed when close (b0 gate)
    terminal_b0: float = 0.08      # b0 above this = close enough for the floor
    fov_keep_frac: float = 0.65  # of the v-half-FOV: pursuit margin reference
    # attitude tail
    K_att: float = 5.0
    K_yaw: float = 5.0
    max_body_rate: float = 3.0
    max_tilt_deg: float = 65.0
    max_tilt_terminal_deg: float = 68.0
    terminal_bbox_px: float = 150.0   # bbox >= this (close) -> terminal tilt cap
    att_ref_tc: float = 0.15
    max_att_rate: float = 2.0
    # bank taper (single-axis-gimbal roll-runaway guard, mirrors C++ node)
    bank_taper_start_deg: float = 20.0
    bank_taper_end_deg: float = 45.0
    yaw_ff_gain: float = 1.0
    yaw_ff_tau: float = 0.05      # s, EMA on the yaw feedforward (raw x2 into
                                  # omega_z with AirSim detector noise slams the
                                  # boresight: observed camera_error 25-75 deg)
    yaw_ff_max: float = 3.0       # rad/s, cap on the yaw feedforward (AirSim
                                 # yaml: gain 0 + cap 0.5)
    # width prior: b0 = s/L_nom. Same role as estimation.w_guess — a k error
    # scales N_eff (and Vc_est) by 1/k but corrupts no range gate.
    L_nom: float = 1.0
    # ---- Scale-Free Terminal (SFT): tau-law axial + bearing-only vertical ----
    # The W-prior error is a near-constant range-scale k; every r_est-keyed
    # endgame quantity inherits k. SFT replaces the axial chain inside the
    # terminal with the CONSTANT-DECELERATION ARRIVAL law expressed in the
    # scale-free observables ONLY: Vc_des = 2*a_brk/eta (from Vc^2 = 2*a*R and
    # eta = Vc/R — W cancels EXACTLY; eta measured, Vc_meas = ownship speed
    # projected on the LOS, no vision scale anywhere). Trigger: eta >= eta_on
    # (t_go <= 1/eta_on, scale-free). Vertical is already the bearing-only el
    # channel in this allocation.
    sft_enable: bool = False
    sft_eta_on: float = 0.8      # 1/s terminal-phase entry (t_go <= 1.25 s)
    sft_a_brk: float = 4.0       # m/s^2 design deceleration (slow terminal)
    sft_k_ax: float = 1.5        # axial speed-loop gain
    sft_a_ax_max: float = 8.0    # m/s^2 axial accel clamp


@dataclass
class GuidanceDebug:
    a_az: float = 0.0
    a_el: float = 0.0
    a_R: float = 0.0
    b0: float = 0.0
    eta: float = 0.0
    vc_est: float = 0.0
    lam_az: float = 0.0
    lam_el: float = 0.0
    lam_az_dot: float = 0.0
    lam_el_dot: float = 0.0
    d_az: float = 0.0
    d_el: float = 0.0
    att_bank: float = 1.0


class LesoGuidance:
    def __init__(self, cfg: GuidanceConfig | None = None,
                 leso_cfg: LesoConfig | None = None, eta_cfg: EtaConfig | None = None):
        self.cfg = cfg or GuidanceConfig()
        self.leso_cfg = leso_cfg or LesoConfig()
        self.leso_az = MultiRateLESO3(self.leso_cfg)
        self.leso_el = MultiRateLESO3(self.leso_cfg)
        self.eta = EtaFilter(eta_cfg)
        self._ema_tilt = np.zeros(2)
        self._slew_tilt = np.zeros(2)
        self._has_att_state = False
        self._last_t = -1.0
        self._last_bbox_px = 0.0
        self._yaw_ff_ema = 0.0
        self._x2_az_f = 0.0
        self._x2_el_f = 0.0
        self._size_hist = []
        self._ang_hist = []
        self._t_reset = None
        self._eta_ema = 0.0
        self._vz_est = 0.0

    def reset(self, t_reset=None):
        self.leso_az = MultiRateLESO3(self.leso_cfg)
        self.leso_el = MultiRateLESO3(self.leso_cfg)
        self.eta.reset()
        self._ema_tilt = np.zeros(2)
        self._slew_tilt = np.zeros(2)
        self._has_att_state = False
        self._last_t = -1.0
        self._last_bbox_px = 0.0
        self._yaw_ff_ema = 0.0
        self._x2_az_f = 0.0
        self._x2_el_f = 0.0
        self._size_hist = []
        self._t_reset = t_reset

    # ---------------- vision path -------------------------------------------
    def vision_update(self, u_rel: float, v_rel: float, size_px: float,
                      fx: float, fy: float, q_c2w, t_cam: float) -> bool:
        if q_c2w is None:
            return False
        if self.cfg.quarantine_s > 0.0 and self._t_reset is not None and \
                t_cam - self._t_reset < self.cfg.quarantine_s:
            return True   # launch quarantine: frame accepted, observer frozen
        ray = pixel_ray_rdf(u_rel, v_rel, fx, fy)
        los = decoupled_los(q_c2w, ray)
        # angle HAMPEL prefilter (passthrough + impulse replacement): AirSim's
        # angle channel carries impulsive +-0.4-0.9 rad single-frame spikes
        # (detector lock jumps during body rotation, 24.7 deg rms frame
        # jitter). A plain median adds ~66 ms lag to fast-smooth LOS rates and
        # breaks the fast scenarios; Hampel passes the LATEST sample through
        # unless it deviates >3.5 sigma_MAD from the window median — impulses
        # get replaced by the median, smooth signals pass unlagged.
        self._ang_hist.append((los.az, los.el))
        if len(self._ang_hist) > 5:
            self._ang_hist.pop(0)

        def hampel(vals):
            med = sorted(vals)[len(vals) // 2]
            mad = sorted(abs(v - med) for v in vals)[len(vals) // 2]
            thr = max(3.5 * 1.4826 * mad, 0.03)
            d = vals[-1] - med
            while d > math.pi: d -= 2 * math.pi
            while d < -math.pi: d += 2 * math.pi
            return med if abs(d) > thr else vals[-1]

        az_h = hampel([a for a, _ in self._ang_hist])
        el_h = hampel([e for _, e in self._ang_hist])
        t_now = max(self.leso_az.t_state, self.leso_el.t_state)
        ok_az = self.leso_az.vision_update(az_h, t_cam, t_now)
        ok_el = self.leso_el.vision_update(el_h, t_cam, t_now)
        if not (ok_az and ok_el):
            return False        # one glitched channel => frame rejected
        # median-of-5 size prefilter: the tracker's over-bound jitter makes
        # single-frame sizes jump +-25% (observed 107.9->133->120 px through
        # closest approach); the median feeds BOTH the eta filter and b0
        self._size_hist.append(size_px)
        if len(self._size_hist) > 5:
            self._size_hist.pop(0)
        size_med = sorted(self._size_hist)[len(self._size_hist) // 2]
        self.eta.update(size_med, fx, t_cam)
        self._last_bbox_px = size_med
        return True

    # ---------------- one control tick (IMU rate) ----------------------------
    def compute_control(self, t_now: float, R_b2n: np.ndarray, a_world: np.ndarray,
                        az_bore: float, v_fov_margin: float,
                        vc_own: float = 0.0
                        ) -> tuple[np.ndarray, float, GuidanceDebug]:
        """Returns (body_rates, thrust_accel [m/s^2], debug).

        az_bore: measured camera boresight azimuth in the world frame (from the
        gimbal pose; falls back to the body heading) — heading reference.
        v_fov_margin: vertical-FOV keep margin fraction in [0,1] (1 = centered,
        0 = at the keep boundary) that scales the tangential pursuit."""
        dbg = GuidanceDebug()
        dt = clamp(t_now - self._last_t, 0.001, 0.05) if self._last_t > 0 else 0.01
        self._last_t = t_now
        self._vz_est += a_world[2] * dt

        az, el = self.leso_az.lam, self.leso_el.lam
        _, e_az_v, e_el_v = los_basis(az, el)
        a_M_az = float(np.dot(a_world, e_az_v))
        a_M_el = float(np.dot(a_world, e_el_v))
        # b0 rides the eta filter's size channel (s = size_px/fx ~ W_true/R)
        s = self.eta.s if self.eta.initialized else 0.01
        b0 = clamp(s / max(self.cfg.L_nom, 0.05),
                   self.leso_cfg.b0_min, self.leso_cfg.b0_max)
        self.leso_az.step(dt, t_now, b0, a_M_az)
        self.leso_el.step(dt, t_now, b0, a_M_el)

        self._vc_own = vc_own
        dbg.b0 = b0
        dbg.eta = self.eta.eta_clamped
        # Vc = eta*R; R ~ L_nom/(b0) * (W_true/L_nom)... with b0 = s/L_nom and
        # s ~ W_true/R: eta/b0 = eta*R*L_nom/W_true = Vc*(L_nom/W_true): the
        # SAME width-prior scale as N_eff — consistent, no extra assumption.
        dbg.vc_est = dbg.eta / max(b0, 1e-6) * self.cfg.L_nom
        dbg.lam_az, dbg.lam_el = az, el
        dbg.lam_az_dot, dbg.lam_el_dot = self.leso_az.lam_dot, self.leso_el.lam_dot
        dbg.d_az, dbg.d_el = self.leso_az.d_hat, self.leso_el.d_hat

        def channel(leso: MultiRateLESO3, N: float) -> float:
            # control-side lam_dot: EMA-smoothed + deadbanded (the observer's
            # raw x2 carries the detector's frame jitter; the baseline's
            # bearing-diff EMA is what keeps it flyable in AirSim)
            a_ctrl = clamp(dt / self.cfg.x2_ctrl_tau, 0.0, 1.0)
            x2_raw = leso.lam_dot
            if leso is self.leso_az:
                self._x2_az_f += a_ctrl * (x2_raw - self._x2_az_f)
                x2 = self._x2_az_f
            else:
                self._x2_el_f += a_ctrl * (x2_raw - self._x2_el_f)
                x2 = self._x2_el_f
            if abs(x2) < self.cfg.x2_deadband:
                x2 = 0.0
            # lambda-dot-scheduled navigation constant (slow LOS -> full N lead
            # precision; fast LOS -> N_low for lag stability)
            n_eff = N - (N - self.cfg.N_low) * clamp(
                (abs(x2) - self.cfg.N_ldot_lo) /
                max(self.cfg.N_ldot_hi - self.cfg.N_ldot_lo, 1e-6), 0.0, 1.0)
            # OWN-KINEMATIC PN product (survey 2026-11-20): a = N*Vc_own*lam_dot
            # — eta_hat/b0 (vision scale) leave the law entirely; k_own in
            # [0.6,1.6] keeps N_eff in the stability corridor by construction
            v_pn = max(self._vc_own, self.cfg.vc_own_floor)
            a_pn = n_eff * v_pn * x2
            # scale-free APN bias (orbit-lead compensation, W-free)
            if self.cfg.apn_kr > 0.0 and dbg.eta > 0.3:
                r_hat = v_pn / max(dbg.eta, 1e-3)
                a_bias = 0.5 * n_eff * self.cfg.apn_kr * r_hat * \
                    clamp(leso.d_hat - 2.0 * dbg.eta * leso.lam_dot, -4.0, 4.0)
                a_pn += clamp(a_bias, -self.cfg.apn_a_max, self.cfg.apn_a_max)
            # d-hat feedforward: gated on b0 (close range — the observer's x3
            # noise divided by a small b0 explodes at range) and clamped in
            # ACCELERATION units (the doc's d_max clamp in rad/s^2 is
            # meaningless after the 1/b0 amplification)
            if b0 > self.cfg.b0_ff_gate:
                a_dff = clamp(self.cfg.d_ff_gain * leso.d_hat / max(b0, 1e-6),
                              -self.cfg.a_ff_max, self.cfg.a_ff_max)
            else:
                a_dff = 0.0
            a_sm = self.cfg.k_nl * math.tanh(x2 / self.cfg.delta_nl)
            return a_pn + a_dff + a_sm

        # eta-keyed close-range attenuation (1 -> atten_floor over [lo, hi])
        att_eta = clamp((self.cfg.eta_atten_hi - dbg.eta) /
                        max(self.cfg.eta_atten_hi - self.cfg.eta_atten_lo, 1e-6),
                        self.cfg.atten_floor, 1.0) \
            if dbg.eta > self.cfg.eta_atten_lo else 1.0
        # stale-vision authority taper (mission SM / coast lives in the C++
        # node; here just decay authority so a lost target cannot spiral)
        vis_age = t_now - max(self.leso_az.t_meas, self.leso_el.t_meas)
        att_stale = math.exp(-max(vis_age - self.cfg.stale_taper_s, 0.0) / self.cfg.stale_tau) \
            if self.leso_az.initialized else 0.0

        # bank taper (roll-runaway guard; |R(2,1)| = sin(bank)*cos(pitch))
        bank_sin = abs(float(R_b2n[2, 1]))
        t0 = math.sin(math.radians(self.cfg.bank_taper_start_deg))
        t1 = math.sin(math.radians(self.cfg.bank_taper_end_deg))
        dbg.att_bank = clamp((t1 - bank_sin) / max(t1 - t0, 1e-6), 0.0, 1.0)
        a_e = clamp(dt / max(self.cfg.att_eta_tau, 1e-3), 0.0, 1.0)
        self._eta_ema += a_e * (dbg.eta - self._eta_ema)
        att_far = 0.15 + 0.85 * clamp(self._eta_ema / max(self.cfg.att_eta_on, 1e-6), 0.0, 1.0)
        att = att_eta * att_stale * att_far * dbg.att_bank
        dbg.a_az = clamp(channel(self.leso_az, self.cfg.N_az),
                         -self.cfg.a_lat_max, self.cfg.a_lat_max) * att
        dbg.a_el = clamp(channel(self.leso_el, self.cfg.N_el),
                         -self.cfg.a_lat_max, self.cfg.a_lat_max) * att
        # az-channel zenith guard: lambda_az rate carries 1/cos(el); scale the
        # az authority by cos^2(el) (one power for the rate gain, one for the
        # e_az lever arm shrinking toward zenith); the el channel carries it.
        dbg.a_az *= clamp(math.cos(el) ** 2, 0.0, 1.0)

        # tangential pursuit: maneuverability speed cap + terminal floor, with
        # the vFOV protection and stale taper
        margin = clamp(v_fov_margin, 0.05, 1.0) * att_stale
        if self.cfg.sft_enable and self.eta.initialized and dbg.eta >= self.cfg.sft_eta_on:
            # SCALE-FREE TERMINAL: constant-deceleration arrival law in pure
            # scale-free observables. vc_meas is the OWNSHIP closing speed
            # (passed in; IMU/GPS-derived — no vision scale); target-closing
            # deficit is absorbed by the speed loop's integrator-like action
            # through eta feedback (eta rises if closure lags the law).
            vc_des = min(self.cfg.v_des, 2.0 * self.cfg.sft_a_brk / max(dbg.eta, 1e-3))
            dbg.a_R = clamp(self.cfg.sft_k_ax * (vc_des - self._vc_own),
                            -self.cfg.sft_a_ax_max, self.cfg.sft_a_ax_max) * att_stale
        else:
            r_est = self.cfg.L_nom / max(b0, 1e-6)      # scale-consistent proxy
            tilt_cap_term = math.radians(min(self.cfg.max_tilt_terminal_deg, 89.0))
            v_des_eff = min(self.cfg.v_des,
                            self.cfg.turn_radius_cap_factor *
                            math.sqrt(G0 * math.tan(tilt_cap_term) * clamp(r_est, 1.0, 500.0)))
            if b0 > self.cfg.terminal_b0:
                v_des_eff = max(v_des_eff, min(self.cfg.terminal_floor, self.cfg.v_des))
            dbg.a_R = clamp(self.cfg.k_pursuit * (v_des_eff - dbg.vc_est),
                            -self.cfg.a_pursuit_max, self.cfg.a_pursuit_max) * margin

        e_r, e_az, e_el = los_basis(az, el)
        a_cmd = dbg.a_R * e_r + dbg.a_az * e_az + dbg.a_el * e_el
        # SFT vertical ride-the-LOS: steer the command's vertical component
        # toward Vc_own*sin(el) (measured geometry — simultaneous arrival by
        # construction; mirrors the C++ v_z_des override)
        if self.cfg.sft_enable and dbg.eta >= self.cfg.sft_eta_on and self._vc_own > 1.0:
            vz_des = clamp(self._vc_own * math.sin(el), -12.0, 12.0)
            vz_err = vz_des - self._vz_est
            a_cmd = a_cmd + np.array([0.0, 0.0, clamp(2.0 * vz_err, -8.0, 8.0)])
        f_cmd = a_cmd + np.array([0.0, 0.0, G0])     # specific force (gravity off)
        f_max = self.cfg.a_load_max_g * G0
        fn = float(np.linalg.norm(f_cmd))
        if fn > f_max and fn > 1e-9:
            f_cmd *= f_max / fn

        # ---- attitude tail (mirrors advanced_hybrid_controller.h section C) --
        d_h = float(np.linalg.norm(f_cmd[:2]))
        tilt_cap = math.radians(self.cfg.max_tilt_deg
                                if self._last_bbox_px < self.cfg.terminal_bbox_px
                                else self.cfg.max_tilt_terminal_deg)
        tilt_mag = math.atan2(d_h, f_cmd[2])
        if tilt_mag > tilt_cap and d_h > 1e-9:
            sxy = f_cmd[:2] / d_h
            f_cmd = np.array([math.sin(tilt_cap) * sxy[0],
                              math.sin(tilt_cap) * sxy[1], math.cos(tilt_cap)])
        # boresight-frame spherical normal coordinates (tilt_fwd, tilt_left)
        fwd_h = np.array([math.cos(az_bore), math.sin(az_bore)])
        left_h = np.array([-math.sin(az_bore), math.cos(az_bore)])
        dh2 = float(np.linalg.norm(f_cmd[:2]))
        tm = math.atan2(dh2, f_cmd[2])
        s_az_v = f_cmd[:2] / dh2 if dh2 > 1e-9 else fwd_h
        tilt = np.array([tm * float(np.dot(s_az_v, fwd_h)),
                         tm * float(np.dot(s_az_v, left_h))])
        if not np.all(np.isfinite(tilt)):
            tilt = self._ema_tilt               # NaN quarantine
        if self._has_att_state:
            a_ref = clamp(dt / self.cfg.att_ref_tc, 0.0, 1.0)
            tilt = self._ema_tilt + a_ref * (tilt - self._ema_tilt)
            md = self.cfg.max_att_rate * dt
            tilt = np.array([clamp(tilt[0], self._slew_tilt[0] - md, self._slew_tilt[0] + md),
                             clamp(tilt[1], self._slew_tilt[1] - md, self._slew_tilt[1] + md)])
        self._ema_tilt = tilt.copy()
        self._slew_tilt = tilt.copy()
        self._has_att_state = True

        tilt_m = float(np.hypot(*tilt))
        saz = (tilt[0] * fwd_h + tilt[1] * left_h) / tilt_m if tilt_m > 1e-9 else fwd_h
        z_cmd = np.array([math.sin(tilt_m) * saz[0], math.sin(tilt_m) * saz[1],
                          math.cos(tilt_m)])
        # two-channel rate law + yaw-lock heading channel with SHAPED lambda_dot ff
        z_meas = R_b2n[:, 2]
        cr = np.cross(z_meas, z_cmd)
        crn = float(np.linalg.norm(cr))
        omega_w = np.zeros(3)
        if crn > 1e-9:
            omega_w = (self.cfg.K_att * math.atan2(crn, float(np.dot(z_meas, z_cmd)))) * (cr / crn)
        ff_raw = self.cfg.yaw_ff_gain * dbg.lam_az_dot
        a_ff = clamp(dt / self.cfg.yaw_ff_tau, 0.0, 1.0) if self.cfg.yaw_ff_tau > 1e-6 else 1.0
        self._yaw_ff_ema += a_ff * (ff_raw - self._yaw_ff_ema)
        omega_w[2] += self.cfg.K_yaw * wrap_angle(az - az_bore) \
            + clamp(self._yaw_ff_ema, -self.cfg.yaw_ff_max, self.cfg.yaw_ff_max)
        omega_b = R_b2n.T @ omega_w
        omega_b = np.clip(omega_b, -self.cfg.max_body_rate, self.cfg.max_body_rate)
        thrust = clamp(f_cmd[2] / max(float(R_b2n[2, 2]), 0.25), 2.0, 50.0)
        return omega_b, thrust, dbg
