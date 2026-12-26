import math
import numpy as np
import time
import uuid
from pathlib import Path
import csv
from scipy.spatial.transform import Rotation

# --- Constants & Simulation Parameters ---
dt = 0.05             # Timestep (s)

# Earth Parameters
R_EARTH = 6371000.0   # Radius (m)
M_EARTH = 5.972e24    # Mass (kg)
G = 6.67430e-11       # Gravitational constant

# Rocket (Stick) Properties - SpaceX Falcon 9
DRY_MASS = 25600.0     # kg
START_MASS = 549000.0   # kg (fully loaded)
length = 70.0          # Length (m)
radius = 1.85          # Radius (m)

# Actuator Limits
MAX_THRUST = 7.6e6     # N (9 Merlin engines at sea level)
ISP_SL = 282.0         # s
G0 = 9.80665           # Standard gravity for Isp
MASS_FLOW_RATE = MAX_THRUST / (ISP_SL * G0) # kg/s

MAX_RW_TORQUE = 5e6    # N*m (cold gas thrusters / RCS)
MAX_GIMBAL = 0.15      # radians

def clip(val, min_val, max_val):
    return max(min(val, max_val), min_val)

def safe_normalize(vec, fallback=None, eps=1e-12):
    """Return a unit vector, avoiding division by zero on degenerate inputs."""
    arr = np.asarray(vec, dtype=float)
    if arr.ndim != 1 or not np.all(np.isfinite(arr)):
        if fallback is not None:
            return safe_normalize(fallback, eps=eps)
        raise SimulationModelError("Non-finite vector cannot be normalized.")
    norm = float(np.linalg.norm(arr))
    if not math.isfinite(norm) or norm <= eps:
        if fallback is not None:
            return safe_normalize(fallback, eps=eps)
        raise SimulationModelError("Zero-norm vector cannot be normalized.")
    return arr / norm

def normalize_quaternion(q, eps=1e-12):
    """Preserve quaternion unit norm; fall back to identity on zero-norm edge case."""
    arr = np.asarray(q, dtype=float)
    if arr.shape != (4,) or not np.all(np.isfinite(arr)):
        raise SimulationModelError("Orientation quaternion must be 4 finite values.")
    norm = float(np.linalg.norm(arr))
    if not math.isfinite(norm) or norm <= eps:
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=float)
    return arr / norm

def interpolate_ground_impact(prev_pos, prev_vel, curr_pos, curr_vel, t_prev, step_dt, surface_radius=R_EARTH):
    """Clamp position onto a spherical surface and linearly interpolate crossing state."""
    p0 = np.asarray(prev_pos, dtype=float)
    v0 = np.asarray(prev_vel, dtype=float)
    p1 = np.asarray(curr_pos, dtype=float)
    v1 = np.asarray(curr_vel, dtype=float)
    if not (np.all(np.isfinite(p0)) and np.all(np.isfinite(v0))
            and np.all(np.isfinite(p1)) and np.all(np.isfinite(v1))
            and math.isfinite(t_prev) and math.isfinite(step_dt)
            and math.isfinite(surface_radius) and surface_radius > 0.0):
        raise SimulationModelError("Non-finite ground-impact state.")
    r0 = float(np.linalg.norm(p0))
    r1 = float(np.linalg.norm(p1))
    denom = r1 - r0
    if r0 >= surface_radius and r1 < surface_radius and abs(denom) > 1e-12:
        alpha = clip((surface_radius - r0) / denom, 0.0, 1.0)
    else:
        alpha = 1.0 if r1 < surface_radius else 0.0
    interp_pos = p0 + alpha * (p1 - p0)
    interp_vel = v0 + alpha * (v1 - v0)
    normal = safe_normalize(interp_pos, fallback=safe_normalize(p0, fallback=np.array([1.0, 0.0, 0.0])))
    clamped_pos = normal * surface_radius
    return float(t_prev + alpha * step_dt), clamped_pos, interp_vel, float(surface_radius - R_EARTH)

def latlon_to_ecef(lat_deg, lon_deg, alt=0.0):
    if not (math.isfinite(lat_deg) and math.isfinite(lon_deg) and math.isfinite(alt)):
        raise ValueError("Latitude, longitude, and altitude must be finite.")
    lat = np.radians(lat_deg)
    lon = np.radians(lon_deg)
    r = max(0.0, R_EARTH + alt)
    x = r * np.cos(lat) * np.cos(lon)
    y = r * np.cos(lat) * np.sin(lon)
    z = r * np.sin(lat)
    return np.array([x, y, z], dtype=float)

def ecef_to_latlon(pos):
    arr = np.asarray(pos, dtype=float)
    if arr.shape != (3,) or not np.all(np.isfinite(arr)):
        raise SimulationModelError("Position vector must contain 3 finite values.")
    r = float(np.linalg.norm(arr))
    if r == 0.0:
        return 0.0, 0.0, 0.0
    sin_lat = clip(float(arr[2] / r), -1.0, 1.0)
    lat = math.asin(sin_lat)
    lon = math.atan2(float(arr[1]), float(arr[0]))
    alt = r - R_EARTH
    return float(np.degrees(lat)), float(np.degrees(lon)), float(alt)

def get_gravity(pos):
    arr = np.asarray(pos, dtype=float)
    if arr.shape != (3,) or not np.all(np.isfinite(arr)):
        raise SimulationModelError("Position vector must contain 3 finite values.")
    r_mag = float(np.linalg.norm(arr))
    if r_mag < 1.0:
        return np.zeros(3)
    g_mag = G * M_EARTH / (r_mag**2)
    return -g_mag * (arr / r_mag)

class Phase:
    ASCENT = 0
    COAST_TO_DEPLOY = 1
    DEPLOY = 2
    COAST_DOWN = 3
    LANDING = 4
    LANDED = 5

    @staticmethod
    def to_string(phase):
        names = ["ASCENT", "COAST_TO_DEPLOY", "DEPLOY", "COAST_DOWN", "LANDING", "LANDED"]
        return names[phase] if 0 <= phase < len(names) else "UNKNOWN"

class SimulationModelError(ValueError):
    """The experimental model cannot produce valid display telemetry."""


class RocketSimulation:
    def __init__(self, config, log_dir="logs"):
        self.config = config
        
        # Target vectors
        self.pos_launch = latlon_to_ecef(config['launch_lat'], config['launch_lon'], length/2.0)
        self.pos_deploy = latlon_to_ecef(config['payload_lat'], config['payload_lon'], config['payload_alt'])
        self.pos_land = latlon_to_ecef(config['land_lat'], config['land_lon'], length/2.0)

        # State
        self.pos = np.copy(self.pos_launch)
        self.vel = np.zeros(3)
        self.w_world = np.zeros(3)
        self.body_y_world = safe_normalize(self.pos, fallback=np.array([1.0, 0.0, 0.0]))
        self.mass = START_MASS
        
        # Build initial rotation matrix where Y points UP
        up = self.body_y_world
        east = np.cross(np.array([0, 0, 1]), up)
        if np.linalg.norm(east) < 1e-6:
            east = np.array([1, 0, 0])
        east = east / np.linalg.norm(east)
        north = np.cross(up, east)
        self.R_world_body = np.column_stack((east, up, north))
        
        self.current_phase = Phase.ASCENT
        self.t = 0.0

        # --- Dual Logging System ---
        timestamp = f"{int(time.time())}_{uuid.uuid4().hex}"
        log_dir = Path(log_dir)
        log_dir.mkdir(parents=True, exist_ok=True)
        self.state_file = None
        self.telemetry_file = None
        
        # 1. Vehicle Flight State (Basic trajectory & orientation)
        self.state_path = str(log_dir / f"flight_state_{timestamp}.csv")
        self.state_file = open(self.state_path, "x", newline="", encoding="utf-8")
        self.state_writer = csv.writer(self.state_file)
        self.state_writer.writerow([
            "time", "phase", "lat", "lon", "alt", 
            "vel_x", "vel_y", "vel_z", "vel_mag",
            "qx", "qy", "qz", "qw"
        ])
        
        # 2. Mission Telemetry (Detailed internal diagnostics)
        self.telemetry_path = str(log_dir / f"mission_telemetry_{timestamp}.csv")
        try:
            self.telemetry_file = open(self.telemetry_path, "x", newline="", encoding="utf-8")
        except OSError:
            self.close()
            raise
        self.telemetry_writer = csv.writer(self.telemetry_file)
        self.telemetry_writer.writerow([
            "time", "mass", "thrust", "throttle",
            "gimbal_x", "gimbal_y", "gimbal_z",
            "rw_x", "rw_y", "rw_z",
            "accel_x", "accel_y", "accel_z",
            "force_grav_x", "force_grav_y", "force_grav_z",
            "force_thrust_x", "force_thrust_y", "force_thrust_z",
            "force_drag_x", "force_drag_y", "force_drag_z",
            "target_att_x", "target_att_y", "target_att_z"
        ])
        # Make header-only failed runs visible and independently inspectable.
        try:
            self.state_file.flush()
            self.telemetry_file.flush()
        except OSError:
            self.close()
            raise

    def get_inertia(self):
        """Dynamic moments of inertia based on current mass."""
        idx = (1/12) * self.mass * length**2
        iyy = 0.5 * self.mass * radius**2
        izz = idx
        return idx, iyy, izz

    def display_orientation(self):
        """Reject invalid orientation data; never repair the flight model here."""
        matrix = self.R_world_body
        if (matrix.shape != (3, 3) or not np.isfinite(matrix).all()
                or np.linalg.det(matrix) <= 0):
            raise SimulationModelError(
                "The experimental model produced an invalid orientation frame."
            )
        try:
            return Rotation.from_matrix(matrix)
        except ValueError as exc:
            raise SimulationModelError(
                "The experimental model produced an invalid orientation frame."
            ) from exc

    def step(self):
        """Advances the simulation by one timestep and returns telemetry."""
        self.display_orientation()
        if self.current_phase == Phase.LANDED:
            return self._get_telemetry()

        # Altitude and up vector
        r_norm = float(np.linalg.norm(self.pos))
        if not math.isfinite(r_norm) or r_norm <= 1e-9:
            raise SimulationModelError("Invalid vehicle position radius.")
        alt = r_norm - R_EARTH
        global_up = self.pos / r_norm
        prev_pos = np.copy(self.pos)
        prev_vel = np.copy(self.vel)
        
        thrust = 0.0
        target_att = global_up
        
        # --- State Machine & Guidance ---
        if self.current_phase == Phase.ASCENT:
            err_pos = self.pos_deploy - self.pos
            dist_to_target = np.linalg.norm(err_pos)
            
            # Guidance direction
            horizontal_dir_to_target = err_pos - np.dot(err_pos, global_up)*global_up
            if np.linalg.norm(horizontal_dir_to_target) > 0:
                horizontal_dir_to_target = horizontal_dir_to_target / np.linalg.norm(horizontal_dir_to_target)
            else:
                horizontal_dir_to_target = np.array([1.0, 0.0, 0.0])

            # Safer gravity turn: limit tilt to maintain vertical TWR > 1.2
            g_loc = np.linalg.norm(get_gravity(self.pos))
            twr = MAX_THRUST / (self.mass * g_loc)
            
            # Max allowed tilt to keep vertical acceleration positive
            max_tilt = np.arccos(1.2 / twr) if twr > 1.2 else 0.0
            
            tilt_angle = min(max_tilt, alt * 0.00001)
            if alt < 2000:
                tilt_angle = 0.0 # Clear tower vertically
                
            target_att = global_up * np.cos(tilt_angle) + horizontal_dir_to_target * np.sin(tilt_angle)
            target_att = safe_normalize(target_att, fallback=global_up)
            thrust = MAX_THRUST
            
            if dist_to_target < 20000.0 or alt > self.config['payload_alt'] or self.t > 300.0:
                self.current_phase = Phase.COAST_TO_DEPLOY
                print(f"Transitioning to COAST_TO_DEPLOY at t={self.t}, alt={alt}")

        elif self.current_phase == Phase.COAST_TO_DEPLOY:
            err_pos = self.pos_deploy - self.pos
            if np.linalg.norm(err_pos) < 20000.0 or np.dot(self.vel, err_pos) < 0:
                self.current_phase = Phase.DEPLOY
                
        elif self.current_phase == Phase.DEPLOY:
            self.current_phase = Phase.COAST_DOWN
            
        elif self.current_phase == Phase.COAST_DOWN:
            if np.linalg.norm(self.vel) > 10.0:
                target_att = -self.vel / np.linalg.norm(self.vel) 
            
            g_mag = np.linalg.norm(get_gravity(self.pos))
            a_max = (MAX_THRUST / self.mass) - g_mag
            if a_max > 0:
                burn_dist = (np.linalg.norm(self.vel)**2) / (2 * a_max) * 1.2
                if alt < burn_dist + 2000.0:
                    self.current_phase = Phase.LANDING
                    print(f"Transitioning to LANDING at t={self.t}, alt={alt}")

        elif self.current_phase == Phase.LANDING:
            # 1. Suicide Burn Logic (Vertical)
            v_vertical = np.dot(self.vel, global_up)
            g_mag = np.linalg.norm(get_gravity(self.pos))
            twr_max = MAX_THRUST / self.mass
            a_max_vertical = twr_max - g_mag
            
            # Distance needed to stop vertically
            safe_burn_dist = (v_vertical**2) / (2.0 * max(1.0, a_max_vertical))
            
            # Start burn if alt is close to stopping distance
            if alt < (safe_burn_dist * 1.1) + 50.0:
                # Vertical controller for soft landing
                target_v_vertical = -min(20.0, max(2.0, alt * 0.1))
                v_err = v_vertical - target_v_vertical
                thrust_req = self.mass * (g_mag - v_err * 2.0)
                thrust = clip(thrust_req, 0, MAX_THRUST)
            else:
                thrust = 0.0
                
            # 2. Horizontal Drift Kill (Safety first)
            v_horiz = self.vel - v_vertical * global_up
            v_horiz_mag = np.linalg.norm(v_horiz)
            
            # Target is the vector that cancels drift and slowly leans toward the pad
            err_pos_land = self.pos_land - self.pos
            horizontal_err = err_pos_land - np.dot(err_pos_land, global_up) * global_up
            
            if v_horiz_mag > 1.0:
                # Lean against the drift (Retrograde-ish)
                horiz_corr = -v_horiz * 0.2
            else:
                # Lean toward the pad
                horiz_corr = horizontal_err * 0.001
                
            # Combine Vertical Up with Horizontal Correction, capped at 15 degrees tilt
            target_att = global_up + horiz_corr
            target_att = safe_normalize(target_att, fallback=global_up)
            
            # Magnitude check for tilt (limit to 15 degrees / 0.26 rad)
            max_tilt = 0.26
            dot_up = np.dot(target_att, global_up)
            if dot_up < np.cos(max_tilt):
                side = target_att - dot_up * global_up
                side_norm = float(np.linalg.norm(side))
                if side_norm > 1e-9:
                    side = side / side_norm
                    target_att = global_up * np.cos(max_tilt) + side * np.sin(max_tilt)
                else:
                    target_att = global_up

            if alt < length/2 + 5.0 and np.linalg.norm(self.vel) < 5.0:
                self.current_phase = Phase.LANDED
                thrust = 0.0
                self.vel *= 0.0

        # Out of fuel check
        if self.mass <= DRY_MASS:
            thrust = 0.0

        # --- Attitude Control ---
        I_xx_val, I_yy_val, I_zz_val = self.get_inertia()
        Kp_att = 10.0 * I_xx_val
        Kd_att = 5.0 * I_xx_val

        err_axis = np.cross(self.body_y_world, target_att)
        err_mag = np.arcsin(clip(np.linalg.norm(err_axis), -1.0, 1.0))
        if np.linalg.norm(err_axis) > 1e-6:
            err_axis_norm = err_axis / np.linalg.norm(err_axis)
        else:
            err_axis_norm = np.array([1.0, 0.0, 0.0])
            err_mag = 0.0
            
        torque_req = Kp_att * (err_axis_norm * err_mag) - Kd_att * self.w_world
        
        # Gimbal and RW allocation
        moment_arm_world = -self.body_y_world * (length / 2.0)
        dist_sq = np.linalg.norm(moment_arm_world)**2 + 1e-6
        f_perp_req = np.cross(torque_req, moment_arm_world) / dist_sq
        
        max_f_perp = thrust * np.tan(MAX_GIMBAL)
        f_perp_mag = np.linalg.norm(f_perp_req)
        if f_perp_mag > max_f_perp and max_f_perp > 0:
            f_perp = f_perp_req * (max_f_perp / f_perp_mag)
        else:
            f_perp = f_perp_req
            
        gimbal_torque = np.cross(moment_arm_world, f_perp)
        rw_torque_req = torque_req - gimbal_torque
        rw_torque = np.clip(rw_torque_req, -MAX_RW_TORQUE, MAX_RW_TORQUE)
        torque_applied = gimbal_torque + rw_torque

        # --- Physics Integration ---
        force_gravity = self.mass * get_gravity(self.pos)
        force_thrust = (self.body_y_world * thrust) + f_perp
        
        density = 1.225 * math.exp(max(-max(alt, 0.0) / 8500.0, -700.0))
        drag_coeff = 0.5 
        force_drag = -0.5 * density * np.linalg.norm(self.vel) * self.vel * drag_coeff * (np.pi * radius**2)
        
        total_force = force_gravity + force_thrust + force_drag
        
        accel = total_force / self.mass
        self.vel += accel * dt
        self.pos += self.vel * dt
        if not (np.all(np.isfinite(accel)) and np.all(np.isfinite(self.vel)) and np.all(np.isfinite(self.pos))):
            raise SimulationModelError("Non-finite translational state produced during integration.")
        
        # Proper Inertia Tensor Math for Angular Acceleration
        I_body_inv = np.diag([1.0/I_xx_val, 1.0/I_yy_val, 1.0/I_zz_val])
        I_world_inv = self.R_world_body @ I_body_inv @ self.R_world_body.T
        alpha_world = I_world_inv @ torque_applied
        self.w_world += alpha_world * dt
        if not np.all(np.isfinite(self.w_world)):
            raise SimulationModelError("Non-finite angular velocity produced during integration.")
        
        # Mass depletion
        if thrust > 0:
            self.mass -= MASS_FLOW_RATE * dt
            if self.mass < DRY_MASS: self.mass = DRY_MASS
        
        # Update body vector mathematically using full rotation matrix
        w_mag = np.linalg.norm(self.w_world)
        if w_mag > 1e-6:
            w_axis = self.w_world / w_mag
            theta = w_mag * dt
            K = np.array([[0, -w_axis[2], w_axis[1]],
                          [w_axis[2], 0, -w_axis[0]],
                          [-w_axis[1], w_axis[0], 0]])
            R = np.eye(3) + np.sin(theta) * K + (1 - np.cos(theta)) * np.dot(K, K)
            self.R_world_body = np.dot(R, self.R_world_body)
            # Re-orthogonalize onto SO(3) (preserve det = +1)
            u, _, vh = np.linalg.svd(self.R_world_body)
            r_ortho = np.dot(u, vh)
            if np.linalg.det(r_ortho) < 0.0:
                u[:, -1] *= -1.0
                r_ortho = np.dot(u, vh)
            self.R_world_body = r_ortho
            self.body_y_world = safe_normalize(self.R_world_body[:, 1], fallback=global_up)

        # Ground-impact detection, linear crossing interpolation, and Earth-surface radius clamp
        surface_radius = R_EARTH + length / 2.0
        post_alt = float(np.linalg.norm(self.pos)) - R_EARTH
        impact_event = False
        if post_alt < length / 2.0 - 1.0 and self.current_phase != Phase.LANDED and self.t > 1.0:
            _, clamped_pos, impact_vel, _ = interpolate_ground_impact(
                prev_pos, prev_vel, self.pos, self.vel, self.t, dt, surface_radius=surface_radius
            )
            self.pos = clamped_pos
            self.vel = impact_vel
            impact_event = True

        # --- Handle Logging ---
        lat, lon, log_alt = ecef_to_latlon(self.pos)
        rot = self.display_orientation()
        q = normalize_quaternion(rot.as_quat()) # [x, y, z, w]
        
        # 1. Write Flight State
        self.state_writer.writerow([
            round(self.t, 2), Phase.to_string(self.current_phase),
            lat, lon, log_alt,
            self.vel[0], self.vel[1], self.vel[2], np.linalg.norm(self.vel),
            q[0], q[1], q[2], q[3]
        ])
        
        # 2. Write Mission Telemetry
        self.telemetry_writer.writerow([
            round(self.t, 2), self.mass, thrust, thrust / MAX_THRUST,
            gimbal_torque[0], gimbal_torque[1], gimbal_torque[2],
            rw_torque[0], rw_torque[1], rw_torque[2],
            accel[0], accel[1], accel[2],
            force_gravity[0], force_gravity[1], force_gravity[2],
            force_thrust[0], force_thrust[1], force_thrust[2],
            force_drag[0], force_drag[1], force_drag[2],
            target_att[0], target_att[1], target_att[2]
        ])
        
        self.state_file.flush()
        self.telemetry_file.flush()

        if impact_event:
            self.current_phase = Phase.LANDED
            self.vel *= 0.0
            
        if self.current_phase == Phase.LANDED:
            self.close()

        self.t += dt
        return self._get_telemetry()

    def close(self):
        """Release both log handles, including cancelled or failed runs."""
        try:
            if self.state_file is not None:
                self.state_file.close()
        finally:
            self.state_file = None
            try:
                if self.telemetry_file is not None:
                    self.telemetry_file.close()
            finally:
                self.telemetry_file = None

    def _get_telemetry(self):
        lat, lon, alt = ecef_to_latlon(self.pos)
        velocity = float(np.linalg.norm(self.vel))
        t_val = float(round(self.t, 2))
        if not all(math.isfinite(x) for x in (t_val, lat, lon, alt, velocity)):
            raise SimulationModelError("Non-finite telemetry produced.")
        
        # Scipy quaternion format is [x, y, z, w]
        rot = self.display_orientation()
        quat = normalize_quaternion(rot.as_quat()).tolist()
        
        return {
            "time": t_val,
            "lat": lat,
            "lon": lon,
            "alt": alt,
            "velocity": velocity,
            "phase": Phase.to_string(self.current_phase),
            "quaternion": quat
        }
