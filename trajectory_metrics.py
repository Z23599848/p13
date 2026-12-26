"""Deterministic post-flight orbital/suborbital telemetry analyzer for p13 logs.

Supports both the dual-file format (`flight_state_*.csv` with optional sibling
`mission_telemetry_*.csv`) and the legacy single-file `mission_*.csv` format.
All calculations use SI units and strictly finite values (no NaN/Inf output).
"""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import csv
import json
import math
from pathlib import Path
import re
from typing import Iterable, Sequence

# --- Physical Constants (matching physics.py) ---
R_EARTH = 6_371_000.0
M_EARTH = 5.972e24
G = 6.67430e-11
MU_EARTH = G * M_EARTH
G0 = 9.80665
RHO_0 = 1.225
SCALE_HEIGHT_M = 8_500.0
DEFAULT_ISP_S = 282.0
VACUUM_ALT_THRESHOLD_M = 80_000.0

COAST_PHASES = frozenset({"COAST_TO_DEPLOY", "COAST_DOWN"})
POWERED_PHASES = frozenset({"ASCENT", "LANDING"})

_REQUIRED_STATE_COLS = (
    "time",
    "phase",
    "lat",
    "lon",
    "alt",
    "vel_x",
    "vel_y",
    "vel_z",
    "vel_mag",
)
_FLIGHT_STATE_RE = re.compile(r"^flight_state_(.+)\.csv$")


class TrajectoryDataError(ValueError):
    """Raised when flight telemetry CSV data is malformed or empty."""


@dataclass(frozen=True)
class FlightSample:
    time: float
    phase: str
    lat: float
    lon: float
    alt: float
    vel_x: float
    vel_y: float
    vel_z: float
    vel_mag: float
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0
    qw: float = 1.0
    mass: float | None = None
    thrust: float | None = None
    throttle: float | None = None


@dataclass(frozen=True)
class ApogeeMetrics:
    altitude_m: float
    time_s: float
    lat_deg: float
    lon_deg: float


@dataclass(frozen=True)
class MaxQMetrics:
    dynamic_pressure_pa: float
    time_s: float
    altitude_m: float
    speed_mps: float
    density_kg_m3: float


@dataclass(frozen=True)
class DeltaVMetrics:
    total_delta_v_mps: float
    source: str
    ideal_rocket_delta_v_mps: float | None
    budget_delta_v_mps: float | None
    utilization_ratio: float | None


@dataclass(frozen=True)
class TouchdownMetrics:
    time_s: float
    altitude_m: float
    vertical_velocity_mps: float
    lateral_velocity_mps: float
    speed_mps: float
    vertical_velocity_error_mps: float
    lateral_velocity_error_mps: float
    horizontal_position_error_m: float | None


@dataclass(frozen=True)
class EnergyConservationMetrics:
    sample_count: int
    start_time_s: float
    end_time_s: float
    initial_energy_j_kg: float
    final_energy_j_kg: float
    max_abs_error_j_kg: float
    rms_error_j_kg: float
    max_relative_error: float | None


@dataclass(frozen=True)
class FlightMetricsReport:
    sample_count: int
    duration_s: float
    phases_seen: tuple[str, ...]
    skipped_nonfinite_rows: int
    apogee: ApogeeMetrics
    max_q: MaxQMetrics
    delta_v: DeltaVMetrics
    touchdown: TouchdownMetrics
    energy_conservation: EnergyConservationMetrics | None

    def to_dict(self) -> dict:
        data = asdict(self)
        data["phases_seen"] = list(self.phases_seen)
        _assert_all_finite(data)
        return data


def _assert_all_finite(obj: object) -> None:
    if isinstance(obj, float):
        if not math.isfinite(obj):
            raise TrajectoryDataError("Non-finite metric computed.")
    elif isinstance(obj, dict):
        for value in obj.values():
            _assert_all_finite(value)
    elif isinstance(obj, (list, tuple)):
        for item in obj:
            _assert_all_finite(item)


def _parse_finite_float(raw: str | None, field_name: str) -> float:
    if raw is None or raw.strip() == "":
        raise ValueError(f"Missing numeric field '{field_name}'.")
    value = float(raw)
    if not math.isfinite(value):
        raise ValueError(f"Non-finite value for '{field_name}'.")
    return value


def atmospheric_density(alt_m: float) -> float:
    """Exponential sea-level atmosphere proxy matching physics.py (clamped at alt >= 0)."""
    if not math.isfinite(alt_m):
        raise ValueError("Altitude must be finite.")
    clamped_alt = max(alt_m, 0.0)
    exponent = max(-clamped_alt / SCALE_HEIGHT_M, -700.0)
    return RHO_0 * math.exp(exponent)


def dynamic_pressure(alt_m: float, speed_mps: float) -> float:
    """Dynamic pressure proxy q = 0.5 * rho(alt) * v^2 (Pa)."""
    if not math.isfinite(speed_mps):
        raise ValueError("Speed must be finite.")
    rho = atmospheric_density(alt_m)
    return 0.5 * rho * speed_mps * speed_mps


def local_up_unit(lat_deg: float, lon_deg: float) -> tuple[float, float, float]:
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    cos_lat = math.cos(lat)
    return (cos_lat * math.cos(lon), cos_lat * math.sin(lon), math.sin(lat))


def specific_mechanical_energy(alt_m: float, speed_mps: float) -> float:
    """Specific orbital energy eps = 0.5 * v^2 - mu / (R_EARTH + alt) (J/kg)."""
    radius = R_EARTH + alt_m
    if not (math.isfinite(radius) and math.isfinite(speed_mps)) or radius <= 0.0:
        raise ValueError("Radius must be positive and values must be finite.")
    return 0.5 * speed_mps * speed_mps - MU_EARTH / radius


def great_circle_distance_m(
    lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float
) -> float:
    """Spherical Haversine distance (m) on R_EARTH."""
    lat1 = math.radians(lat1_deg)
    lat2 = math.radians(lat2_deg)
    dlat = lat2 - lat1
    dlon = math.radians(lon2_deg - lon1_deg)
    sin_dlat = math.sin(dlat * 0.5)
    sin_dlon = math.sin(dlon * 0.5)
    a = sin_dlat * sin_dlat + math.cos(lat1) * math.cos(lat2) * sin_dlon * sin_dlon
    a = min(1.0, max(0.0, a))
    return 2.0 * R_EARTH * math.asin(math.sqrt(a))


def tsiolkovsky_delta_v(
    m_initial_kg: float, m_final_kg: float, isp_s: float = DEFAULT_ISP_S
) -> float:
    """Ideal rocket equation delta-v = Isp * g0 * ln(m0 / mf)."""
    if not all(math.isfinite(x) for x in (m_initial_kg, m_final_kg, isp_s)):
        raise ValueError("Masses and Isp must be finite.")
    if isp_s <= 0.0 or m_final_kg <= 0.0 or m_initial_kg < m_final_kg:
        raise ValueError("Expected isp_s > 0 and m_initial_kg >= m_final_kg > 0.")
    return isp_s * G0 * math.log(m_initial_kg / m_final_kg)


def load_mission_telemetry_csv(
    path: str | Path, *, strict: bool = False
) -> dict[int, tuple[float | None, float | None, float | None]]:
    """Load `mission_telemetry_*.csv` keyed by millisecond timestamp."""
    path = Path(path)
    records: dict[int, tuple[float | None, float | None, float | None]] = {}
    with path.open("r", newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        if not reader.fieldnames or "time" not in reader.fieldnames:
            raise TrajectoryDataError(f"Telemetry CSV missing 'time' column: {path}")
        for row in reader:
            try:
                t = _parse_finite_float(row.get("time"), "time")
                mass = _parse_finite_float(row["mass"], "mass") if "mass" in row and row["mass"] else None
                thrust = _parse_finite_float(row["thrust"], "thrust") if "thrust" in row and row["thrust"] else None
                throttle = (
                    _parse_finite_float(row["throttle"], "throttle")
                    if "throttle" in row and row["throttle"]
                    else None
                )
            except ValueError:
                if strict:
                    raise
                continue
            key = round(t * 1000.0)
            records[key] = (mass, thrust, throttle)
    return records


def load_flight_state_csv(
    path: str | Path, *, strict: bool = False
) -> tuple[list[FlightSample], int]:
    """Load `flight_state_*.csv` (or legacy `mission_*.csv`). Returns (samples, skipped_rows)."""
    path = Path(path)
    samples: list[FlightSample] = []
    skipped = 0
    with path.open("r", newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        if not reader.fieldnames:
            raise TrajectoryDataError(f"CSV has no header: {path}")
        missing = [col for col in _REQUIRED_STATE_COLS if col not in reader.fieldnames]
        if missing:
            raise TrajectoryDataError(f"CSV missing required columns {missing}: {path}")
        has_quat = all(col in reader.fieldnames for col in ("qx", "qy", "qz", "qw"))
        has_thrust = "thrust" in reader.fieldnames
        has_mass = "mass" in reader.fieldnames
        has_throttle = "throttle" in reader.fieldnames

        for row in reader:
            try:
                t = _parse_finite_float(row.get("time"), "time")
                lat = _parse_finite_float(row.get("lat"), "lat")
                lon = _parse_finite_float(row.get("lon"), "lon")
                alt = _parse_finite_float(row.get("alt"), "alt")
                vx = _parse_finite_float(row.get("vel_x"), "vel_x")
                vy = _parse_finite_float(row.get("vel_y"), "vel_y")
                vz = _parse_finite_float(row.get("vel_z"), "vel_z")
                vmag = _parse_finite_float(row.get("vel_mag"), "vel_mag")
                if has_quat:
                    qx = _parse_finite_float(row.get("qx"), "qx")
                    qy = _parse_finite_float(row.get("qy"), "qy")
                    qz = _parse_finite_float(row.get("qz"), "qz")
                    qw = _parse_finite_float(row.get("qw"), "qw")
                else:
                    qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
                mass = _parse_finite_float(row["mass"], "mass") if has_mass and row.get("mass") else None
                thrust = _parse_finite_float(row["thrust"], "thrust") if has_thrust and row.get("thrust") else None
                throttle = (
                    _parse_finite_float(row["throttle"], "throttle")
                    if has_throttle and row.get("throttle")
                    else None
                )
            except ValueError as exc:
                if strict:
                    raise TrajectoryDataError(f"Invalid row in {path}: {exc}") from exc
                skipped += 1
                continue
            phase = (row.get("phase") or "UNKNOWN").strip()
            samples.append(
                FlightSample(
                    time=t,
                    phase=phase,
                    lat=lat,
                    lon=lon,
                    alt=alt,
                    vel_x=vx,
                    vel_y=vy,
                    vel_z=vz,
                    vel_mag=vmag,
                    qx=qx,
                    qy=qy,
                    qz=qz,
                    qw=qw,
                    mass=mass,
                    thrust=thrust,
                    throttle=throttle,
                )
            )
    if not samples:
        raise TrajectoryDataError(f"No valid flight samples in {path}")
    return samples, skipped


def load_flight_run(
    state_path: str | Path,
    telemetry_path: str | Path | None = None,
    *,
    strict: bool = False,
) -> tuple[list[FlightSample], int]:
    """Load a flight state CSV and merge matching `mission_telemetry_*.csv` when present."""
    state_path = Path(state_path)
    samples, skipped = load_flight_state_csv(state_path, strict=strict)
    if telemetry_path is None:
        match = _FLIGHT_STATE_RE.match(state_path.name)
        if match:
            candidate = state_path.with_name(f"mission_telemetry_{match.group(1)}.csv")
            if candidate.is_file():
                telemetry_path = candidate
    if telemetry_path is not None:
        telem = load_mission_telemetry_csv(telemetry_path, strict=strict)
        merged: list[FlightSample] = []
        for s in samples:
            entry = telem.get(round(s.time * 1000.0))
            if entry is not None:
                mass, thrust, throttle = entry
                merged.append(
                    FlightSample(
                        time=s.time,
                        phase=s.phase,
                        lat=s.lat,
                        lon=s.lon,
                        alt=s.alt,
                        vel_x=s.vel_x,
                        vel_y=s.vel_y,
                        vel_z=s.vel_z,
                        vel_mag=s.vel_mag,
                        qx=s.qx,
                        qy=s.qy,
                        qz=s.qz,
                        qw=s.qw,
                        mass=mass if mass is not None else s.mass,
                        thrust=thrust if thrust is not None else s.thrust,
                        throttle=throttle if throttle is not None else s.throttle,
                    )
                )
            else:
                merged.append(s)
        samples = merged
    return samples, skipped


def _compute_energy_conservation(
    samples: Sequence[FlightSample],
    vacuum_altitude_m: float,
    thrust_epsilon_n: float,
) -> EnergyConservationMetrics | None:
    """Find the longest contiguous unpowered vacuum-coast segment and compute energy drift."""
    best: list[FlightSample] = []
    current: list[FlightSample] = []
    for s in samples:
        is_coast = s.phase in COAST_PHASES
        is_unpowered = s.thrust is None or s.thrust <= thrust_epsilon_n
        is_vacuum = s.alt >= vacuum_altitude_m and (R_EARTH + s.alt) > 0.0
        if is_coast and is_unpowered and is_vacuum:
            current.append(s)
        else:
            if len(current) > len(best):
                best = current
            current = []
    if len(current) > len(best):
        best = current
    if len(best) < 2:
        return None

    energies = [specific_mechanical_energy(s.alt, s.vel_mag) for s in best]
    e0 = energies[0]
    errors = [e - e0 for e in energies]
    max_abs = max(abs(err) for err in errors)
    rms = math.sqrt(sum(err * err for err in errors) / len(errors))
    max_rel = max_abs / abs(e0) if abs(e0) > 0.0 else None
    return EnergyConservationMetrics(
        sample_count=len(best),
        start_time_s=best[0].time,
        end_time_s=best[-1].time,
        initial_energy_j_kg=e0,
        final_energy_j_kg=energies[-1],
        max_abs_error_j_kg=max_abs,
        rms_error_j_kg=rms,
        max_relative_error=max_rel,
    )


def _compute_delta_v(
    samples: Sequence[FlightSample],
    budget_delta_v_mps: float | None,
    isp_s: float,
) -> DeltaVMetrics:
    # Prefer exact thrust/mass integral when telemetry provides both.
    has_tm = sum(
        1 for s in samples if s.mass is not None and s.mass > 0.0 and s.thrust is not None and s.thrust >= 0.0
    )
    if has_tm >= 2:
        total_dv = 0.0
        for prev, curr in zip(samples, samples[1:]):
            dt = curr.time - prev.time
            if dt <= 0.0:
                continue
            if (
                prev.mass is not None and curr.mass is not None
                and prev.mass > 0.0 and curr.mass > 0.0
                and prev.thrust is not None and curr.thrust is not None
            ):
                a0 = max(prev.thrust, 0.0) / prev.mass
                a1 = max(curr.thrust, 0.0) / curr.mass
                total_dv += 0.5 * (a0 + a1) * dt
        source = "thrust_mass_integral"
    else:
        total_dv = 0.0
        for prev, curr in zip(samples, samples[1:]):
            dt = curr.time - prev.time
            if dt <= 0.0:
                continue
            if prev.phase in POWERED_PHASES or curr.phase in POWERED_PHASES:
                dvx = curr.vel_x - prev.vel_x
                dvy = curr.vel_y - prev.vel_y
                dvz = curr.vel_z - prev.vel_z
                total_dv += math.sqrt(dvx * dvx + dvy * dvy + dvz * dvz)
        source = "velocity_change_proxy"

    masses = [s.mass for s in samples if s.mass is not None and s.mass > 0.0]
    ideal_dv: float | None = None
    if len(masses) >= 2 and max(masses) >= min(masses) > 0.0 and isp_s > 0.0:
        ideal_dv = tsiolkovsky_delta_v(masses[0], min(masses), isp_s=isp_s) if masses[0] >= min(masses) else None

    effective_budget = budget_delta_v_mps if budget_delta_v_mps is not None else ideal_dv
    utilization: float | None = None
    if effective_budget is not None and effective_budget > 0.0:
        utilization = total_dv / effective_budget

    return DeltaVMetrics(
        total_delta_v_mps=total_dv,
        source=source,
        ideal_rocket_delta_v_mps=ideal_dv,
        budget_delta_v_mps=effective_budget,
        utilization_ratio=utilization,
    )


def analyze_trajectory(
    samples: Sequence[FlightSample],
    *,
    skipped_nonfinite_rows: int = 0,
    delta_v_budget_mps: float | None = None,
    isp_s: float = DEFAULT_ISP_S,
    target_vertical_velocity_mps: float = 0.0,
    target_lateral_velocity_mps: float = 0.0,
    target_lat_deg: float | None = None,
    target_lon_deg: float | None = None,
    vacuum_altitude_m: float = VACUUM_ALT_THRESHOLD_M,
    thrust_epsilon_n: float = 1e-3,
) -> FlightMetricsReport:
    """Compute deterministic post-flight metrics from validated `FlightSample` records."""
    if not samples:
        raise TrajectoryDataError("Cannot analyze an empty trajectory.")
    if delta_v_budget_mps is not None and (not math.isfinite(delta_v_budget_mps) or delta_v_budget_mps <= 0.0):
        raise ValueError("delta_v_budget_mps must be finite and positive.")

    ordered = sorted(samples, key=lambda s: s.time)
    phases_seen: list[str] = []
    for s in ordered:
        if not phases_seen or phases_seen[-1] != s.phase:
            phases_seen.append(s.phase)

    apogee_sample = max(ordered, key=lambda s: s.alt)
    apogee = ApogeeMetrics(
        altitude_m=apogee_sample.alt,
        time_s=apogee_sample.time,
        lat_deg=apogee_sample.lat,
        lon_deg=apogee_sample.lon,
    )

    best_q = -1.0
    best_q_sample = ordered[0]
    best_rho = 0.0
    for s in ordered:
        rho = atmospheric_density(s.alt)
        q = 0.5 * rho * s.vel_mag * s.vel_mag
        if q > best_q:
            best_q = q
            best_q_sample = s
            best_rho = rho
    max_q = MaxQMetrics(
        dynamic_pressure_pa=best_q,
        time_s=best_q_sample.time,
        altitude_m=best_q_sample.alt,
        speed_mps=best_q_sample.vel_mag,
        density_kg_m3=best_rho,
    )

    delta_v = _compute_delta_v(ordered, delta_v_budget_mps, isp_s)

    last = ordered[-1]
    ux, uy, uz = local_up_unit(last.lat, last.lon)
    v_vert = last.vel_x * ux + last.vel_y * uy + last.vel_z * uz
    lx = last.vel_x - v_vert * ux
    ly = last.vel_y - v_vert * uy
    lz = last.vel_z - v_vert * uz
    v_lat = math.sqrt(lx * lx + ly * ly + lz * lz)
    pos_err: float | None = None
    if target_lat_deg is not None and target_lon_deg is not None:
        pos_err = great_circle_distance_m(last.lat, last.lon, target_lat_deg, target_lon_deg)
    touchdown = TouchdownMetrics(
        time_s=last.time,
        altitude_m=last.alt,
        vertical_velocity_mps=v_vert,
        lateral_velocity_mps=v_lat,
        speed_mps=last.vel_mag,
        vertical_velocity_error_mps=abs(v_vert - target_vertical_velocity_mps),
        lateral_velocity_error_mps=abs(v_lat - target_lateral_velocity_mps),
        horizontal_position_error_m=pos_err,
    )

    energy = _compute_energy_conservation(ordered, vacuum_altitude_m, thrust_epsilon_n)

    duration = max(0.0, ordered[-1].time - ordered[0].time)
    report = FlightMetricsReport(
        sample_count=len(ordered),
        duration_s=duration,
        phases_seen=tuple(phases_seen),
        skipped_nonfinite_rows=skipped_nonfinite_rows,
        apogee=apogee,
        max_q=max_q,
        delta_v=delta_v,
        touchdown=touchdown,
        energy_conservation=energy,
    )
    _assert_all_finite(report.to_dict())
    return report


def analyze_csv(
    state_path: str | Path,
    telemetry_path: str | Path | None = None,
    **kwargs,
) -> FlightMetricsReport:
    """Convenience helper loading CSV logs and returning a `FlightMetricsReport`."""
    samples, skipped = load_flight_run(state_path, telemetry_path)
    return analyze_trajectory(samples, skipped_nonfinite_rows=skipped, **kwargs)


def main(argv: Iterable[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Analyze p13 flight state CSV logs.")
    parser.add_argument("state_csv", type=Path, help="Path to flight_state_*.csv or mission_*.csv")
    parser.add_argument("--telemetry-csv", type=Path, default=None, help="Optional mission_telemetry_*.csv")
    parser.add_argument("--delta-v-budget", type=float, default=None, help="Optional delta-v budget (m/s)")
    parser.add_argument("--vacuum-alt", type=float, default=VACUUM_ALT_THRESHOLD_M, help="Vacuum altitude threshold (m)")
    args = parser.parse_args(list(argv) if argv is not None else None)
    try:
        report = analyze_csv(
            args.state_csv,
            args.telemetry_csv,
            delta_v_budget_mps=args.delta_v_budget,
            vacuum_altitude_m=args.vacuum_alt,
        )
    except (OSError, ValueError) as exc:
        parser.exit(1, f"Analysis failed: {exc}\n")
    print(json.dumps(report.to_dict(), indent=2, sort_keys=True, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
