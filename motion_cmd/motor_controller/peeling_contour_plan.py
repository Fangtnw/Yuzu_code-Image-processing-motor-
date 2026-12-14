"""Complete, prevalidated Motor 3/4/5 contour peeling action plan."""

from dataclasses import dataclass
import math

from .yuzu_contour_feed import SLIDE_INCREMENT_MM, SLIDE_MAX_MM, SLIDE_MIN_MM
from .yuzu_contour_feed_preview import build_rows

MAX_SWEEP_SPEED_DEG_S = 150.0


def fade_speed_boundaries(fade_deg, normal_speed_deg_s, fade_speed_deg_s):
    """Return slow-region entry and exit angles with braking and delivery lead."""
    width = max(5, fade_deg)
    brake_deg = max(0.0, normal_speed_deg_s**2 - fade_speed_deg_s**2) / 3600.0
    entry = -90.0 + width + brake_deg + max(2.0, 0.1 * normal_speed_deg_s)
    exit_angle = -90.0 - width
    return entry, exit_angle


def fade_speed_region(angle_deg, fade_deg, normal_speed_deg_s, fade_speed_deg_s):
    """Return the speed phase for the -90° offset ramp during the CCW sweep."""
    entry, exit_angle = fade_speed_boundaries(fade_deg, normal_speed_deg_s,
                                              fade_speed_deg_s)
    if angle_deg > entry:
        return "normal"
    if angle_deg >= exit_angle:
        return "fade"
    return "normal"


def orbit_speed_region(angle_deg, mode, fade_deg, normal_speed_deg_s,
                       fade_speed_deg_s):
    if mode == "side":
        return fade_speed_region(angle_deg, fade_deg, normal_speed_deg_s,
                                 fade_speed_deg_s)
    if mode == "top":
        return "fade" if angle_deg <= -90.0 + max(5, fade_deg) else "normal"
    raise ValueError("Orbit mode must be side or top")


@dataclass(frozen=True)
class Step3Action:
    phase: str
    motor5_deg: float
    motor3_mm: float
    motor4_mm: float
    command_motors: tuple


def build_step3_actions(data, motor3_center_mm=35.0, motor4_center_mm=35.0,
                        source_inset_mm=3.0, peel_depth_mm=0.0,
                        motor3_offset_mm=0.0, motor4_offset_mm=0.0,
                        motor3_initial_grip_offset_mm=0.0,
                        motor4_initial_grip_offset_mm=0.0,
                        initial_grip_fade_deg=5, mode="side"):
    """Validate all rays/targets, then plan the selected peel orbit."""
    if mode not in ("side", "top"):
        raise ValueError("Orbit mode must be side or top")
    rows = build_rows(data, motor3_center_mm, motor4_center_mm,
                      source_inset_mm, peel_depth_mm,
                      motor3_offset_mm, motor4_offset_mm, mode=mode)
    start_angle = 0.0 if mode == "side" else -90.0
    end_angle = -100.0 if mode == "side" else 10.0
    release_angle = -90.0 if mode == "side" else 0.0
    if len(rows) != 21 or rows[0]["motor5_deg"] != start_angle or rows[-1]["motor5_deg"] != end_angle:
        raise ValueError("Unexpected Motor 5 orbit waypoint sequence")
    if (isinstance(initial_grip_fade_deg, bool) or
            not isinstance(initial_grip_fade_deg, int) or
            initial_grip_fade_deg not in range(0, 101, 5)):
        raise ValueError("Top/bottom offset fade must be 0 or 5..100 degrees in 5-degree steps")

    def corrected_target(motor, base_target, additional_offset):
        offset = float(additional_offset)
        if not math.isfinite(offset):
            raise ValueError(f"Motor {motor} top/bottom offset must be finite")
        target = base_target + offset
        if not SLIDE_MIN_MM <= target <= SLIDE_MAX_MM:
            raise ValueError(
                f"Motor {motor} top/bottom target {target:.3f} mm is outside "
                f"{SLIDE_MIN_MM:g}..{SLIDE_MAX_MM:g} mm")
        return round(round(target / SLIDE_INCREMENT_MM) * SLIDE_INCREMENT_MM, 4)

    actions = [Step3Action("standby" if mode == "side" else "top_setup", start_angle, 0.0, 0.0,
                           () if mode == "side" else (5,))]
    actions.append(Step3Action(
        "initial_grip", start_angle,
        corrected_target(3, rows[0]["motor3_target_mm"],
                         motor3_initial_grip_offset_mm if mode == "top" else 0.0),
        corrected_target(4, rows[0]["motor4_target_mm"],
                         motor4_initial_grip_offset_mm if mode == "top" else 0.0),
        (3, 4)))
    for row in rows[1:]:
        travel = -row["motor5_deg"]
        remaining = (float(travel == 90) if initial_grip_fade_deg == 0 else
                     max(0.0, 1.0 - abs(travel - 90) / initial_grip_fade_deg))
        actions.append(Step3Action(
            "peel_sweep",
            row["motor5_deg"],
            corrected_target(3, row["motor3_target_mm"],
                                motor3_initial_grip_offset_mm * remaining),
            corrected_target(4, row["motor4_target_mm"],
                                motor4_initial_grip_offset_mm * remaining),
            (3, 4, 5),
        ))
    actions.append(Step3Action("return_to_release", release_angle,
                               actions[-1].motor3_mm, actions[-1].motor4_mm, (5,)))
    actions.append(Step3Action("release", release_angle, 0.0, 0.0, (3, 4)))
    actions.append(Step3Action("return_to_origin", 0.0, 0.0, 0.0,
                               (5,) if mode == "side" else ()))
    return tuple(actions)


def interpolated_feed(actions, motor5_deg):
    """Linearly interpolate both slide targets between frozen 5° sweep samples."""
    samples = [action for action in actions if action.phase in ("initial_grip", "peel_sweep")]
    if not min(samples[0].motor5_deg, samples[-1].motor5_deg) <= motor5_deg <= max(samples[0].motor5_deg, samples[-1].motor5_deg):
        raise ValueError("Motor 5 angle is outside the peel sweep")
    for lower, upper in zip(samples, samples[1:]):
        if min(lower.motor5_deg, upper.motor5_deg) <= motor5_deg <= max(lower.motor5_deg, upper.motor5_deg):
            fraction = (motor5_deg - lower.motor5_deg) / (upper.motor5_deg - lower.motor5_deg)
            return (round(lower.motor3_mm + fraction * (upper.motor3_mm - lower.motor3_mm), 4),
                    round(lower.motor4_mm + fraction * (upper.motor4_mm - lower.motor4_mm), 4))
    return samples[-1].motor3_mm, samples[-1].motor4_mm
