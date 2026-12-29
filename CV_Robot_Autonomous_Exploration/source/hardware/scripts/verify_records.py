"""Verify recorded motion and the historical incident offline without ROS or hardware."""

import json
import math
from pathlib import Path


from trial_heading import ChassisHeading, MAX_DIRECTION_ERROR, wrap

ROOT = Path(__file__).resolve().parents[3] / "results/real_robot"
INCIDENT = ROOT / "incident_20261224_202746/telemetry.json"


def read(path):
    return json.loads(path.read_bytes())


def check(condition, message):
    if not condition:
        raise ValueError(message)


def first_direction_alert(data, sensor_x):
    """Align to the first frame and consume only feedback available at each timestamp."""
    heading = ChassisHeading(sensor_x)
    feedback = iter(data["fb"])
    current = next(feedback, None)
    for sample in data["samples"]:
        t = sample[0]
        while current is not None and current[0] <= t:
            stamp, speed, rate, theta = current
            heading.feedback(stamp, theta, speed, rate)
            current = next(feedback, None)
        chassis = heading.at(t)
        if chassis is None:
            continue
        theta, _, _, position = chassis
        _, _, error = heading.update(sample[9:12], theta, position)
        if error is not None and abs(error) > MAX_DIRECTION_ERROR:
            return t, math.degrees(error)
    raise ValueError("No direction anomaly found in the incident")


def incident():
    data = read(INCIDENT)
    samples = data["samples"]
    last = max(i for i, path in enumerate(data["path"]) if path[1] > 1)
    stamp, _, x, y = data["path"][last]
    lost = data["path"][last + 1][0]
    before = max(row for row in samples if row[0] <= stamp)
    after = next(row for row in samples if row[0] >= lost)
    path = before[11] + math.atan2(y, x)
    motion = math.atan2(after[10] - before[10], after[9] - before[9])
    delta = abs(math.degrees(wrap(motion - path)))
    zero = next(t for t, v, w in data["cmd"] if t >= lost and v == w == 0)
    still = next(t for t, v, *_ in data["fb"] if t >= zero and v == 0)
    alert, error = first_direction_alert(data, .17)
    check(alert < stamp, "No direction alert before the last valid path")
    print(f"Incident: {len(samples)}  frames. Last valid path vs sensor displacement:  {delta:.1f}°, "
          f"wall range  {before[1]*100:.1f} → {after[1]*100:.1f} cm.")
    print(f"Single-point path at  {lost:.3f} s, zero command at  {zero:.3f} s, first zero chassis speed at  {still:.3f} s.")
    print(f"First-frame alignment and forward offset  0.17 m replay: {alert:.3f} s direction error  {error:.1f}°.")


if __name__ == "__main__":
    from verify_trials import verify

    verify()
    incident()
