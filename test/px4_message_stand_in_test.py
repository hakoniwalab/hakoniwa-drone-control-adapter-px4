"""The hand-kept uORB stand-ins in px4_stubs must match PX4's .msg files (run after a PX4 update)."""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MSG = ROOT / "thirdparty/PX4-Autopilot/msg"
STUB = ROOT / "px4_stubs/uORB/topics"


def msg_lines(name):
    return [line.split("#")[0].strip() for line in (MSG / name).read_text().splitlines()]


def main():
    errors = []
    expected = [m.groups() for m in (re.fullmatch(r"(\w+)\s+(\w+)", l) for l in msg_lines("FailsafeFlags.msg")) if m]
    actual = re.findall(r"^    (?:std::)?(\w+?)(?:_t)? (\w+)\{\};", (STUB / "failsafe_flags.h").read_text(), re.M)
    if not expected or actual != expected:
        errors.append("failsafe_flags.h differs from FailsafeFlags.msg")
    for msg, stub, prefix in (("versioned/VehicleStatus.msg", "vehicle_status.h", r"NAVIGATION_STATE_|VEHICLE_TYPE_"),
                              ("versioned/BatteryStatus.msg", "battery_status.h", r"WARNING_")):
        expected = {m[1]: m[2] for m in (re.fullmatch(r"uint8\s+(\w+)\s*=\s*(\d+)", l) for l in msg_lines(msg))
                    if m and re.match(prefix, m[1])}
        actual = dict(re.findall(r"uint8_t (\w+) = (\d+);", (STUB / stub).read_text()))
        if not expected or actual != expected:
            errors.append(f"{stub} differs from {msg}")
    for error in errors:
        print(error, file=sys.stderr)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
