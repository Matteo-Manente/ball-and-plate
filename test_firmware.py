"""Test of the BallPlateBalance firmware — RUN WITH THE SERVO POWER SUPPLY OFF.

Checks: BP05/BPD1 answer, ARM DIRECT, response time to SET, maximum step,
rejection beyond +-250 us (DIRECT_LIMIT), watchdog (return to centre at 300 ms, switch-off at 1.5 s), STOP.
    .venv\\Scripts\\python test_firmware.py
"""
import sys
import time

sys.dont_write_bytecode = True
from bp.arduino import Arduino
from bp.config import load


def check(name, ok, detail=""):
    print(f"  [{'OK ' if ok else 'NO!'}] {name} {detail}")
    return ok


def main():
    cfg = load()
    ard = Arduino(cfg.port).open()
    all_ok = True
    try:
        c0, c1 = ard.center
        print(f"Firmware ready, EEPROM centre {ard.center}")
        ard.arm_direct()
        all_ok &= check("ARM DIRECT", ard.direct and ard.armed)

        # response time to SET (small steps within the max step)
        times = []
        for k in range(20):
            u = (c0 + (10 if k % 2 else -10), c1 + (10 if k % 2 else -10))
            t0 = time.perf_counter()
            ard.set(*u)
            ok = ard.wait_for(lambda: ard.applied == u, 0.2)
            times.append((time.perf_counter() - t0) * 1000 if ok else 999)
            time.sleep(0.03)
        times.sort()
        all_ok &= check("SET response", times[-1] < 50, f"median {times[10]:.1f} ms, max {times[-1]:.1f} ms")

        # maximum step: from centre to +120 must take 2 ticks
        ard.set(c0, c1); time.sleep(0.1)
        t0 = time.perf_counter()
        ard.set(c0 + 120, c1 - 120)
        first = ard.wait_for(lambda: ard.applied is not None and ard.applied[0] == c0 + 60, 0.1)
        arrival = ard.wait_for(lambda: ard.applied == (c0 + 120, c1 - 120), 0.2)
        all_ok &= check("step 60 us / 20 ms", first and arrival, f"arrived in {(time.perf_counter()-t0)*1000:.0f} ms")

        # rejection beyond the limits
        t_err = time.perf_counter()
        ard.set(c0 + 260, c1)
        time.sleep(0.1)
        all_ok &= check("rejection beyond +-250 us", any("BALANCING_RANGE" in e for e in ard.recent_errors(t_err)))

        # watchdog: no commands
        ard.set(c0 + 50, c1 + 50)
        ard.wait_for(lambda: ard.applied == (c0 + 50, c1 + 50), 0.2)
        t0 = time.perf_counter()
        hold = ard.wait_for(lambda: any("HOLD TIMEOUT" in r for t, r in ard.lines if t > t0), 0.6)
        t_hold = (time.perf_counter() - t0) * 1000
        centred = ard.wait_for(lambda: ard.applied == (c0, c1), 0.3)
        all_ok &= check("watchdog: return to centre", hold and centred, f"after {t_hold:.0f} ms")
        off = ard.wait_for(lambda: not ard.armed, 1.6)
        all_ok &= check("watchdog: switch-off", off, f"after {(time.perf_counter()-t0)*1000:.0f} ms")
    finally:
        ard.stop(center_first=False)
        ard.close()
    print("\nTEST PASSED" if all_ok else "\nTEST FAILED")


if __name__ == "__main__":
    main()
