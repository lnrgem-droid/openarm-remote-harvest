"""Pure numerical checks of the archived estimator. No ROS or device I/O."""
import json
from pathlib import Path
from math import isfinite
from payload_comp import PayloadCompensator, log_gravity

def check():
    cfg = json.loads(Path(__file__).with_name("config.json").read_text(encoding="utf-8"))
    q = [0.0, 0.1, 0.0, 1.5, -0.1, 0.2, 0.55]
    stopped = [0.0] * 7
    load = log_gravity(q, cfg["mass_kg"], cfg["com_link7_m"])
    assert max(map(abs, load)) > 0.1
    twice = log_gravity(q, 2 * cfg["mass_kg"], cfg["com_link7_m"])
    assert all(abs(a*2-b) < 1e-9 for a, b in zip(load, twice))
    model = PayloadCompensator(cfg)
    cmd = [a + 0.02*b for a,b in zip(q,load)]
    for i in range(25):
        t = i * .01
        model.on_command(t, cmd, .5)
        torque, _ = model.step(t, q, stopped, .002, 0.)
        assert not model.holding and not any(torque)
    for i in range(25,225):
        t = i * .01
        model.on_command(t, cmd, .5)
        torque, _ = model.step(t, q, stopped, .018, 1.)
        assert 0 <= model.alpha <= cfg["alpha_max"]
        assert all(isfinite(a) and abs(a) <= b for a,b in zip(torque,cfg["cap_nm"]))
    assert model.holding and model.alpha > 0
    old = model.alpha
    model.step(t+.2, q, stopped, .018, 1.)
    assert model.mode == "frozen" and model.alpha == old
    for i in range(250,280):
        model.on_command(i*.01, cmd, .60)
        torque, _ = model.step(i*.01, q, stopped, .018, 1.)
    assert model.open_latched and model.alpha == 0 and not any(torque)
    print("PASS: gravity scaling, idle, grasp, limits, stale command freeze, open-intent release")

if __name__ == "__main__":
    check()
