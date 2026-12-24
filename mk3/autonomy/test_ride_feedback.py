from simworld import KinSim


class Dry:
    report_ride_limits = False
    _reported_limits = KinSim._reported_limits


def test_packet():
    x = Dry()
    lim = (-0.3, 0.5, 1.3)
    assert x._reported_limits(lim) == lim
    x._ride_feedback = 1, 0.12
    assert x._reported_limits(lim) == lim
    x.report_ride_limits = True
    assert x._reported_limits(lim) == (-0.3, 0.12, 1.3)
    x._ride_feedback = -1, 0.07
    assert x._reported_limits(lim) == (-0.07, 0.5, 1.3)
    x._ride_feedback = -1, 0.4
    assert x._reported_limits(lim) == lim
    x._ride_feedback = 1, 0.0
    assert x._reported_limits(lim) == (-0.3, 0.0, 1.3)
    x._ride_feedback = None
    assert x._reported_limits(lim) == lim


def test_gate_response():
    """Frozen navigation measurements and command stream around an inferred touch.
    Repeat with an active actuator speed cap and with a genuine standstill.
    """
    from types import SimpleNamespace

    import numpy as np
    from stack import Autonomy

    def alarms(motion, bounded):
        nav = SimpleNamespace(
            on_edge=False,
            held=0,
            held_w=0,
            v_was=0.151,
            went=1,
            w=0.0,
            back=None,
            touches=[],
            pos=np.zeros(3),
            yaw=0.0,
            terrain=SimpleNamespace(touched=[]),
            local=SimpleNamespace(reset=lambda: None),
            _escape=lambda p: True,
        )
        drive = Dry()
        drive.report_ride_limits = bounded
        # A delivered speed limit on the next packet. .128 m/s is the bound
        # seen at 60 s in this run. This example does not reconstruct the past.
        drive._ride_feedback = 1, 0.128
        for n, (measured, cmd) in enumerate(
            zip(
                (
                    0.15121316907059745,
                    0.09404468786183484,
                    0.11392970687747997,
                    0.16497035074019417,
                    0.09861656977405887,
                    0.15069541243060927,
                    0.15691176542824764,
                ),
                (
                    0.48160766578319825,
                    0.4998227456196873,
                    0.49800789285558905,
                    0.4985836981399423,
                    0.49891579713421913,
                    0.48406820753423574,
                    0.48962477275831495,
                ),
            )
        ):
            nav.v = measured if motion else 0.0
            nav.t = 52.8 + 0.1 * n
            nav.cmd = {"v": cmd, "w": 0.0, "hold": False}
            packet = {"limits": drive._reported_limits((-0.15, 0.50, 2.0))}
            if Autonomy._touched(nav, packet):
                break
        return [r[0] for r in nav.touches]

    assert alarms(True, False) == [53.4]
    assert alarms(True, True) == []
    assert alarms(False, False) == [53.2]
    # Existing detector does not count commands capped below .15 m/s.
    # This documents the blind zone even during a true stop.
    assert alarms(False, True) == []
