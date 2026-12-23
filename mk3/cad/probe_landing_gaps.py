"""Share one frame factorization between two independent diagnostic probes.

Check all 480 cases for free motion at the alternative skate shoulder.
Trace wheel, lead and plate motion on the three critical reference cases.
"""
import calc_room as C
import probe_interfaces
import probe_skate


def main():
    pl = C.Frame().flex(C.STN, capture_edge=True)
    print(f"{len(pl.X)} frame nodes, {len(pl.st)} stations", flush=True)
    result = probe_skate.coupled(pl)
    probe_interfaces.run(None, pl)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
