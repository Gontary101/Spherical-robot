"""Bill of materials: mk3/out/bom.csv and bom.md from the finished build (parts.json is not trusted: it rebuilds)."""
import csv
import re

from assemble import build, masses
from base import *


def stem(p):
    if p.kind == "fastener":
        s = p.spec
        t = s.get("type", "?")
        if t == "screw":
            return f"{s['std']} M{s['d']:g} x {s['L']:g} {s['grade']} ({s['head']})"
        return s.get("pn") or f"{t} {s.get('std', '')} {s.get('d', s.get('D', ''))}" + (f" x {s['L']}" if s.get("L") else "")
    if p.kind in ("cots", "consumable") and p.spec.get("pn"):
        return p.spec["pn"]
    return re.sub(r"(_(L|R|F|FL|FR|RL|RR|\d+))+$", "", p.name)


def main():
    parts, joints, _ = build(verbose=False)
    mp, _, robot = masses(parts)
    rows = {}
    for p in parts:
        r = rows.setdefault((p.kind, stem(p)), dict(kind=p.kind, item=stem(p), qty=0, mass=0.0, price=p.spec.get("price"), names=[], spec=p.spec, rho=p.rho))
        r["qty"] += p.spec.get("qty", 1)
        r["mass"] += mp[p.name]["mass"]
        r["names"].append(p.name)
    order = {"cots": 0, "custom": 1, "consumable": 2, "fastener": 3}
    R = sorted(rows.values(), key=lambda r: (order[r["kind"]], -r["mass"]))
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "bom.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["kind", "item", "qty", "mass kg", "unit price USD", "total USD", "material", "process", "supplier", "verified", "url", "parts"])
        for r in R:
            s = r["spec"]
            w.writerow([r["kind"], r["item"], r["qty"], round(r["mass"], 4), r["price"] or "", round((r["price"] or 0) * r["qty"], 2) or "", s.get("material", r["rho"] or ""),
                        s.get("process", ""), s.get("supplier", ""), s.get("verified", ""), s.get("url", ""), " ".join(r["names"][:8]) + (" ..." if len(r["names"]) > 8 else "")])
    cost = {k: sum((r["price"] or 0) * r["qty"] for r in R if r["kind"] == k) for k in order}
    n = {k: sum(r["qty"] for r in R if r["kind"] == k) for k in order}
    u = {k: sum(r["kind"] == k for r in R) for k in order}
    nopr = [r["item"] for r in R if r["kind"] in ("cots", "custom") and not r["price"]]
    print(f"mass {robot['mass']:.2f} kg; " + "; ".join(f"{k}: {n[k]} pcs, {u[k]} different, ${cost[k]:.0f}" for k in order) + f"; total ${sum(cost.values()):.0f}")
    print(f"without a price ({len(nopr)}): {nopr[:30]}")
    print("not verified on a datasheet:", [r["item"] for r in R if r["kind"] == "cots" and not r["spec"].get("verified")][:40])


if __name__ == "__main__":
    main()
