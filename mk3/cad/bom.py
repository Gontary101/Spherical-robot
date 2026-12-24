"""
Bill of materials from a fresh build -> mk3/out/bom.csv (every line) and mk3/out/bom.md (totals, what they rest on, ten most expensive items, open prices).

    python mk3/cad/bom.py

What a price rests on is written beside it: "vendor" (read on the page or in the list that `url` / `source` names), "unchecked" (bought part whose price or type nobody
has looked up yet), "estimate" (made part: no quotation yet; fasteners and wire: usual price in small packs). Prices are for one robot, without shipping, tax, tools or
what is left over of a pack. Parts of a bought item that are drawn on their own cost 0 and belong to that item.
"""
import csv
import re

from assemble import build, masses
from base import *
from stamp import commit

GOAL = 5000.0
PACK = {"insert": .15, "pem": .45, "washer": .05, "nut": .10, "dowel": .40}                          # US$ each, small packs
# hub, shaft, snout (two each). Bar 7075-T651, 5 in: US$ 40.82 per inch (speedymetals.com, read 2026-12-22), by weight for the 95 mm bar of the shaft;
# setup 50 ... 150 per piece, 35 ... 85 per hour (jiga.io, custom-cnc-machining-costs-2026); hours are our guess: hub and shaft 1.5 ... 3, snout 1 ... 2
TURNED = (1780, 3460)
BAR = ("The six large turned 7075 pieces (hub, shaft, snout) are certainly too low: the bar for one hub alone costs about US$ 230 at a retailer (speedymetals.com). "
       f"With usual shop rates they come to US$ {TURNED[0]} ... {TURNED[1]} together instead of {{:.0f}}, and the priced subtotal to US$ {{:.0f}} ... {{:.0f}}.")
KIND = {"cots": "bought", "custom": "made", "consumable": "wire, tape, glue", "fastener": "fasteners"}


def stem(p):
    if p.kind == "fastener":
        s = p.spec
        t = s.get("type", "?")
        if t == "screw":
            return f"{s['std']} M{s['d']:g} x {s['L']:g} {s['grade']} ({s['head']})"
        return s.get("pn") or f"{t} {s.get('std', '')} {s.get('d', s.get('D', ''))}" + (f" x {s['L']}" if s.get("L") else "")
    if p.kind in ("cots", "consumable") and p.spec.get("pn"):
        return p.spec["pn"]
    return re.sub(r"\d+$", "", re.sub(r"(_(L|R|F|FL|FR|RL|RR|\d+)\d*)+$", "", p.name))                 # shell0_L ... shell9_R: one line


def price(p):
    if p.kind != "fastener":
        return p.spec.get("price")
    s = p.spec
    if s.get("type") == "screw":
        return round(.05 + .004 * s["L"] * (s["d"] / 4) ** 2 + (.10 if s["grade"] == "10.9" else 0), 2)
    return next((v for k, v in PACK.items() if k in (s.get("type", "") + stem(p)).lower()), .30)


def basis(p):
    if p.kind == "cots":
        return "vendor" if p.spec.get("verified") and (p.spec.get("url") or p.spec.get("source")) else "unchecked"
    return "estimate"


def lines(parts, mp):
    rows = {}
    for p in parts:
        c = price(p)
        r = rows.setdefault((p.kind, stem(p), c), dict(kind=p.kind, item=stem(p), qty=0, mass=0.0, price=c, total=0.0, basis=basis(p), names=[], spec=p.spec, rho=p.rho))
        n = p.spec.get("qty", 1)
        r["qty"] += n
        r["mass"] += mp[p.name]["mass"]
        r["total"] += (c or 0.0) * n
        r["names"].append(p.name)
        if "also" in p.spec:                                        # a pack bought for this part, not drawn on its own: once for the robot
            s = p.spec["also"]
            rows["also", s["pn"]] = dict(kind="cots", item=s["pn"], qty=1, mass=0.0, price=s["price"], total=s["price"], basis="vendor" if s["verified"] else "unchecked", names=[f"for {stem(p)}"], spec=s, rho=None)
    return sorted((r for r in rows.values() if r["qty"]), key=lambda r: (list(KIND).index(r["kind"]), -r["total"], r["item"]))


def main():
    parts, joints, _ = build(verbose=False)
    mp, _, robot = masses(parts)
    R = lines(parts, mp)
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "bom.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["kind", "item", "qty", "mass kg", "unit price USD", "total USD", "price is", "material", "process", "supplier", "url", "source", "parts"])
        for r in R:
            s = r["spec"]
            w.writerow([KIND[r["kind"]], r["item"], r["qty"], round(r["mass"], 4), "" if r["price"] is None else r["price"], round(r["total"], 2), r["basis"] if r["price"] is not None else "MISSING",
                        s.get("material", r["rho"] or ""), s.get("process", ""), s.get("supplier", ""), s.get("url", ""), s.get("source", ""), " ".join(r["names"][:8]) + (" ..." if len(r["names"]) > 8 else "")])
    total = sum(r["total"] for r in R)
    by = lambda k, v: [r for r in R if r[k] == v]
    money = lambda q: sum(r["total"] for r in q)
    turned = money(r for r in R if r["item"] in ("hub", "shaft", "snout"))
    top = sorted(R, key=lambda r: -r["total"])[:10]
    who = lambda r: r["spec"].get("supplier") or r["spec"].get("process", "")
    miss = [r["item"] for r in R if r["price"] is None]
    status = "missed" if total > GOAL else "open pending quotations" if miss else "met"
    label = "Priced subtotal" if miss else "Total"
    T = [f"# Parts and cost, {commit()}", "",
         f"**{label} US$ {total:.0f}** for one robot of {robot['mass']:.3f} kg. Bought parts US$ {money(by('kind', 'cots')):.0f}. "
         f"Goal of US$ {GOAL:.0f} {status}. Excludes shipping, tax, tools and work.", "",
         *([f"Excluded pending quotations for {', '.join(miss)}.", ""] if miss else []),
         "| | pieces | different | US$ | of it read at a vendor | unchecked | estimate |", "|---|---|---|---|---|---|---|"]
    for k, n in KIND.items():
        q = by("kind", k)
        T.append(f"| {n} | {sum(r['qty'] for r in q)} | {len(q)} | {money(q):.0f} | " + " | ".join(f"{money([r for r in q if r['basis'] == b]):.0f}" for b in ("vendor", "unchecked", "estimate")) + " |")
    T += [f"| **all** | {sum(r['qty'] for r in R)} | {len(R)} | **{total:.0f}** | " + " | ".join(f"{money(by('basis', b)):.0f}" for b in ("vendor", "unchecked", "estimate")) + " |", "",
          "## Ten most expensive items", "", "| item | qty | each | US$ | price is | supplier or process |", "|---|---|---|---|---|---|"]
    T += [f"| {r['item']} | {r['qty']} | {r['price']:.2f} | {r['total']:.0f} | {r['basis']} | {who(r)} |" for r in top]
    T += ["", f"Together US$ {money(top):.0f}, {100 * money(top) / total:.0f} % of the total.", "", "## Bought parts with an unchecked price or type", ""]
    T += [f"- {r['item']}: {r['qty']} x US$ {r['price']:.2f} ({who(r) or 'no supplier'})" for r in by("basis", "unchecked") if r["price"]] or ["none"]
    T += ["", "## What the prices rest on", "",
          f"- **Made parts, US$ {money(by('kind', 'custom')):.0f}: estimates for single pieces. No workshop has quoted them; real quotations may well be higher.** " + BAR.format(turned, *(round(total - turned + t, -2) for t in TURNED)),
          "- Vendor: the page or list was read when the part was chosen (url and source in bom.csv); prices change.",
          "- Unchecked: usual price of such a part, type or price not looked up.",
          "- Fasteners, wire, tape: usual prices in small packs."]
    T += ["", f"Items without any price: {', '.join(miss) or 'none'}. Every line with its parts: bom.csv.", ""]
    open(os.path.join(OUT, "bom.md"), "w").write("\n".join(T))
    print("\n".join(T))


if __name__ == "__main__":
    main()
