"""Experimental light seam feed, extended stroke. CAD in mm. No hardware evidence.

Machine coordinates before placement: X radial, Y outward, Z tangential.
The ribbon and its slider are a laminated purchased outline. Contact shapes
represent the installed, preloaded state. See LED_FLEX.md for the stack
and acceptance tests. The rolling interface still requires a bench test.
"""
from base import *

OUTLETS = {"L": -24., "R": 197.8}
FEED_X = 223.5
PEG = 219.55
PIN_RADIUS, SLOT_RADIUS = .35, .40
STOP = (-.40, 1.24)
PLAY = SLOT_RADIUS - PIN_RADIUS
SLOT = PEG + PLAY - STOP[1], PEG - PLAY - STOP[0]
STRAP_FREE, STRAP_INSTALLED = 2.55, 3.68
STRAP_WIDTH, STRAP_THICK = .50, .15
TAB_START, BOND = 217., .80
ANCHOR = TAB_START - STRAP_INSTALLED
CASE_START = ANCHOR - BOND - .60
WIPE = (218.1, 220.7)


def _bar(x0, x1, y0, y1, z, width):
    return box(x0, x1, y0, y1, z - width/2, z + width/2)


def _pin(x, z, r, a, b):
    return cyl(r, (x, a, z), (x, b, z))


def _strip(side, x0, x1, lo, hi, width):
    """Layer between two heights relative to the 60 mm web face.
    The rear layers descend 2 mm on the plate side of the ramp.
    """
    if side == "L":
        return _bar(x0, x1, 60+lo, 60+hi, 0., width)
    return (cq.Workplane("XY", origin=(0, 0, -width/2))
            .moveTo(x0, 58+lo).lineTo(244, 58+lo)
            .bezier([(248,58+lo), (250,60+lo), (254,60+lo)], includeCurrent=True)
            .lineTo(x1,60+lo).lineTo(x1,60+hi).lineTo(254,60+hi)
            .bezier([(250,60+hi), (248,58+hi), (244,58+hi)], includeCurrent=True)
            .lineTo(x0,58+hi).close().extrude(width).val())


def _hand(side, s):
    """Put the contact springs on opposite sides in the two cartridges."""
    return s if side == "L" else s.mirror("XZ", (0,58.85,0))


def _contact(side, sign):
    """One insert-moulded leadframe. Solderless spring, formed bus and feed pin."""
    v = .35*sign
    w = 1.75*sign
    arc = (cq.Workplane("XY", origin=(0,0,v-.15))
           .moveTo(214.2,59.30).lineTo(215.8,59.30)
           .lineTo(219.55,59.56).threePointArc((219.8,59.66),(220.05,59.56))
           .lineTo(220.05,59.71).threePointArc((219.8,59.81),(219.55,59.71))
           .lineTo(215.8,59.45).lineTo(214.2,59.45).close().extrude(.30).val())
    bar = _bar(214.40,214.80,58.08,59.35,v,.30)
    bend = _bar(214.4,214.8,58.,58.15,(v+w)/2,1.7)
    track = _bar(214.40,223.60,58.,58.15,w,.30)
    pad = _pin(FEED_X,w,.38,58.,58.15)
    bus = _hand(side, arc.fuse(bar,bend,track,pad).clean())
    return solid(bus.fuse(_pin(FEED_X,w,.25,58.10 if side=="L" else 59.60,69.)).clean())


def local(side, slide=0.):
    """Installed station with optional slider displacement for fit tests only.

    The test pose changes the amount of ribbon passed through the guide.
    It does not impose a fictitious tensile strain in the moving tail.
    """
    import body as B
    if not STOP[0] <= slide <= STOP[1]:
        raise ValueError("outside mechanical travel")
    q = {}
    cut = []
    # Bond the 70 micron closure film to the two 0.20 mm lands
    # only after seating the lead in the open channel.
    race = _strip(side,225.,282.7,-.23,0.,2.)
    q["flex_guide_cap"] = _strip(side,225.,282.7,-.30,-.23,2.)
    void = _strip(side,224.9,282.8,-.23,-.07,1.60)
    q["flex_guide"] = solid(race.cut(void).clean())
    if side == "R":
        # Cast against the actual printed ramp, stopping before a feather edge.
        backing = B.rot_y(B.rear_backing(),OUTLETS[side])
        shim = _strip(side,228.,255.,0.,2.1,2.).intersect(
            _bar(229.,252.,57.9,60.,0.,2.2)).cut(backing)
        q["flex_saddle"] = solid(shim.clean())
    tip = _bar(283.,284.7,59.89,60.,0.,1.50)
    film = _strip(side,220.4+slide,284.7,-.19,-.11,1.50)
    tab = _bar(TAB_START,221.4,59.81,59.89,0.,5.6)
    carrier = _bar(CASE_START,225.,57.70,59.94,0.,7.)
    pocket = _bar(CASE_START+.35,222.9,58.65,60.,0.,5.90)
    mouth = _bar(222.8,225.1,59.77,60.,0.,1.60)
    carrier = carrier.cut(pocket,mouth)
    for i, sign in enumerate((-1,1)):
        z, e, w = 1.85*sign, 2.25*sign, 1.75*sign
        # Reinforcement stays off the wipe tracks. The pins set the stops, the throat guides the ribbon.
        slot = _bar(*SLOT,59.5,60.,z,2*SLOT_RADIUS).fuse(
            *[_pin(x,z,SLOT_RADIUS,59.5,60.) for x in SLOT])
        tab = tab.fuse(_bar(TAB_START,221.4,59.61,59.81,z,1.80)).cut(slot)
        carrier = carrier.fuse(_pin(PEG,z,PIN_RADIUS,58.5,59.94),
                               _bar(ANCHOR-BOND-.15,ANCHOR,58.5,59.46,e,.65))
        q[f"flex_return{i}"] = _hand(side,_bar(ANCHOR-BOND,TAB_START+BOND+slide,59.46,59.46+STRAP_THICK,e,STRAP_WIDTH))
        q[f"flex_contact{i}"] = _contact(side,sign)
        q[f"flex_ferrule{i}"] = tube(.25,.60,(FEED_X,60.,w),(FEED_X,65.,w))
        cut.append(_pin(FEED_X,w,.60,59.,66.))
    tab = _hand(side,tab.translate(Vector(slide,0,0)))
    q["led_lead"] = solid(film.fuse(tab,tip).clean())
    # The 60 um lid laminate includes the fixing film on L. Separate to permit assembly.
    q["flex_cover"] = _hand(side,_bar(CASE_START,225.,59.94,60.,0.,7.).fuse(
        _bar(218.6,220.95,59.89,59.95,0.,1.45)))
    leadframe = [q[f"flex_contact{i}"] for i in range(2)]
    q["flex_clamp"] = solid(_hand(side,carrier).cut(*leadframe).clean())
    q["flex_cover"] = solid(q["flex_cover"].cut(*leadframe).clean())
    q["led_plug"] = solid(_bar(221.,226.,65.,70.5,0.,5.70).cut(*leadframe).clean())
    for name,p in q.items():
        if not p.isValid() or len(p.Solids())!=1:
            raise ValueError(f"{side}: invalid or split {name}")
    return q,cut


def place(side,shape):
    import body as B
    p = B.rot_y(shape,-OUTLETS[side])
    return p if side=="L" else B.c2(p)


# (material, process, finish, kg/mm³ estimate, render)
BUILD = {
    "flex_guide_cap": ("PI/FEP", "preform, bond to channel lands", "low friction liner", 1.65e-6, "nylon"),
    "flex_guide": ("PI/FEP laminate", "form open channel", "low friction bore", 1.65e-6, "nylon"),
    "flex_saddle": ("soft PU", "cast to rear rim", "primer", 1.2e-6, "rubber"),
    "flex_clamp": ("LCP", "insert mould around leadframes", "as moulded", 1.45e-6, "nylon"),
    "flex_cover": ("PI and fluoropolymer", "laminate cap and wear pad", "bonding film", 1.6e-6, "nylon"),
    "flex_return": ("silicone", "die cut and bond", "silicone primer", 1.1e-6, "rubber"),
    "flex_contact": ("spring copper alloy", "stamp, form, weld pin", "hard gold over nickel", 8.6e-6, "brass"),
    "flex_ferrule": ("PEEK", "turn and pot around pin", "adhesive lined", 1.3e-6, "nylon"),
    "led_lead": ("rolled copper in PI", "laminate with slider wings", "selective hard gold", 2.6e-6, "orange"),
    "led_plug": ("PA and plated sockets", "overmould pigtail socket", "keyed by fixture", 2.4e-6, "nylon"),
}


def moulded(parts):
    """External envelope of the cartridge after moulding around both buses.

    Retain the three internal material regions in local() for tooling and
    electrical tests. Only the single insert moulding is handled by assembly.
    """
    poly = parts["flex_clamp"]
    metal = [parts["flex_contact"+i] for i in ("0","1")]
    outer = solid(poly.fuse(*metal).clean())
    if not outer.isValid() or len(outer.Solids()) != 1:
        raise ValueError("invalid insert moulding")
    copper = sum(p.Volume() for p in metal)
    if abs(outer.Volume() - poly.Volume() - copper) > 1e-5:
        raise ValueError("moulding changed occupied volume")
    mass = poly.Volume()*BUILD["flex_clamp"][3] + copper*BUILD["flex_contact"][3]
    return outer, mass


def harness(k):
    for side in OUTLETS:
        suffix = "_" + side
        rim = "plate_rim" + suffix + ("0" if side=="L" else "4")
        q, cutters = local(side)
        k.cut.setdefault("plate"+suffix, []).extend(place(side,c) for c in cutters)
        q["flex_clamp"], moulded_mass = moulded(q)
        for key,p in q.items():
            if key.startswith("flex_contact"):
                continue
            material, process, finish, density, render = BUILD[key.rstrip("01")]
            mass = moulded_mass if key == "flex_clamp" else p.Volume()*density
            if key == "flex_clamp":
                material = "LCP with two insulated spring copper leadframes"
            k.add(key+suffix, place(side,p), render=render, mass=mass,
                  material=material, process=process, finish=finish, price=None,
                  note="experimental feed, mass estimated, quotation required, see LED_FLEX.md")

        def join(a,b,how):
            k.link(a+suffix,b+suffix,how)

        join("flex_guide_cap","flex_guide","bonded to lands after placing the ribbon")
        join("flex_clamp","led_plug","two pins in sockets")
        join("led_lead","led_line","bonded to dedicated inward-facing pads")
        join("led_lead","flex_clamp","two captive pins and slots")
        join("flex_cover","flex_clamp","sealed over slider and staked to pins")
        join("flex_cover" if side=="L" else "flex_clamp","plate","bonded on inner face")
        k.link("flex_guide"+suffix, rim, "bonding film, floating at plate joint")
        if side=="R":
            k.link("flex_saddle"+suffix, rim, "cast against PA12")
            join("flex_saddle","flex_guide","bonding film")
        for i in ("0","1"):
            join("flex_return"+i,"flex_clamp","bonded to anchor")
            join("flex_return"+i,"led_lead","bonded to reinforced wing")
            join("flex_ferrule"+i,"plate","insulating sleeve bonded in bore")
