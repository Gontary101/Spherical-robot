"""Compare geometry only. The wheel loads must subsequently be recomputed."""
import math
import body as B
from plate_trim import Trim


def main():
    t=Trim(B.R_PLATE)
    print("transition", t.start,t.mid,t.end,"radius",t.h)
    trim=B.side_plate(t)
    print("candidate",trim.isValid(),len(trim.Solids()),trim.Volume())
    assert trim.isValid() and len(trim.Solids())==1
    stock=B.side_plate()
    print("stock",stock.isValid(),stock.Volume())
    assert stock.isValid()
    gained = trim.cut(stock).Volume()
    print("added volume",gained)
    assert abs(gained)<.001
    removed=stock.cut(trim)
    print("removed volume",removed.Volume(),"solids",len(removed.Solids()))
    print("volume balance",removed.Volume()+trim.Volume()-stock.Volume())
    print("bottom width",*[2*math.sqrt(r*r-B.S.BELLY_Z**2) for r in [B.R_PLATE,t.inner]])
    print("angle, missing pre-drill metal in R6 mm land, removed metal to R6 land")
    for a in B.RIM_AT_PLATE:
        land=B.at_polar(a,B.R_SCREW,6.,B.YP+B.T_WEB+.1,B.YO)
        missing=land.cut(trim).Volume()
        gap=removed.distance(land)
        print(a,missing,gap)
        assert abs(missing)<1e-5 and gap>0.
    print("M3 countersink radius including machining allowance", B.kernel.FHCS[3][0]/2+.2)
    print('done')
if __name__=="__main__":
    main()
