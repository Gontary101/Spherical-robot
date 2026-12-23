"""Small integration fixture for optional probe using real loaded wheel and synthetic tetrahedra."""
import numpy as np
from test_plate_trim import side


def run(H,case):
    from probe_trim import check_wheel
    # Node [r,64.8,0] after rotation to -45 degrees nearly shares y with the corner.
    c=2**-.5
    for radius,expected in [(246.,2),(244.5,0)]:
        print("synthetic tetrahedron at radius",radius,"against archived loaded wheel")
        x=side(radius,64.8)@np.array([[c,0.,-c],[0.,1.,0.],[c,0.,c]])
        assert check_wheel(H,case,x,np.arange(10)[None,:])==expected
