"""Tests of the traffic proposal and its activation. No recording is required."""
import math
import pickle
import unittest
import numpy as np
import actor_clearance as A
import actor_clearance_check as C
import play


class Traffic(unittest.TestCase):
    def setUp(self):
        self.specs=play.Stage({},[],True,key='daily_round 0').actors.specs

    def test_interior_collision(self):
        # Both endpoints are separated. The closest point falls at 1/3.
        rel=np.array([[-1.,.04],[2.,.04]])
        self.assertAlmostEqual(C.closest(rel),.04,places=13)
        rel=np.array([[.4,.3],[.4,.3]])
        self.assertAlmostEqual(C.closest(rel),.5,places=13)

    def test_ball_box(self):
        t=np.array([1.,2.])
        vehicle=np.zeros((2,2))
        def gap(a,b):
            return C.car_ball(t,vehicle,np.array([a,b]),.1)
        self.assertAlmostEqual(gap([0.,2.5,.4],[0.,3.,.4])['lower'],.2)
        self.assertAlmostEqual(gap([1.2,2.6,.4],[1.2,2.6,.4])['lower'],.4)
        hit=gap([-2.,0.,.4],[2.,0.,.4])
        self.assertLess(hit['lower'],0.)
        self.assertGreater(hit['minimum_sample'],0.)

    def test_rounded_path(self):
        p,s,k=A.rounded([(0.,0.),(2.,0.),(2.,2.)],.75)
        self.assertTrue(np.all(np.diff(s)>0.))
        self.assertAlmostEqual(s[-1],2.5+.75*math.pi/2,delta=4.e-6)
        np.testing.assert_allclose(np.linalg.norm(p[1:-1]-[1.25,.75],axis=1),.75,atol=1.e-10)
        self.assertAlmostEqual(k[1],s[-1]/2.)

    def test_aisle_both_ways(self):
        for dt in (.01,.02,.05):
            for direction in (1,-1):
                for lag in (0.,5.,6.,7.):
                    w=A.Walker(self.specs[3])
                    w.sign=direction
                    if direction<0:
                        w.s=w.end
                    w.pause=0.
                    old=w.position()
                    for i in range(round(50/dt)):
                        blocked=lag<=i*dt<lag+12.
                        robot=[14.,2.] if blocked else [22.,4.]
                        v=w.speed
                        pt=w.step(dt,robot,[17.3,-10.9])
                        self.assertLessEqual(abs(w.speed-v),1.2*dt+1.e-9)
                        self.assertLessEqual(math.dist(old,pt),w.vmax*dt+1.e-9)
                        old=pt
                        if w.trips:
                            break
                    self.assertEqual(w.trips,1)
                    self.assertAlmostEqual(w.s,w.end if direction==1 else 0.,places=7)

    def test_priority_and_release(self):
        for actor,close,far in ((2,[17.7,-10.6],[18.,9.2]),(3,[10.5,-3.2],[17.3,-10.9])):
            w=A.Walker(self.specs[actor])
            if actor==2:
                w.sign=-1
                w.s=w.end
            for _ in range(1600):
                w.step(.02,[22.,15.],close)
            self.assertEqual(w.trips,0)
            self.assertAlmostEqual(w.speed,0.,delta=1.e-8)
            self.assertAlmostEqual(w.s,w.stops[1 if actor==2 else -2],delta=1.e-6)
            for _ in range(400):
                w.step(.02,[22.,15.],far)
            self.assertEqual(w.trips,1)

    def test_crossing_priority(self):
        driver=play.Actors([self.specs[8]],key='daily_round 0')
        driver.specs[0]['path'][1][1]=-5.
        driver.enter('car',v=np.array([0.,6.]))
        v=[6.]
        for k in range(1250):
            driver.step(.02,np.array([4.,-18.] if k<500 else [15.,1.]))
            o=driver.dyn[0]
            v.append(o['v'][1])
            if k==499:
                self.assertEqual(v[-1],0.)
                self.assertLessEqual(o['p'][1]+play.CAR[1],-21.8)
        self.assertLessEqual(max(np.diff(v)),1.5*.02+1.e-10)
        self.assertGreaterEqual(min(np.diff(v)),-3.*.02-1.e-10)
        self.assertEqual(v[-1],0.)
        self.assertAlmostEqual(o['p'][1],-5.,delta=.02)


class ActiveStage(unittest.TestCase):
    def setUp(self):
        self.stage=play.Stage({},[],True,key='daily_round 0')
        self.actors=self.stage.actors

    def test_opt_in_and_serialization(self):
        a=self.actors
        self.assertFalse(hasattr(a,'aisle_routes'))
        self.assertEqual(a.specs[8]['path'][1][1],-2.)
        self.assertEqual(self.stage.log,[])
        event=self.stage.enable_actor_clearance()
        self.assertEqual(a.specs[8]['path'][1][1],-5.)
        self.assertEqual(event['car_target_y'],-5.)
        robot=np.array([14.5,2.])
        for _ in range(225):
            a.step(.02,robot)
        copy=pickle.loads(pickle.dumps(self.stage))
        self.assertIs(copy.actors.aisle_event,copy.enable_actor_clearance(4.5))
        self.assertEqual(len(copy.log),1)
        for _ in range(100):
            np.testing.assert_array_equal(a.step(.02,robot),copy.actors.step(.02,robot))

    def test_join_current_state(self):
        # A walker on a reversed leg, the other slightly off the new
        # fillet, with a car that has already come to rest.
        a=self.actors
        a.specs[3]['path']=a.specs[3]['path'][::-1]
        a.dyn[3].update(p=np.array([10.619,-3.216]),wait=.64)
        a.dyn[2].update(p=np.array([15.968,-2.107]),v=np.array([-1.144,.114]),wait=0.)
        a.enter('car',p=np.array([-.7,-2.00961]))
        before=np.array([o['p'] for o in a.dyn])
        v=a.dyn[2]['v'].copy()
        event=self.stage.enable_actor_clearance(400.)
        self.assertEqual(event['car_target_y'],-2.)
        np.testing.assert_array_equal(before,[o['p'] for o in a.dyn])
        self.assertEqual(a.aisle_routes['person3'].sign,-1)
        for i in (2,3):
            np.testing.assert_allclose(a.aisle_routes['person'+str(i)].position(),before[i])
        robot=np.array([14.6,2.])
        a.step(.02,robot)
        np.testing.assert_allclose(a.dyn[2]['v'],v,atol=.03)
        np.testing.assert_allclose(a.dyn[3]['p'],before[3])
        for _ in range(400):
            self.assertLessEqual(np.linalg.norm(a.dyn[2]['v']),a.specs[2]['v']+1e-10)
            a.step(.02,robot)
        self.assertIsNone(a.aisle_routes['person2'].join)
        np.testing.assert_allclose(a.dyn[8]['p'],before[8])
        np.testing.assert_allclose(a.dyn[3]['v'],0.,atol=1.e-6)
        self.assertGreater(a.dyn[3]['p'][1],0.)
        self.assertLess(a.dyn[3]['p'][1],.2)

    def test_robot_moves_through_aisle(self):
        # A short coupled kinematic test. The robot slows down with a
        # pedestrian ahead, and walkers receive just its current position.
        a=self.actors
        self.stage.enable_actor_clearance()
        a.body=math.pi,True
        robot=np.array([16.,1.98])
        wait=0.
        sep=math.inf
        for _ in range(1400):
            people=np.array([o['p'] for s,o in zip(a.specs,a.dyn)
                             if s['kind']=='person' and o['here']])
            sep=min(sep,np.linalg.norm(people-robot,axis=1).min())
            ahead=people[(people[:,0]<robot[0])&(abs(people[:,1]-robot[1])<.9)]
            clear=min([robot[0]-x for x,y in ahead]+[10.])
            speed=min(.32,max(0.,clear-1.1))
            a.step(.02,robot)
            robot[0]=max(10.9,robot[0]-.02*speed)
            o=a.find('person3')
            if 4.3<o['p'][1]<4.7 and np.linalg.norm(o['v'])<1.e-6:
                wait+=.02
        self.assertGreater(wait,2.)
        self.assertEqual(robot[0],10.9)
        self.assertGreater(sep,.9)
        self.assertLess(a.find('person3')['p'][1],0.)

    def test_defensive_halt(self):
        self.stage.enable_actor_clearance()
        a=self.actors
        # An obstacle appears immediately in front of a walker off the
        # priority zones. Emergency stop must preserve the position.
        w=a.aisle_routes['person3']
        w.pause=0.
        p=w.position()
        a.step(.02,p+np.array([0.,-.35]))
        np.testing.assert_array_equal(w.position(),p)
        self.assertEqual(a.aisle_halts['person3'],1)
        self.assertEqual(self.stage.log[0]['emergency_hold_steps']['person3'],1)


if __name__=='__main__':
    unittest.main()
