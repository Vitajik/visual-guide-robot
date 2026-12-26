import math
import unittest
from visual_guide.control import Controller,Target,Scan, target_from_box, summarize_scan, wrap


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.c=Controller()
        self.t=Target(0,3.0,.95)
        self.scan=Scan()

    def step(self,target=None,scan=None,yaw=0,now=0,ready=True):
        return self.c.step(target,scan or self.scan,yaw,now,.1,ready)

    def test_confidence(self):
        self.assertIsNone(target_from_box((200,50,400,400),640,480,.5))

    def test_center_and_distance(self):
        t=target_from_box((250,80,390,400),640,480,.9)
        self.assertAlmostEqual(t.bearing,0,places=5)
        self.assertAlmostEqual(t.distance,1.7,places=4)
        self.assertGreater(target_from_box((50,80,190,400),640,480,.9).bearing,0)

    def test_follow(self):
        cmd=self.step(self.t)
        self.assertEqual(cmd.state,'FOLLOW')
        self.assertGreater(cmd.v,0)
        self.assertLessEqual(cmd.v,.055001)

    def test_smooth_turn(self):
        cmd=self.step(Target(.3,4,.9))
        self.assertGreater(cmd.w,0)
        self.assertLessEqual(cmd.w,.180001)
        cmd=self.step(Target(-.3,4,.9),now=.1)
        self.assertLessEqual(cmd.w,.18)

    def test_near_target_stops(self):
        self.step(self.t)
        cmd=self.step(Target(0,1.3,.9),now=.1)
        self.assertEqual((cmd.v,cmd.w,cmd.state),(0,0,'HOLD'))

    def test_avoid(self):
        cmd=self.step(self.t,Scan(.7,1.8,.7,.7))
        self.assertEqual(cmd.state,'AVOID')
        self.assertGreater(cmd.w,0)
        self.assertEqual(self.c.avoid_direction,1)

    def test_emergency(self):
        for i in range(10): self.step(self.t,now=i*.1)
        cmd=self.step(self.t,Scan(.45,1.8,.7,.45),now=1)
        self.assertEqual(cmd.v,0)

    def test_right_avoid(self):
        cmd=self.step(self.t,Scan(.8,.8,2,.8))
        self.assertLess(cmd.w,0)

    def test_lost_stop_then_search(self):
        self.step(self.t)
        cmd=self.step(None,now=.1)
        self.assertEqual((cmd.state,cmd.v,cmd.w),('LOST_STOP',0,0))
        cmd=self.step(None,now=.7)
        self.assertEqual(cmd.state,'SEARCH')
        self.assertEqual(cmd.v,0)
        self.assertGreater(cmd.w,0)

    def test_reacquire(self):
        self.step(None,now=0)
        self.step(None,now=.6)
        cmd=self.step(self.t,now=.7)
        self.assertEqual(cmd.state,'FOLLOW')
        self.assertEqual(self.c.search_angle,0)

    def test_full_rotation_actual_odometry(self):
        self.step(None,yaw=3.0,now=0)
        self.step(None,yaw=3.0,now=.5)
        for i in range(1,63):
            cmd=self.step(None,yaw=wrap(3.0+i*.1),now=.5+i*.1)
            self.assertEqual(cmd.state,'SEARCH')
        cmd=self.step(None,yaw=wrap(3.0+6.3),now=6.9)
        self.assertEqual(cmd.state,'ERROR')
        self.assertIn('360',cmd.error)
        self.assertEqual((cmd.v,cmd.w),(0,0))
        self.assertEqual(self.step(self.t,now=7).state,'ERROR')
        self.c.reset()
        self.assertEqual(self.step(self.t,now=7.1).state,'FOLLOW')

    def test_reverse_search(self):
        self.step(Target(-.3,3,.9))
        self.step(None,now=.1,yaw=-3)
        self.step(None,now=.7,yaw=-3)
        for i in range(1,64):
            cmd=self.step(None,now=.7+i*.1,yaw=wrap(-3-i*.1))
        self.assertEqual(cmd.state,'ERROR')

    def test_missing_sensor(self):
        self.step(self.t)
        cmd=self.step(self.t,now=.1,ready=False)
        self.assertEqual((cmd.state,cmd.v,cmd.w),('WAIT_SENSORS',0,0))

    def test_blocked_search(self):
        self.step(None)
        cmd=self.step(None,scan=Scan(.5,.2,2,.2),now=.6)
        self.assertIn('SEARCH_BLOCKED',cmd.error)

    def test_scan_geometry(self):
        scan=summarize_scan([float('inf')]*180+[.75]+[float('inf')]*179,-math.pi,math.pi/180)
        self.assertAlmostEqual(scan.front,.75)
        self.assertAlmostEqual(scan.all_min,.75)
        self.assertIsNone(summarize_scan([float('nan')]*360,-math.pi,math.pi/180))

    def test_avoidance_timeout(self):
        self.step(self.t,Scan(.7,1.8,.7,.7),now=0)
        cmd=self.step(self.t,Scan(.7,1.8,.7,.7),now=12.1)
        self.assertIn('AVOID_TIMEOUT',cmd.error)


if __name__=='__main__': unittest.main()
