import math
import unittest

from ball_auto_approach.collection import Collection


class CollectionTest(unittest.TestCase):
    def cycle(self, pose, target, direct):
        p = Collection()
        p.pose, p.state = pose, 'empty'
        p.request(*target)
        stages = set()
        for _ in range(2000):
            stages.add(p.stage)
            if p.stage == 'SUCTION' and p.vacuum_cmd:
                p.state = 'holding'
            if p.stage == 'DROP':
                p.state = 'delivered'
            if p.stage in ('DROP', 'TRANSFER'):
                p.since -= 1.1
            vx, vy, w = p.tick()
            if direct:
                self.assertEqual(w, 0.)
            if p.stage == 'APPROACH' and vx:
                self.assertLess(vx, 0.)
                self.assertEqual(vy, 0.)
            x, y, a = p.pose
            c, s = math.cos(a), math.sin(a)
            if p.stage == 'SUCTION':
                self.assertLess(math.hypot(x-.200623*c+.047*s-target[0],
                                           y-.200623*s-.047*c-target[1]), .012)
            p.pose = x+.05*(vx*c-vy*s), y+.05*(vx*s+vy*c), a+.05*w
            p.joints = {'supply': p.height, 'reach': p.reach}
            if not p.busy:
                break
        self.assertEqual(p.stage, 'DONE')
        self.assertTrue({'SUCTION', 'RAISE', 'TRANSFER', 'DROP', 'STOW'} <= stages)
        self.assertEqual('TURN' in stages, not direct)
        self.assertFalse(p.vacuum_cmd)

    def test_near_camp(self):
        self.cycle((-2.10821, -.28803, .04949), (-2.41162, -.60043), True)

    def test_start_zone(self):
        self.cycle((-3.112, 0., math.pi), (-2.41, .30), False)

    def test_close_ball(self):
        p = Collection()
        p.pose, p.state = (-2.14, 0., 0.), 'empty'
        p.request(-2.38, .2)
        self.assertFalse(p.busy)
        self.assertEqual(p.stage, 'TOO_CLOSE')
