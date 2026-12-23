"""Red-side collection planner ported from simulation supply_auto. SI units."""
from math import asin, atan2, cos, sin, hypot, pi
from time import monotonic

# Red-side world coordinates, metres. Include the open front jaws in the sweep.
CAMP_X = -1.713
TRANSFER_HEIGHT = .415  # 420 mm measured stroke, reserve 5 mm at the top
TURN_RADIUS = hypot(.480, .227) + .1475 + .065
STAGING_X = CAMP_X - TURN_RADIUS - .025
DROP_POSE = (-2.143, .047, 0.)


def turn_site(x, y):
    if hypot(x-CAMP_X, y) < TURN_RADIUS + .02:
        x = min(x, STAGING_X)
    return max(x, -3.07), y


def segment_distance(start, end, x, y):
    dx, dy = end[0]-start[0], end[1]-start[1]
    t = ((x-start[0])*dx + (y-start[1])*dy) / max(1e-9, dx*dx+dy*dy)
    t = min(1., max(0., t))
    return hypot(start[0]+t*dx-x, start[1]+t*dy-y)


def passes_camp(start, end):
    return segment_distance(start, end, CAMP_X, 0.) < hypot(.265,.25)+.1475+.03


class Collection:
    def __init__(self):
        self.busy = False
        self.stage = 'IDLE'
        self.state = 'unknown'
        self.joints = {}
        self.vacuum_cmd = None
        self.manual_confirmation = False

    def request(self, x, y):
        if self.busy or self.state != 'empty':
            return
        self.vacuum_cmd = False
        rx,ry,yaw = self.pose
        self.direct = abs(atan2(sin(yaw),cos(yaw))) < .12 and rx < -1.96
        if self.direct:
            # Keep the chute facing camp. Work in robot axes so the ball
            # enters the rear slot even with a small initial heading error.
            c,s = cos(yaw),sin(yaw)
            depth = (rx-x)*c+(ry-y)*s
            gx,gy = x+.200623*c-.047*s, y+.200623*s+.047*c
            if not (-3.15 <= gx <= -1.98 and -3 < gy < 3):
                self.stage = 'OUTSIDE'
                return
            if depth < .31:
                self.stage = 'TOO_CLOSE'
                return
            self.goal = gx,gy,yaw
            self.align = gx+(depth-.200623)*c,gy+(depth-.200623)*s,yaw
            self.drop = CAMP_X-.43*c-.047*s, -.43*s+.047*c,yaw
            # Check the nearest point on the side-step against the rectangular base.
            front = (CAMP_X-rx)*c-ry*s
            side = -(CAMP_X-rx)*s-ry*c
            end_side = -(CAMP_X-self.align[0])*s-self.align[1]*c
            gap = min(abs(side),abs(end_side)) if side*end_side>0 else 0.
            offset = max(0.,.419-front) if gap < .403 else 0.
            if depth-offset < .306:
                self.stage = 'BLOCKED'
                return
            self.align = self.align[0]-offset*c,self.align[1]-offset*s,yaw
            self.busy = True
            self.enter('PAD_ALIGN')
            return
        tx,ty = turn_site(rx,ry)
        # Keep the selected ball outside the swept chassis until lined up.
        if segment_distance(self.pose, (tx,ty), x,y) < hypot(.265,.25)+.06:
            self.stage = 'TOO_CLOSE'
            return
        # Rear slot spans local y = [-112, 18] mm. Aim along its centre
        # at -47 mm from the actual turning site, not along the pad diagonal.
        angle = atan2(y-ty,x-tx)-pi-asin(.047/hypot(x-tx,y-ty))
        gx,gy = x+.200623*cos(angle)-.047*sin(angle), y+.200623*sin(angle)+.047*cos(angle)
        if not (-3.15 <= gx <= -1.98 and -3 < gy < 3 and rx < -1.96):
            self.stage = 'OUTSIDE'
            return
        self.turn = tx,ty,angle
        self.goal = gx,gy,angle
        if passes_camp(self.turn, self.goal):
            self.stage = 'BLOCKED'
            return
        self.busy = True
        self.enter('CLEAR')

    def enter(self, name):
        self.stage = name
        self.since = monotonic()

    def cancel(self, reason='STOP'):
        # Stop the base but retain suction until explicitly released.
        self.busy = False
        self.stage = reason

    def vacuum(self, state):
        self.vacuum_cmd = state

    def servo(self, goal, rotate=False):
        x,y,a = self.pose
        dx,dy = goal[0]-x,goal[1]-y
        da = atan2(sin(goal[2]-a),cos(goal[2]-a))
        dist = hypot(dx,dy)
        if rotate:
            if hypot(x-CAMP_X, y) < TURN_RADIUS:
                self.cancel('BLOCKED')
                return (0.,0.,0.)
            if abs(da) < .005:
                return None
            return 0., 0., max(-.49,min(.49,da*2.8))
        if dist < .005:
            return None
        gain = min(2.8,.23/max(.001,dist))
        return (gain*(cos(a)*dx+sin(a)*dy), gain*(-sin(a)*dx+cos(a)*dy),
                0.)

    def tick(self):
        zero = (0.,0.,0.)
        now = monotonic()
        elapsed = now-self.since
        if elapsed > 30:
            self.cancel('TIMEOUT')
            return zero
        stage = self.stage
        carrying = self.state == 'holding'
        if stage in ('RAISE','BACK','FACE','LINEUP','CARRY','RETURN','TRANSFER') and not carrying:
            self.cancel('LOST')
            return zero
        height = 0. if stage in ('LOWER','SUCTION','STOW','EXIT') else TRANSFER_HEIGHT
        reach = .280623 if stage in ('TRANSFER','DROP') else 0.
        self.height, self.reach = height, reach
        settled = abs(self.joints.get('supply',-1)-height)<.004 and abs(self.joints.get('reach',-1)-reach)<.004
        if stage in ('PAD_ALIGN','CLEAR','TURN','APPROACH','RETURN','BACK',
                     'FACE','LINEUP','CARRY','EXIT') and not settled:
            return zero
        if stage in ('PAD_ALIGN','RETURN'):
            speed = self.servo(self.align if stage=='PAD_ALIGN' else self.drop)
            if speed:
                return speed
            self.enter('APPROACH' if stage=='PAD_ALIGN' else 'TRANSFER')
        elif stage in ('CLEAR','BACK'):
            speed = self.servo(self.turn)
            if speed:
                return speed
            self.enter('TURN' if stage=='CLEAR' else 'FACE')
        elif stage in ('TURN','FACE'):
            speed = self.servo(self.turn, rotate=True)
            if speed:
                return speed
            self.enter('APPROACH' if stage=='TURN' else 'LINEUP')
        elif stage in ('LINEUP','EXIT'):
            speed = self.servo((STAGING_X, DROP_POSE[1], 0.))
            if speed:
                return speed
            if stage=='EXIT':
                self.cancel('DONE')
            else:
                self.enter('CARRY')
        elif stage in ('APPROACH','CARRY'):
            if stage=='CARRY' and (abs(self.pose[1]-DROP_POSE[1]) > .012 or
                                   abs(sin(self.pose[2]/2)) > .01):
                self.cancel('BLOCKED')
                return zero
            if stage=='APPROACH':
                x,y,a = self.pose
                dx,dy = self.goal[0]-x,self.goal[1]-y
                along = dx*cos(a)+dy*sin(a)
                cross = -dx*sin(a)+dy*cos(a)
                if abs(cross) > .012:
                    self.cancel('ALIGN_FAIL')
                    return zero
                if along < -.19 and abs(cross) > .002:
                    return (0., 3*cross, 0.)
                # Once the ball enters the wheel gap, only reverse.
                if along < -.005:
                    return (max(-.23,2.8*along), 0., 0.)
                speed = None
            else:
                speed = self.servo(DROP_POSE)
            if speed:
                return speed
            if settled:
                self.enter('LOWER' if stage=='APPROACH' else 'TRANSFER')
        elif stage=='LOWER' and settled:
            self.enter('SUCTION')
        elif stage=='SUCTION':
            self.vacuum(True)
            if carrying:
                self.enter('RAISE')
            elif elapsed > (15 if self.manual_confirmation else 2):
                self.vacuum(False)
                self.cancel('MISS')
        elif stage=='RAISE' and settled:
            self.turn = min(self.pose[0],STAGING_X),self.pose[1],0.
            self.enter('RETURN' if self.direct else 'BACK')
        elif stage=='TRANSFER' and settled and elapsed>1.:
            self.enter('DROP')
        elif stage=='DROP':
            self.vacuum(False)
            if self.state=='delivered' and elapsed>.8:
                self.enter('RETRACT')
            elif elapsed > (15 if self.manual_confirmation else 4):
                self.cancel('MISS')
        elif stage=='RETRACT' and settled:
            self.enter('STOW')
        elif stage=='STOW' and settled:
            if self.direct:
                self.cancel('DONE')
            else:
                self.enter('EXIT')
        return zero
