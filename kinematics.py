import numpy as np


# Mecanum wheel kinematics
#
# The full robot model (wheel positions, roller orientations, chassis) is in
# final_project_handout.pdf, section "The robot".
#
class mecanum_kinematics:


    def __init__(self, wheel_radius=0.05, lx=0.10, ly=0.10, max_wheel_speed=12.0):

        # TODO Part 1: Complete the missing parts
        self.r=wheel_radius
        self.lx=lx # values defined in function parameters
        self.ly=ly # values defined in function parameters
        self.max_wheel_speed=max_wheel_speed


    # body twist (vx, vy, w) -> wheel angular speeds [rad/s], numpy array (fl, fr, rl, rr)
    def inverse_kinematics(self, vx, vy, w):
        # TODO Part 1: implement the inverse kinematics
        # (body twist -> wheel angular velocities in order).
        # [w1 w2 w3 w4] = [fl fr rl rr]
        
        theta = 0 # theta is zero because robot global frame and theta frame are the same and therefore always aligned
        
        g1 = np.array([[np.cos(theta), np.sin(theta), -self.ly], [-np.sin(theta), np.cos(theta), self.lx]])
        g2 = np.array([[np.cos(theta), np.sin(theta), self.ly], [-np.sin(theta), np.cos(theta), self.lx]])
        g3 = np.array([[np.cos(theta), np.sin(theta), -self.ly], [-np.sin(theta), np.cos(theta), -self.lx]])
        g4 = np.array([[np.cos(theta), np.sin(theta), self.ly], [-np.sin(theta), np.cos(theta), -self.lx]])
        
        arr_14 = np.array([1, -1]) # [1 tan(gamma_i)], gamma = -45 for wheels 1 and 4
        arr_23 = np.array([1, 1]) # [1 tan(gamma_i)], gamma = 45 for wheels 2 and 3
        G = 1/self.r * np.array([[arr_14 @ g1], [arr_23 @ g2], [arr_23 @ g3], [arr_14 @ g4]])
        
        u = G @ np.array([vx, vy, w]).T
        
        return u


    # Scale ALL the wheels by the same factor so that the fastest one respects
    # max_wheel_speed. Clipping each wheel on its own would change the ratios between
    # the wheels, and the robot would move in another direction than the one commanded.
    def saturate(self, wheel_speeds):
        wheel_speeds=np.asarray(wheel_speeds, dtype=float)
        peak=np.max(np.abs(wheel_speeds))
        if peak > self.max_wheel_speed:
            wheel_speeds=wheel_speeds * (self.max_wheel_speed / peak)
        return wheel_speeds


    # True when Part 1 is done: lx and ly are set and inverse_kinematics() returns 4 numbers
    def is_implemented(self):
        if self.lx is Ellipsis or self.ly is Ellipsis:
            return False
        out=self.inverse_kinematics(0.0, 0.0, 0.0)
        return out is not None and out is not Ellipsis and np.size(out) == 4


if __name__=="__main__":
    # self-test: the wheel speeds for a few body twists. Check them against the robot model
    # (handout), then drive with teleop_wheels.py: 'w' forward, 'a' strafe LEFT, 'q' turn CCW.
    kin=mecanum_kinematics()

    if not kin.is_implemented():
        print("TODO Part 1: complete mecanum_kinematics in kinematics.py (lx, ly, inverse_kinematics())")
    else:
        for name, twist in [("forward", (0.3, 0, 0)), ("strafe left", (0, 0.3, 0)),
                            ("turn CCW", (0, 0, 1.0)), ("combined", (0.2, -0.1, 0.5))]:
            wheels=kin.inverse_kinematics(*twist)
            print(f"{name:12s} twist (vx, vy, w) = {twist} -> wheels [fl, fr, rl, rr] (rad/s) = {np.round(wheels, 3)}")
