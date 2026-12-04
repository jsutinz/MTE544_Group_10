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
        self.lx=lx #From function definition
        self.ly=ly #From function definition
        self.max_wheel_speed=max_wheel_speed


    # body twist (vx, vy, w) -> wheel angular speeds [rad/s], numpy array (fl, fr, rl, rr)
    def inverse_kinematics(self, vx, vy, w):
        # TODO Part 1: implement the inverse kinematics
        # (body twist -> wheel angular velocities in order).
        # u_i = 1/r_i (v_x^i + v_y^i tan(gamma_i)) = 1/r_i [1 tan(gamma_i)]g_i(theta)q_dot

        # beta is equal to zero, all wheel frames aligned with {r}
        # gamma is either -45 or 45, so we can use sign(gamma) because tan(gamma) will be -1 or 1
        # theta is equal to zero since we are in the robot frame

        lx = self.lx #wheel position from origin x
        ly = self.ly #wheel position from origin y
        r = self.r #wheel radius (constant for all wheels)

        #Robot velocity
        q_dot = np.array([[vx], 
                          [vy], 
                          [w]]) 

        # Calculated the G matrix to convert velocity to wheel speed using relations from class (Modelling V)
        G_theta = np.array([[1, -1, -lx - ly],
                            [1, 1, lx + ly],
                            [1, -1, lx + ly],
                            [1, 1, -lx - ly]])
        G_theta = (1/r)* G_theta

        # Use matrix multiplication to find the total wheel speeds matrix
        u = G_theta @ q_dot 

        # Order the matrix items to match the expected output 
        fl = u[0]
        fr = u[1]
        rl = u[3]
        rr = u[2]

        # Make it into a numpy array
        wheel_angular_speeds = np.array([[fl],
                                         [fr],
                                         [rl],
                                         [rr]])

        return wheel_angular_speeds #return wheel speeds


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
