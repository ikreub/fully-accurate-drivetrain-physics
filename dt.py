import math as m
import util
import pygame as pg
import LA as l

R = 3.8
KT = 0.190989
DT = 1 / 3000

File = open('data.txt', 'w')

#global Debug
Debug = False

class dt:
    def __init__(self, 
                 Max_rpm: float, 
                 motors_per_side: float,
                 wheel_base_in: float, 
                 mass_kg: float, 
                 wheel_size_in: float, 
                 wheels_list: list[tuple[int, float]] ,
                 mass_of_omni_kg: float,
                 mass_of_traction_kg: float,  
                 dt_width_in: float, 
                 dt_legnth_in: float,
                 screen_DO_NOT_CHANGE: pg.Surface):
        # gear ratio
        self.gr = Max_rpm / 600

        self.mps = motors_per_side

        # wheel base in meters divided by 2
        self.wbo2 = 0.0127 * wheel_base_in

        self.M = mass_kg
        self.dimentions = (0.0254 * dt_width_in, 0.0254 * dt_legnth_in)
        # radius per wheel in meters
        self.rpw = 0.0127 * wheel_size_in

        # wheel specifications
        self.wheels = [(i[0], 0.0254 * i[1] - self.dimentions[1] / 2) for i in wheels_list]
        self.wps = len(wheels_list)

        # moment of inertia of each individual wheel
        self.mi_omni = mass_of_omni_kg * self.rpw ** 2
        self.mi_traction = mass_of_traction_kg * self.rpw ** 2

        # moment of inertia of the robot
        self.mi_robot = mass_kg * (self.dimentions[0] ** 2 + self.dimentions[1] ** 2) / 12

        # friction
        self.friction = (.1374 * mass_kg + .5577, .0127 * mass_kg + .1241)

        # angle in radians
        self.angle = 0

        # angular velocity in radians per second
        self.av = 0

        self.position = (0,0)
        # full speed
        self.speed = (0,0)

        self.speed_per_side = (0,0)

        self.left_slip = [0 for i in range(self.wps)]
        self.right_slip = [0 for i in range(self.wps)]

        self.screen = screen_DO_NOT_CHANGE

    def motor_torque(self, Voltage: float, Current_speed: float):
        # regulate Voltage to ensure no bugs
        Voltage = util.clamp(Voltage, -12, 12)

        # calculate torque
        return KT * (Voltage - KT * Current_speed) / R

    def drivetrain_physics(self, Voltage_left: float, Voltage_right: float):
        # define directional vector
        Dv = (m.sin(self.angle), m.cos(self.angle))

        # calculate torques
        Tr = self.motor_torque(Voltage_left, self.speed_per_side[0] / self.gr) * self.mps / self.gr
        Tl = self.motor_torque(Voltage_right, self.speed_per_side[1] / self.gr) * self.mps / self.gr

        # define storage variables for future calculations
        VL = []
        VR = []

        # loop through each wheel to figure out whether its still slipping or not
        for i in range(len(self.wheels)):
            # LEFT SIDE
            # calculate velocity at the position of the wheel

            # first i need to rotate the linear velocity to be forwards
            Vl = (Dv[1] * self.speed[0] - Dv[0] * self.speed[1], Dv[1] * self.speed[1] + Dv[0] * self.speed[0])

            # then we need to convert angular velocity to linear velocity.
            Va = (self.wheels[i][1] * self.av, -self.wbo2 * self.av)

            # then we need the velocity coming from the wheel spinning
            Vw = (0, -self.speed_per_side[0] * self.rpw)

            # then we need to add all of these speeds together
            V = (Vl[0] + Va[0], Vl[1] + Va[1] + Vw[1])

            # check if the wheel is slipping already
            if(self.left_slip[i] == 1):
                # since it is slipping, we want to know if the velocity is within a certain range of zero. 
                # We do this because it is possible for the simulation to go from one direction to another passing through zero, but not registering it.
                # instead of checking if its zero, we will check if its less than or equal to 0.0001
                # but first we need to know if the wheel is a traction wheel or an omni wheel
                if(self.wheels[i][0] == 1):
                    # since 1 is a traction wheel, we need the legnth of the vector
                    if(util.len(V) <= 0.0001):
                        self.left_slip[i] = 0
                else:
                    # since 0 is an omni wheel, we just need the y value
                    if(abs(V[1]) <= 0.0001):
                        self.left_slip[i] = 0
            else:
                # since it is currently not slipping, there are two checks we need to make.
                # first we need to check if the force being applied on the wheel exceeds the static friction barrier
                # next, if its a traction wheel, we need to check if there is sideways velocity at all
                if(abs(Tl / (self.rpw * self.wps)) > 9.81 * self.M * self.friction[0] / (2 * self.wps)):
                    self.left_slip[i] = 1
                elif((self.wheels[i][0] == 1) & (abs(V[0]) > 0)):
                    self.left_slip[i] = 1

            # store velocity for future calculations
            if(self.left_slip[i] == 1):
                if(self.wheels[i][0] == 0):
                    V = (util.sign(V[0]) * 9.81 * self.M * self.friction[1] / (2 * self.wps), util.sign(V[1]) * 9.81 * self.M * self.friction[0] / (2 * self.wps))
                else:
                    V = (V[0] * 9.81 * self.M * self.friction[0] / (2 * self.wps * util.len(V)), V[1] * 9.81 * self.M * self.friction[0] / (2 * self.wps * util.len(V)))
                V = (V[1] * Dv[0] + V[0] * Dv[1], V[1] * Dv[1] - V[0] * Dv[0])
                VL.append(V)
            else:
                VL.append((0,0))

            # redo the velocity calculations for the right side
            Va = (self.wheels[i][1] * self.av, self.wbo2 * self.av)
            Vw = (0, -self.speed_per_side[1] * self.rpw)
            V = (Vl[0] + Va[0], Vl[1] + Va[1] + Vw[1])
            if(self.right_slip[i] == 1):
                if(self.wheels[i][0] == 1):
                    if(util.len(V) <= 0.0001):
                        self.right_slip[i] = 0
                else:
                    if(abs(V[1]) <= 0.0001):
                        self.right_slip[i] = 0
            else:
                if(abs(Tr / (self.rpw * self.wps)) > 9.81 * self.M * self.friction[0] / (2 * self.wps)):
                    self.right_slip[i] = 1
                elif((self.wheels[i][0] == 1) & (abs(V[0]) > 0)):
                    self.right_slip[i] = 1
            if(self.right_slip[i] == 1):
                if(self.wheels[i][0] == 0):
                    V = (util.sign(V[0]) * 9.81 * self.M * self.friction[1] / (2 * self.wps), util.sign(V[1]) * 9.81 * self.M * self.friction[0] / (2 * self.wps))
                else:
                    V = (V[0] * 9.81 * self.M * self.friction[0] / (2 * self.wps * util.len(V)), V[1] * 9.81 * self.M * self.friction[0] / (2 * self.wps * util.len(V)))
                V = (V[1] * Dv[0] + V[0] * Dv[1], V[1] * Dv[1] - V[0] * Dv[0])
                VL.append(V)
            else:
                VL.append((0,0))

        # wheel indices that aren't slipping and wheel indices that are slipping
        left_ns = [j for j in range(self.wps) if self.left_slip[j] == 0]
        right_ns = [j for j in range(self.wps) if self.right_slip[j] == 0]
        left_s = [j for j in range(self.wps) if self.left_slip[j] == 1]
        right_s = [j for j in range(self.wps) if self.right_slip[j] == 1]

        print(left_ns)
        print(right_ns)
        print('')

        # figure out how big the matrix is for the Ax=B equation
        # 3 + wheel count + 2 * wheels not slipping
        size = 3 + 2 * (self.wps + sum([2 - self.left_slip[i] - self.right_slip[i] for i in range(len(self.left_slip))]))

        A = l.matrix((size, size))
        B = l.matrix((1, size))

        # find all the values for the matrix
        # Fist equation, the angular acceleration of the robot
        A.V[0][0] = -self.mi_robot
        A.V[0][1] = 0
        A.V[0][2] = 0
        for i in range(2 * self.wps):
            A.V[0][3 + i] = 0
        for i in range(len(left_ns)):
            A.V[0][3 + 2 * self.wps + 2 * i] = self.wheels[left_ns[i]][1] * Dv[1] - self.wbo2 * Dv[0]
            A.V[0][3 + 2 * self.wps + 2 * i + 1] = -Dv[0] * self.wheels[left_ns[i]][1] - self.wbo2 * Dv[1]
        for i in range(len(right_ns)):
            A.V[0][3 + 2 * self.wps + 2 * len(left_ns) + 2 * i] = self.wheels[right_ns[i]][1] * Dv[1] + self.wbo2 * Dv[0]
            A.V[0][3 + 2 * self.wps + 2 * len(left_ns) + 2 * i + 1] = -Dv[0] * self.wheels[right_ns[i]][1] + self.wbo2 * Dv[1]

        # calculate B for the first equation
        b = 0
        for i in left_s:
            b += (-self.wheels[i][1] * Dv[1] + self.wbo2 * Dv[0]) * VL[i][1] + (Dv[0] * self.wheels[i][1] + self.wbo2 * Dv[1]) * VL[i][0]
        for i in right_s:
            b += (-self.wheels[i][1] * Dv[1] - self.wbo2 * Dv[0]) * VR[i][1] + (Dv[0] * self.wheels[i][1] - self.wbo2 * Dv[1]) * VR[i][0]
        B.V[0][0] = b

        # second equation
        A.V[1][0] = 0
        A.V[1][1] = -self.M
        A.V[1][2] = 0
        for i in range(2 * self.wps):
            A.V[1][3 + i] = 0
        for i in range(len(left_ns)):
            A.V[1][3 + 2 * self.wps + 2 * i] = 1
            A.V[1][3 + 2 * self.wps + 2 * i + 1] = 0
        for i in range(len(right_ns)):
            A.V[1][3 + 2 * self.wps + 2 * len(left_ns) + 2 * i] = 1
            A.V[1][3 + 2 * self.wps + 2 * len(left_ns) + 2 * i + 1] = 0

        # calculate B for the second equation
        b = 0
        for i in left_s:
            b += -VL[i][0]
        for i in right_s:
            b += -VR[i][0]
        B.V[1][0] = b

        # third equation
        A.V[2][0] = 0
        A.V[2][1] = 0
        A.V[2][2] = -self.M
        for i in range(2 * self.wps):
            A.V[2][3 + i] = 0
        for i in range(len(left_ns)):
            A.V[2][3 + 2 * self.wps + 2 * i] = 0
            A.V[2][3 + 2 * self.wps + 2 * i + 1] = 1
        for i in range(len(right_ns)):
            A.V[2][3 + 2 * self.wps + 2 * len(left_ns) + 2 * i] = 0
            A.V[2][3 + 2 * self.wps + 2 * len(left_ns) + 2 * i + 1] = 1

        # calculate B for the second equation
        b = 0
        for i in left_s:
            b += -VL[i][1]
        for i in right_s:
            b += -VR[i][1]
        B.V[2][0] = b

        # loop through each wheel on the left and right for their equations
        for i in range(2 * self.wps):
            # print(f'row {i + 3}')
            for j in range(2 * self.wps + 3):
                # print(f'  column {j}')
                if(j == i + 3):
                    # print('    mi set')
                    A.V[i + 3][j] = self.mi_omni if self.wheels[i % 3][0] == 0 else self.mi_traction
                else:
                    # print('    mi 0')
                    A.V[i + 3][j] = 0
            for j in range(len(left_ns)):
                # print(f'  column {2 * j + 3 + 2 * self.wps}/{2 * j + 3 + 2 * self.wps + 1}')
                # print(f'    value: {-self.rpw * Dv[0] if i < 3 else 0}')
                # print(f'    value: {-self.rpw * Dv[1] if i < 3 else 0}')
                A.V[i + 3][3 + 2 * self.wps + 2 * j] = -self.rpw * Dv[0] if i < 3 else 0
                A.V[i + 3][3 + 2 * self.wps + 2 * j + 1] = -self.rpw * Dv[1] if i < 3 else 0
            for j in range(len(right_ns)):
                # print(f'  column {2 * j + 3 + 2 * self.wps + 2 * len(left_ns)}/{2 * j + 3 + 2 * self.wps + 2 * len(left_ns) + 1}')
                # print(f'    value: {-self.rpw * Dv[0] if i >= 3 else 0}')
                # print(f'    value: {-self.rpw * Dv[1] if i >= 3 else 0}')
                A.V[i + 3][3 + 2 * self.wps + 2 * len(left_ns) + 2 * j] = -self.rpw * Dv[0] if i >= 3 else 0
                A.V[i + 3][3 + 2 * self.wps + 2 * len(left_ns) + 2 * j + 1] = -self.rpw * Dv[1] if i >= 3 else 0

            # calculate the Bs
            b = 0
            if i - 3 <= 3:
                for j in left_s:
                    b += VL[j][0] * self.rpw * Dv[0] + VL[j][1] * self.rpw * Dv[1]
                B.V[i][0] = b
            else:
                for j in right_s:
                    b += VR[j][0] * self.rpw * Dv[0] + VR[j][1] * self.rpw * Dv[1]
                B.V[i][0] = b

        for i in range(len(left_ns) + len(right_ns)):
            # print(f'row {i + 2 * self.wps + 3}')
            for j in range(3 + 2 * self.wps):
                A.V[i + 2 * self.wps + 3][j] = 0
            for j in range(len(left_ns)):
                A.V[i + 2 * self.wps + 3][3 + 2 * self.wps + 2 * j] = -Dv[0] * self.rpw * self.wps if i < len(left_ns) else 0
                A.V[i + 2 * self.wps + 3][3 + 2 * self.wps + 2 * j + 1] = Dv[1] * self.rpw * self.wps if i < len(left_ns) else 0
            for j in range(len(right_ns)):
                A.V[i + 2 * self.wps + 3][3 + 2 * self.wps + 2 * len(left_ns) + 2 * j] = -Dv[0] * self.rpw * self.wps if i >= len(left_ns) else 0
                A.V[i + 2 * self.wps + 3][3 + 2 * self.wps + 2 * len(left_ns) + 2 * j + 1] = Dv[1] * self.rpw * self.wps if i >= len(left_ns) else 0

            # calculate B
            b = Tl if i - 2 * self.wps - 3 < len(left_ns) else Tr
            B.V[i][0] = b

        for i in range(len(left_ns) + len(right_ns)):
            A.V[i + 2 * self.wps + len(left_ns) + len(right_ns) + 3]
        
        A.print(3)

        C = A.inverse().multiply(B)

            
        





        
        

            




robot = dt(450, 2.5, 10.5, 6, 2.75, [(0, 2.5), (1, 7.5), (0, 12.5)], 0.05, 0.07, 13.5, 15, pg.display.set_mode((1,1)))
robot.drivetrain_physics(6, 6)
