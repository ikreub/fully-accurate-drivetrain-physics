import math as m
import util
import pygame as pg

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
        # calculate torques
        Tr = self.motor_torque(Voltage_left, self.speed_per_side[0]) * self.mps
        Tl = self.motor_torque(Voltage_right, self.speed_per_side[1]) * self.mps

        # define storage variables for future calculations
        Vl = [(0,0) for i in range(self.wps)]
        Vr = [(0,0) for i in range(self.wps)]

        # loop through each wheel to figure out whether its still slipping or not
        for i in range(len(self.wheels)):
            # LEFT SIDE
            # calculate velocity at the position of the wheel

            # first i need to rotate the linear velocity to be forwards
            Vl = (m.cos(self.angle) * self.speed[0] - m.sin(self.angle) * self.speed[1], m.cos(self.angle) * self.speed[1] + m.sin(self.angle) * self.speed[0])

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
            Vl[i] = V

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
            Vr[i] = V

        
                


        



        

        



