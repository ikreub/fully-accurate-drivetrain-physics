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

        self.left_slip = [False for i in range(self.wps)]
        self.right_slip = [False for i in range(self.wps)]

        self.screen = screen_DO_NOT_CHANGE

    def motor_torque(self, Voltage: float):
        # regulate Voltage to ensure no bugs
        Voltage = util.clamp(Voltage, -12, 12)



        

        



