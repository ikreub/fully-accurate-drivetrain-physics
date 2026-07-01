import math as m
import util
import pygame as pg

R = 4.8
KT = 0.175
DT = 1 / 6000


class dt:
    def __init__(self, 
                 max_rpm: int, 
                 motors_per_side: float,
                 wheel_base: float, 
                 mass: float, 
                 dt_width: float, 
                 dt_legnth: float,
                 wheel_size: float, 
                 wheels, 
                 mass_per_wheel: float, 
                 screen: pg.Surface):
        # max rpm
        self.mrpm = max_rpm

        self.mps = motors_per_side
        # wheel base in meters divided by 2
        self.wbo2 = 0.0127 * wheel_base

        self.M = mass
        self.dimentions = (0.0254 * dt_width, 0.0254 * dt_legnth)
        # radius per wheel in meters
        self.rpw = 0.0127 * wheel_size

        # angle in radians
        self.angle = 0

        # angular velocity in radians per second
        self.av = 0

        self.position = (0,0)
        # full speed
        self.speed = (0,0)

        self.rpm = (0,0)
        # wheel speed
        self.left_speed = 0
        self.right_speed = 0

        # wheel specifications
        self.wheels = [(i[0], 0.0254 * i[1] - self.dimentions[1] / 2) for i in wheels]
        self.wps = len(wheels)

        # moment of inertia
        self.mi = mass_per_wheel * self.wps * self.rpw ** 2

        # friction
        self.friction = (.1374 * mass + .5577, .0127 * mass + .1241)

        # y value of force in dt
        self.wforce_y = sum([i[1] for i in wheels])

        # moment of inertia of the robot
        self.fmi = mass * (dt_width ** 2 + dt_legnth ** 2) / 12

        self.screen = screen
        # if(traction):
        #     self.Friction = 0.9
        # else:
        #     self.Friction = .154
         
    def Apply_voltages(self, V_left: float, V_right: float):
        Bemfl = 11 * self.rpm[0] / 600
        Bemfr = 11 * self.rpm[1] / 600
        # print(f'bemf: {Bemfl}')

        # print('\n Start')

        Tl1 = self.mps * (V_left - Bemfl) * KT / R
        Tr1 = self.mps * (V_right - Bemfr) * KT / R
        Tfl = 600 * Tl1 / self.mrpm
        Tfr = 600 * Tr1 / self.mrpm
        Fl = Tfl / self.rpw
        Fr = Tfr / self.rpw

        # print(f'force: {Fl}')
        if(abs(Fr) > self.friction[0] * 9.81 * self.M / 2):
            #print('right slip')
            right_slip = True
            Fr = .65 * util.sign(Fr) * self.friction[0] * 9.81 * self.M / 2
            Ctr = Fr * self.rpw
            Tr = Tfr - Ctr
            Aa = Tr * self.mrpm * DT / (self.mi * m.pi * 20)
            self.rpm = (self.rpm[0], self.rpm[1] + Aa)
        else:
            right_slip = False
            # self.right_speed = self.right_speed + Fr * DT / self.M
            # self.rpm = (self.rpm[0], 60 * self.right_speed / (m.pi * self.rpw))
        if(abs(Fl) > self.friction[0] * 9.81 * self.M / 2):
            # print('left slip')
            left_slip = True
            Fl = .65 * util.sign(Fl) * self.friction[0] * 9.81 * self.M / 2
            Ctl = Fl * self.rpw
            Tl = Tfl - Ctl
            # print(f'Og torque: {Tfl}')
            # print(f'new torque: {Tl}')
            Aa = Tl * self.mrpm * DT / (self.mi * m.pi * 20)
            self.rpm = (self.rpm[0] + Aa, self.rpm[1])
            # print(f'rpm: {self.rpm[0]}')
        else:
            left_slip = False
            # self.left_speed = self.left_speed + Fl * DT / self.M
            # self.rpm = (60 * self.left_speed / (m.pi * self.rpw), self.rpm[1])


        Im = (Fl * DT, Fr * DT)
        Mlm = (Im[0] + Im[1]) / self.M
        Ml = (m.sin(self.angle) * Mlm, m.cos(self.angle) * Mlm)

        # print(Im[0], Im[1])
        Mam = self.wbo2 * (Im[1] - Im[0]) / self.fmi
        Ma = Mam

        Ap = (m.sin(self.angle), m.cos(self.angle))

        Ap90 = (Ap[1], -Ap[0])

        for i in self.wheels:
            ls = util.dot(self.speed, Ap90)
            If = -util.sign(ls) * min(abs(ls), 9.81 * (i[0] * self.friction[0] + (1 - i[0]) * self.friction[1]) * DT * self.M / (2 * self.wps))
            Ifp = (If * Ap90[0], If * Ap90[1])
            Ml = (Ml[0] + Ifp[0] / self.M, Ml[1] + Ifp[1] / self.M)

            r = (self.wbo2 * Ap90[0] + i[1] * Ap[0], self.wbo2 * Ap90[1] + i[1] * Ap[1])
            Ma += (r[0] * Ifp[1] - r[1] * Ifp[0]) / self.fmi

        self.speed = (self.speed[0] + Ml[0], self.speed[1] + Ml[1])
        self.av += Ma

        p = self.position
        a = self.angle

        self.position = (self.position[0] + self.speed[0] * DT, self.position[1] + self.speed[1] * DT)
        self.angle += self.av * DT

        if(not left_slip):

            da = self.angle - a

            if(da == 0):
                Pos = (self.position[0] - p[0], self.position[1] - p[1])
                dl = util.dot(Pos, (m.sin(a), m.cos(a)))

                #print(f'Dist travled: {dl}')
                
                self.right_speed = dl / DT

                
                #print(f'speed: {self.left_speed}')

                self.rpm = (self.rpm[0], 60 * self.left_speed / (m.pi * self.rpw))
    
                #print(f'rpm: {self.rpm[1]}')
            else:

                # print('left movement calc')

                det = m.sin(a) * m.cos(self.angle) - m.cos(a) * m.sin(self.angle)

                n = m.sin(self.angle) * (self.position[0] - p[0]) + m.cos(self.angle) * (self.position[1] - p[1])

                r = util.dot((-n * m.cos(a) / det, n * m.sin(a) / det), (m.cos(a), m.sin(a)))

                dl = (r + self.wbo2) * da

                # print(f'Dist traveled: {dl}')

                self.left_speed = dl / DT
                
                # print(f'speed: {self.left_speed}')

                self.rpm = (60 * self.left_speed / (m.pi * self.rpw), self.rpm[1])

                # print(f'rpm: {self.rpm[0]}')

        if(not right_slip):

            da = self.angle - a
            if(da == 0):
                Pos = (self.position[0] - p[0], self.position[1] - p[1])
                dr = util.dot(Pos, (m.sin(a), m.cos(a)))

                #print(f'Dist travled: {dr}')
                
                self.right_speed = dr / DT

                
                #print(f'speed: {self.right_speed}')

                self.rpm = (self.rpm[0], 60 * self.right_speed / (m.pi * self.rpw))
    
                #print(f'rpm: {self.rpm[1]}')

            else:

                #print('right movement calc')

                det = m.sin(a) * m.cos(self.angle) - m.cos(a) * m.sin(self.angle)

                n = m.sin(self.angle) * (self.position[0] - p[0]) + m.cos(self.angle) * (self.position[1] - p[1])

                r = util.dot((-n * m.cos(a) / det, n * m.sin(a) / det), (m.cos(a), m.sin(a)))
                
                dr = (r - self.wbo2) * da

                #print(f'Dist travled: {dr}')
                
                self.right_speed = dr / DT

                
                #print(f'speed: {self.right_speed}')

                self.rpm = (self.rpm[0], 60 * self.right_speed / (m.pi * self.rpw))
    
                #print(f'rpm: {self.rpm[1]}')



    def draw(self):

        Ap = (m.sin(self.angle), m.cos(self.angle))

        Ap90 = (Ap[1], -Ap[0])

        p1 = (self.position[0] - self.dimentions[0] * Ap90[0] / 2 - self.dimentions[1] * Ap[0] / 2, self.position[1] - self.dimentions[0] * Ap90[1] / 2 - self.dimentions[1] * Ap[1] / 2)
        p2 = (self.position[0] - self.dimentions[0] * Ap90[0] / 2 + self.dimentions[1] * Ap[0] / 2, self.position[1] - self.dimentions[0] * Ap90[1] / 2 + self.dimentions[1] * Ap[1] / 2)
        p3 = (self.position[0] + self.dimentions[0] * Ap90[0] / 2 + self.dimentions[1] * Ap[0] / 2, self.position[1] + self.dimentions[0] * Ap90[1] / 2 + self.dimentions[1] * Ap[1] / 2)
        p4 = (self.position[0] + self.dimentions[0] * Ap90[0] / 2 - self.dimentions[1] * Ap[0] / 2, self.position[1] + self.dimentions[0] * Ap90[1] / 2 - self.dimentions[1] * Ap[1] / 2)

        pf1 = util.cnvt_pos(util.cnvt_pos_m_in(p1))
        pf2 = util.cnvt_pos(util.cnvt_pos_m_in(p2))
        pf3 = util.cnvt_pos(util.cnvt_pos_m_in(p3))
        pf4 = util.cnvt_pos(util.cnvt_pos_m_in(p4))

        pg.draw.polygon(self.screen, (180, 180, 180), [pf1, pf2, pf3, pf4])

        p1 = (self.position[0] + Ap[0] * self.dimentions[1] / 2, self.position[1] + Ap[1] * self.dimentions[1] / 2)

        pf1 = util.cnvt_pos(util.cnvt_pos_m_in(self.position))
        pf2 = util.cnvt_pos(util.cnvt_pos_m_in(p1))

        pg.draw.line(self.screen, (255, 0, 0), pf1, pf2, 3)

        horiz = (Ap90[0] * self.wbo2, Ap90[1] * self.wbo2)

        for i in self.wheels:
            p1 = (self.position[0] + Ap[0] * (i[1] + self.rpw) - horiz[0], self.position[1] + Ap[1] * (i[1] + self.rpw) - horiz[1])
            p2 = (self.position[0] + Ap[0] * (i[1] - self.rpw) - horiz[0], self.position[1] + Ap[1] * (i[1] - self.rpw) - horiz[1])

            pf1 = util.cnvt_pos(util.cnvt_pos_m_in(p1))
            pf2 = util.cnvt_pos(util.cnvt_pos_m_in(p2))

            if(i[0] == 0):
                color = (0, 0, 255)
            else:
                color = (255, 0, 0)
            
            pg.draw.line(self.screen, color, pf1, pf2, 3)
            
            p1 = (self.position[0] + Ap[0] * (i[1] + self.rpw) + horiz[0], self.position[1] + Ap[1] * (i[1] + self.rpw) + horiz[1])
            p2 = (self.position[0] + Ap[0] * (i[1] - self.rpw) + horiz[0], self.position[1] + Ap[1] * (i[1] - self.rpw) + horiz[1])

            pf1 = util.cnvt_pos(util.cnvt_pos_m_in(p1))
            pf2 = util.cnvt_pos(util.cnvt_pos_m_in(p2))
            
            pg.draw.line(self.screen, color, pf1, pf2, 3)


            




        

        



