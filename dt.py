import math as m
import util
import pygame as pg

R = 4.8
KT = 0.175
DT = 1 / 3000

DP = .65

File = open('data.txt', 'w')

#global Debug
Debug = True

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

        self.left_slip = False
        self.right_slip = False
        # if(traction):
        #     self.Friction = 0.9
        # else:
        #     self.Friction = .154
         
    def Apply_voltages(self, V_left: float, V_right: float):
        global Debug      
        if(Debug):
            File.write(f'Start with inputs: ({V_left}, {V_right})\n')
                
        if(Debug):
            File.write(f'RPM per side: ({self.rpm[0]:.016f}, {self.rpm[1]:.016f})\n')

        if(Debug):
            File.write(f'current speed (x, y, a): ({self.speed[0]:.016f}, {self.speed[1]:.016f}, {self.av:.016f})\n')
            

        Bemfl = 11 * self.rpm[0] / 600
        Bemfr = 11 * self.rpm[1] / 600
        # print(f'bemf: {Bemfl}')        
        if(Debug):
            File.write(f'Back EMF: ({Bemfl:.016f}, {Bemfr:.016f})\n')

        # print('\n Start')

        Tl1 = self.mps * (V_left - Bemfl) * KT / R
        Tr1 = self.mps * (V_right - Bemfr) * KT / R
        Tfl = 600 * Tl1 / self.mrpm
        Tfr = 600 * Tr1 / self.mrpm
        Fl = Tfl / self.rpw
        Fr = Tfr / self.rpw

                
        if(Debug):
            File.write(f'force per side: ({Fl:.016f}, {Fr:.016f})\n')

        
        if(Debug):
            File.write(f'force needed to slip: {self.friction[0] * 9.81 * self.M / 2:.016f}\n')
            

        # print(f'force: {Fl}')
        if(abs(Fr) > self.friction[0] * 9.81 * self.M / 2):
            
                    
            if(Debug):
                File.write(f'right side slipping (Force greater than: {self.friction[0] * 9.81 * self.M / 2:.016f})\n')

            self.right_slip = True
            Fr = .65 * util.sign(Fr) * self.friction[0] * 9.81 * self.M / 2

            if(Debug):
                File.write(f'New right force: {Fr:.016f}\n')
            Ctr = Fr * self.rpw
            Tr = Tfr - Ctr
            
            if(Debug):
                File.write(f'Final torque on slipping wheels vs OG torque: {Tr:.016f}, {Tfr:.016f}\n')

            Aa = Tr * self.mrpm * DT / (self.mi * m.pi * 20)
            self.rpm = (self.rpm[0], self.rpm[1] + Aa)
            
            Fr = 0 # might be a problem in the future
        elif (self.right_slip):
            if(m.pi * self.rpw * self.rpm[1] / 30 <= self.right_speed):
                if(Debug):
                    File.write(f'right side slipping (Force greater than: {self.friction[0] * 9.81 * self.M / 2:.016f})\n')

                self.right_slip = True
                Fr = .65 * util.sign(Fr) * self.friction[0] * 9.81 * self.M / 2

                if(Debug):
                    File.write(f'New right force: {Fr:.016f}\n')
                Ctr = Fr * self.rpw
                Tr = Tfr - Ctr
                
                if(Debug):
                    File.write(f'Final torque on slipping wheels vs OG torque: {Tr:.016f}, {Tfr:.016f}\n')

                Aa = Tr * self.mrpm * DT / (self.mi * m.pi * 20)
                self.rpm = (self.rpm[0], self.rpm[1] + Aa)
                
                Fr = 0 # might be a problem in the future 
            else:
                self.right_slip = False
                if(Debug):
                    File.write('Filler\nFiller\nFiller\n') 
        else:
            self.right_slip = False
            if(Debug):
                File.write('Filler\nFiller\nFiller\n')
            # self.right_speed = self.right_speed + Fr * DT / self.M
            # self.rpm = (self.rpm[0], 60 * self.right_speed / (m.pi * self.rpw))
        if(abs(Fl) > self.friction[0] * 9.81 * self.M / 2):
            
            if(Debug):
                File.write(f'left side slipping (force greater than: {self.friction[0] * 9.81 * self.M / 2:.016f})\n')

            self.left_slip = True
            Fl = .65 * util.sign(Fl) * self.friction[0] * 9.81 * self.M / 2
            
            if(Debug):
                File.write(f'new left force: {Fl:.016f}\n')

            Ctl = Fl * self.rpw
            Tl = Tfl - Ctl
            
            if(Debug):
                File.write(f'torque on wheel vs OG torque: {Tl:.016f}, {Tfl:.016f}\n')

            Aa = Tl * self.mrpm * DT / (self.mi * m.pi * 20)
            self.rpm = (self.rpm[0] + Aa, self.rpm[1])
            # print(f'rpm: {self.rpm[0]}')
            Fl = 0 # might be a problem in the future
        elif (self.left_slip):
            if(m.pi * self.rpw * self.rpm[0] / 30 <= self.left_speed):
                if(Debug):
                    File.write(f'left side slipping (Force greater than: {self.friction[0] * 9.81 * self.M / 2:.016f})\n')

                self.left_slip = True
                Fl = .65 * util.sign(Fl) * self.friction[0] * 9.81 * self.M / 2

                if(Debug):
                    File.write(f'New left force: {Fl:.016f}\n')
                Ctl = Fl * self.rpw
                Tl = Tfl - Ctl
                
                if(Debug):
                    File.write(f'Final torque on slipping wheels vs OG torque: {Tl:.016f}, {Tfl:.016f}\n')

                Aa = Tl * self.mrpm * DT / (self.mi * m.pi * 20)
                self.rpm = (self.rpm[0] + Aa, self.rpm[1])
                
                Fl = 0 # might be a problem in the future 
            else:
                self.left_slip = False
                if(Debug):
                    File.write('Filler\nFiller\nFiller\n') 
        else:
            self.left_slip = False
            if(Debug):
                File.write('Filler\nFiller\nFiller\n')
            # self.left_speed = self.left_speed + Fl * DT / self.M
            # self.rpm = (60 * self.left_speed / (m.pi * self.rpw), self.rpm[1])


        Im = (Fl * DT, Fr * DT)
        
        if(Debug):
            File.write(f'Linear Impluse magnitude (l, r): ({Im[0]:.016f}, {Im[1]:.016f})\n')
            
        Mlm = (Im[0] + Im[1]) / self.M
        Ml = (m.sin(self.angle) * Mlm, m.cos(self.angle) * Mlm)

        if(Debug):
            File.write(f'Total linear acceleration from motors: ({Ml[0]:.016f}, {Ml[1]:.016f})\n')

        # print(Im[0], Im[1])
        Mam = self.wbo2 * (Im[1] - Im[0]) / self.fmi
        Ma = -Mam
        
        if(Debug):
            File.write(f'Total angular acceleration in rps: {Ma:.016f}\n')
            j = 0


        Ap = (m.sin(self.angle), m.cos(self.angle))

        Ap90 = (Ap[1], -Ap[0])

        for i in self.wheels:
            if(Debug):
                j += 1
                File.write(f'Wheel #{j}\n')
            # amplitude of the angular speed vector at the location of the left wheel
            las = self.av * util.len((self.wbo2, i[1]))

            if(Debug):
                File.write(f'left side:\n')

            # direction of the angular speed vector at the location of the left wheel
            On = util.norm((-self.wbo2, i[1]))

            # the angular speed vector at the location of the left wheel
            lav = (las * On[0], las * On[1])
            if(Debug):
                File.write(f'Angular velocity vector: ({lav[0]:.016f}, {lav[1]:.016f})\n')
            
            if(Debug):
                File.write(f'Speed of wheel along ground: {self.rpw * m.pi * self.rpm[0] / 30:.016f}\n')
                
            # incorperating the motion of the wheel decreasing the speed relative to the gound
            lav = (lav[0], lav[1] - self.rpw * m.pi * self.rpm[0] / 30)
            
            if(Debug):
                File.write(f'new angular velocity vector: ({lav[0]:.016f}, {lav[1]:.016f})\n')

            # speed vector of the left wheel including linear motion
            flvv = (lav[0] * Ap90[0] + lav[1] * Ap[0] + self.speed[0], lav[0] * Ap90[1] + lav[1] * Ap[1] + self.speed[1])

            
            if(Debug):
                File.write(f'total motion of wheel: ({flvv[0]:.016f}, {flvv[1]:.016f})\n')

            # components relative to the robot of the speed vector
            lvl = util.dot(flvv, Ap90)
            lvf = util.dot(flvv, Ap)

            # conversions to friction force (non negative yet)
            lffl = util.sign(lvl) * min(abs(lvl), DP * 9.81 * self.friction[1 - i[0]] * self.M / (2 * self.wps))
            lfff = util.sign(lvf) * min(abs(lvf), DP * 9.81 * self.friction[0] * self.M / (2 * self.wps))
            lff = (lffl * Ap90[0] + lfff * Ap[0], lffl * Ap90[1] + lfff * Ap[1])
            
            if(Debug):
                File.write(f'lateral force of friction: {lffl:.016f}\n')
            
            if(Debug):
                File.write(f'forward force of friction: {lfff:.016f}\n')

            if(Debug):
                File.write(f'final force of friction: ({lff[0]:.016f}, {lff[1]:.016f})\n')

            # impulse vector 
            li = (lff[0] * DT, lff[1] * DT)

            # convert to a change in linear speed and add the negative to linear speed change vector
            Ml = (Ml[0] - li[0] / self.M, Ml[1] - li[1] / self.M)

            # location vector of the left wheel relative to the robot
            r = (-self.wbo2 * Ap90[0] + i[1] * Ap[0], -self.wbo2 * Ap90[1] + i[1] * Ap[1])

            # adding positive friction vector (wrong way) because of different angle tracking in robotics
            Ma += (r[0] * li[1] - r[1] * li[0]) / self.fmi

            # RIGHT
            
            if(Debug):
                File.write(f'Right side:\n')

            # amplitude of the angular speed vector at the location of the right wheel
            ras = self.av * util.len((self.wbo2, i[1]))

            # direction of the angular speed vector at the location of the right wheel
            On = util.norm((self.wbo2, i[1]))

            # the angular speed vector at the location of the right wheel
            rav = (ras * On[0], ras * On[1])
            if(Debug):
                File.write(f'Angular velocity vector: ({rav[0]:.016f}, {rav[1]:.016f})\n')

            if(Debug):
                File.write(f'Speed of wheel along ground: {self.rpw * m.pi * self.rpm[1] / 30:.016f}\n')

            # incorperating the motion of the wheel decreasing the speed relative to the gound
            rav = (rav[0], rav[1] - self.rpw * m.pi * self.rpm[1] / 30)
            
            if(Debug):
                File.write(f'new angular velocity vector: ({rav[0]:.016f}, {rav[1]:.016f})\n')

            # speed vector of the reft wheel including linear motion
            frvv = (rav[0] * Ap90[0] + rav[1] * Ap[0] + self.speed[0], rav[0] * Ap90[1] + rav[1] * Ap[1] + self.speed[1])
            
            if(Debug):
                File.write(f'total motion of wheel: ({frvv[0]:.016f}, {frvv[1]:.016f})\n')

            # components relative to the robot of the speed vector
            rvl = util.dot(frvv, Ap90)
            rvf = util.dot(frvv, Ap)

            # conversions to friction force (non negative yet)
            rffl = min(rvl, DP * 9.81 * self.friction[1 - i[0]] * DT * self.M / (2 * self.wps))
            rfff = min(rvf, DP * 9.81 * self.friction[0] * DT * self.M / (2 * self.wps))
            rff = (rffl * Ap90[0] + rfff * Ap[0], rffl * Ap90[1] + rfff * Ap[1])
            
            if(Debug):
                File.write(f'lateral force of friction: {rffl:.016f}\n')
            
            if(Debug):
                File.write(f'forward force of friction: {rfff:.016f}\n')

            if(Debug):
                File.write(f'final force of friction: ({rff[0]:.016f}, {rff[1]:.016f})\n')

            # impulse vector 
            ri = (rff[0] * DT, rff[1] * DT)

            # convert to a change in linear speed and add the negative to linear speed change vector
            Ml = (Ml[0] - ri[0] / self.M, Ml[1] - ri[1] / self.M)

            # location vector of the right wheel relative to the robot
            r = (self.wbo2 * Ap90[0] + i[1] * Ap[0], self.wbo2 * Ap90[1] + i[1] * Ap[1])

            # adding positive friction vector (wrong way) because of different angle tracking in robotics
            Ma += (r[0] * ri[1] - r[1] * ri[0]) / self.fmi

            
        if(Debug):
            File.write(f'changes in speed (x, y, a): ({Ml[0]:.016f}, {Ml[1]:.016f}, {Ma:.016f})\n')

        self.speed = (self.speed[0] + Ml[0], self.speed[1] + Ml[1])
        self.av += Ma

        p = self.position
        a = self.angle

        self.position = (self.position[0] + self.speed[0] * DT, self.position[1] + self.speed[1] * DT)
        self.angle += self.av * DT

        convv = 60 / (m.pi * self.rpw)

        if(not self.left_slip):

            if(Debug):
                File.write(f'calculating left rpm\n')

            da = self.angle - a

            
            if(Debug):
                File.write(f'da: {da:.016f}\n')

            if(da == 0):

                    
                if(Debug):
                    File.write(f'going straight\n')

                Pos = (self.position[0] - p[0], self.position[1] - p[1])
                dl = util.dot(Pos, (m.sin(a), m.cos(a)))

                #print(f'Dist travled: {dl}')
                
                self.left_speed = dl / DT

                
                #print(f'speed: {self.left_speed}')

                self.rpm = (self.rpm[0], convv * self.left_speed)
    
                #print(f'rpm: {self.rpm[1]}')
            else:

                # print('left movement calc')

                
                if(Debug):
                    File.write(f'turning\n')

                det = m.sin(a) * m.cos(self.angle) - m.cos(a) * m.sin(self.angle)

                
                if(Debug):
                    File.write(f'matrix determinant: {det:.016f}\n')

                n = m.sin(self.angle) * (self.position[0] - p[0]) + m.cos(self.angle) * (self.position[1] - p[1])

                if(Debug):
                    File.write(f'N multiplier: {n:.016f}\n')

                r = util.dot((-n * m.cos(a) / det, n * m.sin(a) / det), (m.cos(a), m.sin(a)))

                
                if(Debug):
                    File.write(f'radius of the motion: {r:.016f}\n')

                dl = (r + self.wbo2) * da

                
                if(Debug):
                    File.write(f'distance traveled by the left: {dl:.016f}\n')

                # print(f'Dist traveled: {dl}')

                self.left_speed = dl / DT
                
                if(Debug):
                    File.write(f'speed of the left: {self.left_speed:.016f}\n')

                
                if(Debug):
                    File.write(f'convert to rpm with: {convv:.016f}\n')
                
                # print(f'speed: {self.left_speed}')

                self.rpm = (convv * self.left_speed, self.rpm[1])

                # print(f'rpm: {self.rpm[0]}')

        if(not self.right_slip):
            
            if(Debug):
                File.write(f'calculating right rpm\n')

            da = self.angle - a
            
            if(Debug):
                File.write(f'da: {da:.016f}\n')

            if(da == 0):
                
                if(Debug):
                    File.write(f'going straight\n')
                
                Pos = (self.position[0] - p[0], self.position[1] - p[1])

                dr = util.dot(Pos, (m.sin(a), m.cos(a)))

                #print(f'Dist travled: {dr}')
                
                self.right_speed = dr / DT

                
                #print(f'speed: {self.right_speed}')

                self.rpm = (self.rpm[0], convv * self.right_speed)
    
                #print(f'rpm: {self.rpm[1]}')

            else:
                
                if(Debug):
                    File.write(f'turning\n')

                #print('right movement calc')

                det = m.sin(a) * m.cos(self.angle) - m.cos(a) * m.sin(self.angle)
                
                if(Debug):
                    File.write(f'matrix determinant: {det:.016f}\n')

                n = m.sin(self.angle) * (self.position[0] - p[0]) + m.cos(self.angle) * (self.position[1] - p[1])
                
                if(Debug):
                    File.write(f'N multiplier: {n:.016f}\n')

                r = util.dot((-n * m.cos(a) / det, n * m.sin(a) / det), (m.cos(a), m.sin(a)))
                
                if(Debug):
                    File.write(f'radius of the motion: {r:.016f}\n')
                
                dr = (r - self.wbo2) * da
                
                if(Debug):
                    File.write(f'distance traveled by the right: {dr:.016f}\n')

                #print(f'Dist travled: {dr}')
                
                self.right_speed = dr / DT

                
                if(Debug):
                    File.write(f'speed of the right: {self.right_speed:.016f}\n')

                    
                if(Debug):
                    File.write(f'convert to rpm with: {60 / (m.pi * self.rpw):.016f}\n')

                
                #print(f'speed: {self.right_speed}')

                self.rpm = (self.rpm[0], convv * self.right_speed)
    
                #print(f'rpm: {self.rpm[1]}')
        Debug = False
        
        if(Debug):
            File.write('\n')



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


            

robot = dt(450, 2.5, 10.5, 6, 13.5, 15, 2.75, [(0, 2.5), (0, 7.5), (0, 12.5)], 0.07, 10)

robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)
robot.Apply_voltages(11,0)




        

        



