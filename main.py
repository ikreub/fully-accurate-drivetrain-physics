# Example file showing a basic pygame "game loop"
import pygame
import util
import dt
import time

Filel = open('left.txt', 'w')
Filer = open('right.txt', 'w')

Filel.write('[(0,0)')
Filer.write('[(0,0)')

# pygame setup
pygame.init()
screen = pygame.display.set_mode((util.WIDTH, util.HEIGHT))
clock = pygame.time.Clock()
running = True

robot = dt.dt(450, 2.5, 10.5, 6, 2.75, [(0, 2.5), (0, 7.5), (0, 12.5)], 0.05, 0.07, 13.5, 15, screen)

j = 0

while running:
    j += 1
    # pygame.QUIT event means the user clicked X to close your window
    tic = time.perf_counter()
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

    dt.File.write(f'Frame {j}\n')

    dt.Debug = True
    for i in range(50):
        robot.Apply_voltages(11, -10)

    Filel.write(f',({j}, {robot.rpm[0]:.04f})')
    Filer.write(f',({j}, {robot.rpm[1]:.04f})')

    # fill the screen with a color to wipe away anything from last frame
    screen.fill("black")

    # RENDER YOUR GAME HERE
    pygame.draw.rect(screen, (255, 0, 0), util.cnvt_rct((-72, -72, 144, 144)), 1)

    robot.draw()

    # flip() the display to put your work on screen
    pygame.display.flip()

    clock.tick(60)  # limits FPS to 60
    toc = time.perf_counter()

Filel.write(']')
Filer.write(']')

pygame.quit()
