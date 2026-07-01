# Example file showing a basic pygame "game loop"
import pygame
import util
import dt
import time

# pygame setup
pygame.init()
screen = pygame.display.set_mode((util.WIDTH, util.HEIGHT))
clock = pygame.time.Clock()
running = True

robot = dt.dt(450, 2.5, 10.5, 6, 13.5, 15, 2.75, [(0, 2.5), (0, 7.5), (0, 12.5)], 0.07, screen)

while running:
    # pygame.QUIT event means the user clicked X to close your window
    tic = time.perf_counter()
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

    for i in range(100):
        robot.Apply_voltages(11, 0)

    # fill the screen with a color to wipe away anything from last frame
    screen.fill("black")

    # RENDER YOUR GAME HERE
    pygame.draw.rect(screen, (255, 0, 0), util.cnvt_rct((-72, -72, 144, 144)), 1)

    robot.draw()

    # flip() the display to put your work on screen
    pygame.display.flip()

    clock.tick(60)  # limits FPS to 60
    toc = time.perf_counter()
    print(f'time: {toc - tic:0.4f}')
    print(11 * robot.rpm[1] / 600)

pygame.quit()
