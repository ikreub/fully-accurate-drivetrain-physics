WIDTH = 1280
HEIGHT = 720
import math as m

def sign(x):
    if (x < 0):
        return -1
    elif (x > 0):
        return 1
    else:
        return 0

def dot(p: tuple[float, float], p2: tuple[float, float]) -> float:
    return p[0] * p2[0] + p[1] * p2[1]

def cnvt_pos(p: tuple[float, float]) -> tuple[float, float]:
    return (WIDTH / 2 + 4 * p[0], HEIGHT / 2 - 4 * p[1])

def cnvt_len(len: float) -> float:
    return 4 * len

def cnvt_rct(rect: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    return (WIDTH / 2 + 4 * rect[0], HEIGHT / 2 + 4 * rect[1], 4 * rect[2], 4 * rect[3])

def cnvt_m_in(meters: float) -> float:
    return 39.3701 * meters

def cnvt_pos_m_in(p: tuple[float, float]) -> tuple[float, float]:
    return (cnvt_m_in(p[0]), cnvt_m_in(p[1]))

def len(p: tuple[float, float]) -> float:
    return m.sqrt(p[0] ** 2 + p[1] ** 2)

def norm(p: tuple[float, float]) -> tuple[float, float]:
    l = len(p)
    return (p[0] / l, p[1] / l)

def clamp(value: float, Min: float, Max: float):
    return min(max(value, Min), Max)