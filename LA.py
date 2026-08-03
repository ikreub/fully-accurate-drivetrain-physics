import math as m
import random as rn



def apply_func(func, L1, L2):
    return [func(L1[i], L2[i]) for i in range(len(L1))]

class matrix:
    def __init__(self, dimension: tuple[float, float], matrix = 0, random: bool = False):
        if(matrix == 0):
            self.D = dimension
            if(random):
                self.V = [[rn.randint(-9, 9) for j in range(dimension[0])] for i in range(dimension[1])]
            else:
                self.V = [[1 if i == j else 0 for j in range(dimension[0])] for i in range(dimension[1])]
        else:
            self.D = (len(matrix[0]), len(matrix))
            self.V = matrix

    def print(self, accuracy: float = 0):
        for i in range(self.D[1]):
            for j in range(self.D[0]):
                print(f'{self.V[i][j]:2.{accuracy}f} ', end= '')
            print('')
        print('')

    def set_val(self, i: float, j: float, n: float):
        self.V[j][i] = n

    def transpose(self):
        C = matrix((self.D[1], self.D[0]))
        for i in range(self.D[0]):
            for j in range(self.D[1]):
                C.V[i][j] = self.V[j][i]
        return C

    def multiply(self, B: matrix):
        E = B.transpose()
        C = matrix((self.D[0], B.D[1]))
        for i in range(self.D[0]):
            for j in range(B.D[1]):
                C.V[i][j] = sum([i * j for i, j in zip(self.V[i], E.V[j])])
        return C

    def inverse(self):
        B = matrix(self.D)
        C = matrix(self.D, self.V.copy())
        for i in range(min(self.D[0], self.D[1])):
            for j in range(min(self.D[0], self.D[1])):
                if(i != j):
                    if(C.V[j][i] != 0):
                        def func(a: float, b: float):
                            return a * C.V[i][i] - b * C.V[j][i]
                        B.V[j] = apply_func(func, B.V[j], B.V[i])
                        C.V[j] = apply_func(func, C.V[j], C.V[i])
        for i in range(min(self.D[0], self.D[1])):
            if(C.V[i][i] != 1):
                def func1(a: float, b: float):
                    return a / C.V[i][i]
                B.V[i] = apply_func(func1, B.V[i], B.V[i])
        return B