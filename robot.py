import numpy as np
import matplotlib.patches as patches
import matplotlib.pyplot as plt

class MecanumRobot:
    def __init__(self, modo, goal, r, l, w, KR, Kr):
        self.modo = modo
        self.printed = 0
        self.goal = goal
        self.r = r
        self.l = l
        self.w = w
        self.KR = KR
        self.Kr = Kr
        self.vmax = 1
        self.wmax = 0.4
        self.wheelsW = []

    # This method returns the time derivative of the system
    def __call__(self, x, t):
        u = self.controller(x, t)
        return np.array([u[0]*np.cos(x[2]) - u[1]*np.sin(x[2]), u[0]*np.sin(x[2]) + u[1]*np.cos(x[2]), u[2]], np.float32)

    # This method brings any angle to the range (-pi,pi]
    def angle2range(self, z):
        while z > np.pi:
            z -= 2 * np.pi
        while z <= -np.pi:
            z += 2 * np.pi
        return z

    def controller(self, x, t):
        # u[0]-> uf
        # u[1]-> ul                 ^ uf
        # u[2]-> w                  |
        #                      w1---|---w2    -
        #                      |    |   |     |
        #                      |    |   |     | l
        #                  ul  |    |   |     |     -
        #                  <---|-----   |     |     |
        #                      |        |     |     | a = l/2
        #                      |        |     |     |
        #                      w3-------w4    -     -
        #                               
        #                      |--------|
        #                             w
        #                      |----|
        #                         b = w/2

        u = np.array([0, 0, 0], np.float32)

        #Controlador
        if self.modo == 'std':
            d = np.sqrt((self.goal[0]-x[0])**2 + (self.goal[1]-x[1])**2)
            theta = self.angle2range(np.arctan2(self.goal[1]-x[1], self.goal[0]-x[0]) - self.angle2range(x[2]))

            if d == 0:
                u[0] = 0
                u[1] = 0
            elif d <= (self.KR + self.Kr):
                u[0] = (d/(self.KR + self.Kr))*np.cos(theta)#*self.vmax
                u[1] = (d/(self.KR + self.Kr))*np.sin(theta)#*self.vmax
            else:
                u[0] = self.vmax*np.cos(theta)
                u[1] = self.vmax*np.sin(theta)
            u[2] = self.wmax*np.sin(theta)
            
        #Movimientos preseleccionados
        elif self.modo == 0:
            u = np.array([1, 0, 0], np.float32)
        elif self.modo == 1:
            u = np.array([-1, 0, 0], np.float32)
        elif self.modo == 2:
            u = np.array([0, 1, 0], np.float32)
        elif self.modo == 3:
            u = np.array([0, -1, 0], np.float32)   
        elif self.modo == 4:
            u = np.array([1, 1, 0], np.float32)
        elif self.modo == 5:
            u = np.array([1, -1, 0], np.float32)
        elif self.modo == 6:
            u = np.array([-1, 1, 0], np.float32)
        elif self.modo == 7:
            u = np.array([-1, -1, 0], np.float32)
        elif self.modo == 8:
            u = np.array([0, 0, 1], np.float32)
        elif self.modo == 9:
            u = np.array([0, 1, 1], np.float32)
        elif self.modo == 10:
            u = np.array([1, 0, 1], np.float32)
        elif self.modo == 11:
            u = np.array([1, 1, 1], np.float32)

        w1 = (u[0] - u[1] - (self.l/2+self.w/2)*u[2])/self.r
        w2 = (u[0] + u[1] + (self.l/2+self.w/2)*u[2])/self.r
        w3 = (u[0] + u[1] - (self.l/2+self.w/2)*u[2])/self.r
        w4 = (u[0] - u[1] + (self.l/2+self.w/2)*u[2])/self.r

        self.wheelsW.append([t,w1,w2,w3,w4])

        if self.modo != 'std' and self.printed == 0:
            print("\nW1:", w1, "  W2:", w2, "  W3:", w3, "  W4:", w4)
            self.printed = 1        

        return u

class GraphicsRobot:
    def __init__(self, rob, range = np.array([[-10,-10],[10,10]], np.float32), dt = 0.1):
        self.range = range
        self.dt = dt
        self.l = rob.l
        self.w = rob.w
        self.r = rob.r
        self.KR = rob.KR
        self.Kr = rob.Kr
        self.modo = rob.modo
        self.wheelsW = rob.wheelsW

    def PlotRobot(self, x, kr_draw=False):
        p = x[0:2]
        z = x[2]
        u = np.array([np.cos(z), np.sin(z)], np.float32)
        up = np.array([-np.sin(z), np.cos(z)], np.float32)
        p0 = p + self.l/2 * u + self.w/2 * up
        p1 = p + self.l/2 * u - self.w/2 * up
        p2 = p - self.l/2 * u - self.w/2 * up
        p3 = p - self.l/2 * u + self.w/2 * up
        R = np.array([p0, p1, p2, p3], np.float32)
        r = patches.Polygon(R)
        ax = plt.gca()
        ax.add_patch(r)

        m0 = p + self.l * u * 0.8
        m1 = p + self.l/3 * u + self.w/2 * up
        m2 = p + self.l/3 * u - self.w/2 * up
        M = np.array([m0, m1, m2], np.float32)
        m = patches.Polygon(M, closed=True, fill='red', edgecolor='red', linewidth=1.5)
        ax.add_patch(m)

        # Define coordinates of the 4 small rectangles
        r1 = np.array([p0 + self.r * u + self.r/2 * up, p0 + self.r * u - self.r/2 * up, p0 - self.r * u - self.r/2 * up, p0 - self.r * u + self.r/2 * up])
        r2 = np.array([p1 + self.r * u + self.r/2 * up, p1 + self.r * u - self.r/2 * up, p1 - self.r * u - self.r/2 * up, p1 - self.r * u + self.r/2 * up])
        r3 = np.array([p2 + self.r * u + self.r/2 * up, p2 + self.r * u - self.r/2 * up, p2 - self.r * u - self.r/2 * up, p2 - self.r * u + self.r/2 * up])
        r4 = np.array([p3 + self.r * u + self.r/2 * up, p3 + self.r * u - self.r/2 * up, p3 - self.r * u - self.r/2 * up, p3 - self.r * u + self.r/2 * up])

        # Create patches for the 4 small rectangles and add them to the plot
        r1_patch = patches.Polygon(r1, closed=True, fill='black', edgecolor='black', linewidth=3)
        r2_patch = patches.Polygon(r2, closed=True, fill='black', edgecolor='black', linewidth=3)
        r3_patch = patches.Polygon(r3, closed=True, fill='black', edgecolor='black', linewidth=3)
        r4_patch = patches.Polygon(r4, closed=True, fill='black', edgecolor='black', linewidth=3)
        ax.add_patch(r1_patch)
        ax.add_patch(r2_patch)
        ax.add_patch(r3_patch)
        ax.add_patch(r4_patch)

        if self.modo == 'std' and kr_draw == True:
            circle = patches.Circle(p, self.KR, fill=False, edgecolor='blue', linewidth=2)
            ax.add_patch(circle)
            # Add label "KR" next to the circle
            ax.text(p[0] - 2.5*self.KR, p[1], f'KR = {self.KR}', ha='center', va='center', fontsize=12, color='Blue')

        return r
        
    def PlotTrajectory(self, X):
        plt.figure(500)
        plt.plot(X[:,0], X[:,1], color='black')
        plt.gca().add_patch(self.PlotRobot(X[0,:]))
        plt.gca().add_patch(self.PlotRobot(X[-1,:]))
        plt.draw()
        plt.grid()
        plt.xlabel('x')
        plt.ylabel('y')
        plt.waitforbuttonpress(0)
        plt.close('all')

    def PlotVariables(self, T, X):
        plt.figure(300)
        sz = X[0,:].size
        fix, ax = plt.subplots(sz)
        ax[0].plot(T, X[:,0])
        ax[0].grid()
        ax[0].set_xlabel('t')
        ax[0].set_ylabel('x')

        ax[1].plot(T, X[:,1])
        ax[1].grid()
        ax[1].set_xlabel('t')
        ax[1].set_ylabel('y')

        ax[2].plot(T, X[:,2])
        ax[2].grid()
        ax[2].set_xlabel('t')
        ax[2].set_ylabel('theta')

        plt.waitforbuttonpress(0)
        plt.close()
    
    def AnimateTrajectory(self, T, X, start, goal):
        #plt.figure(200)
        dx = goal[0] - start[0]
        dy = goal[1] - start[1]
        angle = np.arctan2(dy, dx)
        x = goal[0] + 2 * np.cos(angle)
        y = goal[1] + 2 * np.sin(angle)

        # Draw filled polygon for the trajectory
        m0 = start[0:2]
        m1 = [x, y]
        M = np.array([m0, m1], np.float32)
        m = patches.Polygon(M, closed=True, fill='red', edgecolor='black', linewidth=1.5)
        
        if self.modo == 'std':
            # Draw start and goal points with labels
            start_circle = patches.Circle((start[0], start[1]), radius=0.1, facecolor='green', edgecolor='none')
            goal_circle = patches.Circle((goal[0], goal[1]), radius=0.1, facecolor='red', edgecolor='none')

        # Draw robot state
        for ii in range(len(T)):
            plt.cla()
            x = X[ii,:]
            plt.gca().add_patch(m)
            plt.gca().add_patch(self.PlotRobot(x, kr_draw=True))

            if self.modo == 'std':
                plt.gca().add_patch(start_circle)
                plt.text(start[0] + 1, start[1] - 0.6, "START", ha="center", va="center", color="green")
                plt.gca().add_patch(goal_circle)
                plt.text(goal[0] + 2, goal[1] - 0.6, "GOAL", ha="center", va="center", color="red")
                # Draw hollow circle around goal point
                goal_circle_hollow = patches.Circle((goal[0], goal[1]), radius=self.Kr, fill=False, edgecolor='black', linewidth=1.5)
                plt.gca().add_patch(goal_circle_hollow)
                plt.text(goal[0] + self.Kr + 0.2, goal[1], f'Kr = {self.Kr}', ha="left", va="center", color="black")  # Add label for Kr

            plt.xlim([self.range[0,0], self.range[1,0]])
            plt.ylim([self.range[0,1], self.range[1,1]])
            plt.grid()
            plt.xlabel('x')
            plt.ylabel('y')
            plt.title(f'{T[ii]:.2f}/{T[-1]}')
            plt.pause(self.dt)
        plt.waitforbuttonpress(0)
        plt.close()

    def PlotWheelVelocities(self):
        data = self.wheelsW

        time = [arr[0] for arr in data]

        plt.figure(300)
        sz = len(data[0]) - 1
        fix, ax = plt.subplots(sz)

        ax[0].plot(time, [arr[1] for arr in data])
        ax[0].grid()
        ax[0].set_xlabel('t')
        ax[0].set_ylabel('W1')

        ax[1].plot(time, [arr[2] for arr in data])
        ax[1].grid()
        ax[1].set_xlabel('t')
        ax[1].set_ylabel('W2')

        ax[2].plot(time, [arr[3] for arr in data])
        ax[2].grid()
        ax[2].set_xlabel('t')
        ax[2].set_ylabel('W3')

        ax[3].plot(time, [arr[4] for arr in data])
        ax[3].grid()
        ax[3].set_xlabel('t')
        ax[3].set_ylabel('W4')

        plt.waitforbuttonpress(0)
        plt.close()