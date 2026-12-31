import numpy as np
import scipy as sp
import robot as rb

def angle2range(z):
    while z > np.pi:
        z -= 2 * np.pi
    while z <= -np.pi:
        z += 2 * np.pi
    return z

def simulacion(modo):
    if modo == 'std':        
        #Initial pose of the robot (random)
        start = np.array(np.random.uniform(-10,10,2), np.float32)#[0,0,0], np.float32)
        start = np.append(start, np.random.uniform(-np.pi,np.pi,1))
        #start = np.append(start, np.array([0,0,0,0], np.float32))

        #Comprobamos que la distancia a recorrer sea lo suficientemente grande (d>14)
        d = 0
        while d < 14:
            # If no point inside [-9,9]^2 can be 14 m away from the start,
            # no valid goal will ever be drawn, so redraw the start instead.
            smax = np.sqrt((abs(start[0]) + 9)**2 + (abs(start[1]) + 9)**2)
            if smax < 14:
                start = np.array(np.random.uniform(-10,10,2), np.float32)
                start = np.append(start, np.random.uniform(-np.pi,np.pi,1))
                continue
            goal = np.array(np.random.uniform(-9,9,2), np.float32)
            #goal = np.append(goal, 0)#np.random.uniform(-np.pi,np.pi,1))
            d = np.sqrt((goal[0]-start[0])**2 + (goal[1]-start[1])**2)
            goal = np.append(goal, angle2range(np.arctan2(goal[1]-start[1], goal[0]-start[0])))
        
        print("\nLa distancia a recorrer es ", d)
        tf = 20.0                # Simulation time with the controller mode
    else:
        start = np.array([0,0,np.pi/2], np.float32)
        goal = np.array([0,0,0], np.float32)
        tf = 5.0                # Smaller simulation time since the behavior is the same throughout the experiment

    # Custom params for the simulation
    KR = 1.6
    Kr = 1
    l = 2
    w = 1.4
    r = 0.3 #wheel radius (m)

    #                      w1-------w2    -
    #                      |        |     |
    #                      |        |     |
    #                      |        |     |     -
    #                      |        |     |  l  |
    #                      |        |     |     | a = l/2
    #                      |        |     |     |
    #                      w3-------w4    -     -
    #                               
    #                      |--------|
    #                          w
    #                      |----|
    #                         b = w/2

    rob = rb.MecanumRobot(modo, goal, r, l, w, KR, Kr)
    print("MecanumRobot inicializado...")

    # Simulation parameter
    dt = 0.1                 # Simulation time step
    steps = int(tf/dt) + 1   # Number of time steps

    # Time steps to sample the trajectory
    T = np.linspace(0, tf, steps)
    # Trajectory of the robot (integral)
    X = sp.integrate.odeint(rob, start, T)

    # odeint evaluates the robot at its own internal times (repeats, steps
    # back and overshoots). Resample the wheel speeds at the plotting times T.
    rob.wheelsW = []
    for t, x in zip(T, X):
        rob.controller(x, t)

    if modo == 'std':
        reached = np.array(X[-1], np.float32)  # copy: X[-1] is a view into X
        reached[2] = angle2range(reached[2])
        print("Start: ", start)
        print("Goal: ", goal)
        print("Reached: ", reached)

    # Create a GUI object to visualise the results
    gui = rb.GraphicsRobot(rob)
    # See trajetory animation
    gui.AnimateTrajectory(T, X, start, goal)
    # See individual variables as a function of time
    gui.PlotVariables(T, X)
    # See the 2D trajectory of the robot with initial and final pose
    gui.PlotTrajectory(X)
    # See how the wheel angular velocities evolve
    gui.PlotWheelVelocities()

def menu():
    while True:
        
        print("\nMenu:")
        print("1. Simulacion estandar")
        print("2. Movimientos predefinidos")
        print("3. Salir del programa")
        choice = input("Enter your choice: ")

        if choice == '1':
            simulacion('std')

        elif choice == '2':
            while True:
                print("\nMovimientos predefinidos:")
                print("1. Cardinales")
                print("2. Diagonales")
                print("3. Rotatorios")
                print("4. Volver al anterior menu")
                choice = input("Enter your choice: ")

                if choice == '1':
                    while True:
                        print("\nCardinales:")
                        print("1. Frente")
                        print("2. Atrás")
                        print("3. Izquierda")
                        print("4. Derecha")
                        print("5. Volver al anterior menu")
                        choice = input("Enter your choice: ")

                        if choice == '1':
                            simulacion(0)
                        elif choice == '2':
                            simulacion(1)
                        elif choice == '3':
                            simulacion(2)
                        elif choice == '4':
                            simulacion(3)
                        elif choice == '5':
                            break
                        else:
                            print("Invalid choice. Please try again.")

                elif choice == '2':
                    while True:
                        print("\nDiagonales:")
                        print("1. Frente Izquierda")
                        print("2. Frente Derecha")
                        print("3. Atrás Izquierda")
                        print("4. Atrás Derecha")
                        print("5. Volver al anterior menu")
                        choice = input("Enter your choice: ")

                        if choice == '1':
                            simulacion(4)
                        elif choice == '2':
                            simulacion(5)
                        elif choice == '3':
                            simulacion(6)
                        elif choice == '4':
                            simulacion(7)
                        elif choice == '5':
                            break
                        else:
                            print("Invalid choice. Please try again.")

                elif choice == '3':
                    while True:
                        print("\nRotatorios:")
                        print("1. Rotar sobre si mismo")
                        print("2. 0,1,1")
                        print("3. 1,0,1")
                        print("4. 1,1,1")
                        print("5. Volver al anterior menu")
                        choice = input("Enter your choice: ")

                        if choice == '1':
                            simulacion(8)
                        elif choice == '2':
                            simulacion(9)
                        elif choice == '3':
                            simulacion(10)
                        elif choice == '4':
                            simulacion(11)
                        elif choice == '5':
                            break
                        else:
                            print("Invalid choice. Please try again.")

                elif choice == '4':
                    break
                
                else:
                    print("Invalid choice. Please try again.")
        
        elif choice == '3':
            break

        else:
            print("Invalid choice. Please try again.")

if __name__ == '__main__':
    menu()