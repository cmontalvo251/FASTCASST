import numpy as np

class FORCES():

    def __init__(self,mass,I):
        ##Define mass properties
        self.mass = mass
        self.I = I

    def ForceMoment(self,time,state,commands):
        Force = np.asarray([0,0,0])
        Moment = np.asarray([0,0,0])

        # Friction Parameters
        d = 0.13335  # (m) - From wheel to center
        Vmax = 6.0  # (m/s) Max speed

        # Extract Actuator Values
        motor1 = commands[0]
        motor2 = commands[1]

        # Extract States 
        x = state[0]
        u = state[7]
        v = state[8]
        w = state[9]
        p = state[10]
        q = state[11]
        r = state[12]

        # Calculate Forces
        force_max = 150.0 #to make boat go faster
        force1 = force_max*motor1
        force2 = force_max*motor2
        force = force1 + force2
        xforce = force - 10 * u
        yforce = -120.0 * v
        zforce = 0.0 #Since there's no gravity

        # Calculate Moments
        width = 3.5
        Nmoment = (force1-force2)*width/2 - 60.0 * r

        # Populate Forces
        Force[0] += xforce
        Force[1] += yforce
        Force[2] += zforce

        # Populate Moments
        Moment[0] += 0.0
        Moment[1] += 0.0
        Moment[2] += Nmoment

        return Force,Moment
