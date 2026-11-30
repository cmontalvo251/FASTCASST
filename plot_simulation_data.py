#!/usr/bin/python3

import matplotlib.pyplot as plt
plt.rcParams.update({'figure.max_open_warning': 0})
import sys
sys.path.append('supplemental_files/')
import os
import numpy as np

try:
    from pdf import *
    #import sixdof as dof
except Exception as me:
    print('ERROR IN IMPORT PDF: ',me)
    print('-----------------------------')
    #print('You need pdf and sixdof from Python.git This is on my Github just git clone that repo and put pdf.py and sixdof.py in this root or add to pythonpath')
    print('You need pdf from Python.git This is on my Github just git clone that repo and put pdf.py in this root or add to pythonpath')
    print('Add something similar to:')
    print('export PYTHONPATH=$PYTHONPATH:$HOME/Git_Repos/Python/pdf/')
    print('to your .bashrc and then run source ~/.bashrc')
    sys.exit()

##TRUNCATION START AND END TIME (Set to negative to turn off)
tstart = -99
tend = -99

def printCodes():
    print('Command is....')
    print('./plot_simulation_data.py # MODEL')
    print('MODEL is either "car","satellite","boat","tank","quadcopter","airplane" or "x8"')
    print('1 = clean, compile FAST++, run and plot')
    print('2 = compile FAST++, run and plot')
    print('3 = run FAST++ and plot')
    print('4 = just plot')
    print('5 = run FASTPy and plot')
    sys.exit()
if len(sys.argv) == 1:
    print('No input arguments given.')
    printCodes()
try:
    counter = int(sys.argv[1])
except:
    counter = 0
if counter !=4:
    try:
        MODEL = sys.argv[2]
    except:
        counter = 0
if counter == 0 or counter > 5 or counter < 0:
    print('Invalid code and/or MODEL')
    printCodes()
if counter == 1:
    print('1 = clean,compile,run and plot')
    counter+=1
    os.system('make clean')
if counter == 2:
    print('2 = compile,run and plot')
    counter+=1
    os.system('rm simonly.exe') #This makes sure we don't run if there's a compilation error
    os.system('make simonly MODEL="'+MODEL+'"')
if counter == 3:
    counter+=1
    print('3 = run and plot')
    os.system('./clean_logs')
    os.system('./simonly.exe '+MODEL+'/')
if counter == 4:
    print('4 = plotting')
if counter == 5:
    print('5 = running python simulation')
    os.system('python3 src/fast.py SIMONLY '+MODEL)

##Create PDF Handle
pp = PDF(0,plt)
#Open File
datafile = open('data/0.csv','r')
logfile = open('logs/0.csv','r')
dataheaders = datafile.readline().split(',')
logheaders = logfile.readline().split(',')
numVars = len(logheaders)
print('Number of Vars = ',numVars)
print(logheaders)
#Grab entire data file
sense_data = []
model_data = []

###SENSOR DATA IN DATA FOLDER
for line in datafile:
    #print('line = ',line)
    row = line.split(',')
    #print('row = ',row)
    if len(row) == numVars:
        #print('len(row) = ',len(row))
        numarray = [float(x) for x in row]
        sense_data.append(numarray)
sense_data = np.array(sense_data)

####MODEL DATA IN LOGS FOLDER
for line in logfile:
    row = line.split(',')
    #print(len(row))
    if len(row) == numVars:
        numarray = [float(x) for x in row]
        model_data.append(numarray)
model_data = np.array(model_data)

#Plot everything
sense_time = sense_data[:,0]
model_time = model_data[:,0]
if tstart > 0:
    istart_sense = np.where(sense_time>tstart)[0][0]
    istart_model = np.where(model_time>tstart)[0][0]
else:
    istart_sense = 0
    istart_model = 0
if tend > 0:
    iend_sense = np.where(sense_time>tend)[0][0]
    iend_model = np.where(model_time>tend)[0][0]
else:
    iend_sense = -1
    iend_model = -1

for x in range(1,numVars):
    fig = plt.figure()
    plti = fig.add_subplot(1,1,1)
    plti.plot(sense_time[istart_sense:iend_sense],sense_data[istart_sense:iend_sense,x],'b',label=dataheaders[x])
    plti.plot(model_time[istart_model:iend_model],model_data[istart_model:iend_model,x],'y',label=logheaders[x])
    plti.set_xlabel('Time (sec)')
    plti.set_ylabel(dataheaders[x][5:]) 
    print(dataheaders[x].replace('\n',''),x)
    plti.grid()
    plti.legend()
    plti.get_yaxis().get_major_formatter().set_useOffset(False)
    plti.get_xaxis().get_major_formatter().set_useOffset(False)
    plt.gcf().subplots_adjust(left=0.18)
    pp.savefig()

###PLOT A X,Y GRAPH
fig = plt.figure()    
plti = fig.add_subplot(1,1,1)
plti.plot(sense_data[istart_sense:iend_sense,1],sense_data[istart_sense:iend_sense,2],'b',label='Sense')
plti.plot(model_data[istart_model:iend_model,1],model_data[istart_model:iend_model,2],'y',label='Model')
plti.set_xlabel('X (m)')
plti.set_ylabel('Y (m)')
plti.grid()
plti.legend()
plti.get_yaxis().get_major_formatter().set_useOffset(False)
plti.get_xaxis().get_major_formatter().set_useOffset(False)
plt.gcf().subplots_adjust(left=0.18)
pp.savefig()


###AND LAT/LON
fig = plt.figure()    
plti = fig.add_subplot(1,1,1)
plti.plot(sense_data[istart_sense:iend_sense,16],sense_data[istart_sense:iend_sense,17],'b',label='Sense')
plti.plot(model_data[istart_model:iend_model,16],model_data[istart_model:iend_model,17],'y',label='Model')
plti.set_ylabel('Longitude (deg)')
plti.set_xlabel('Latitude (deg)')
plti.grid()
plti.legend()
plti.get_yaxis().get_major_formatter().set_useOffset(False)
plti.get_xaxis().get_major_formatter().set_useOffset(False)
plt.gcf().subplots_adjust(left=0.18)
pp.savefig()

###JUST FOR satellite PLOT MOMENTS AND PQR
modelX = model_data[istart_model:iend_model,1]
modelY = model_data[istart_model:iend_model,2]
modelZ = model_data[istart_model:iend_model,3]
REARTH = 6371000 #meters Earth
norm = np.sqrt(modelX[0]**2 + modelY[0]**2 + modelZ[0]**2)
if norm > REARTH:
    fig = plt.figure()
    plti = fig.add_subplot(1,1,1)
    plti.plot(model_time[istart_model:iend_sense],model_data[istart_model:iend_model,10],label='P')
    plti.plot(model_time[istart_model:iend_sense],model_data[istart_model:iend_model,11],label='Q')
    plti.plot(model_time[istart_model:iend_sense],model_data[istart_model:iend_model,12],label='R')
    plti.grid()
    plti.legend()
    plti.set_xlabel('Time (sec)')
    plti.set_ylabel('Angular Velocity (deg/s)')
    pp.savefig()

    if counter == 5: #This is python
        STICK_MAX = 1.0
        STICK_MID = 0.0
        STICK_MIN = -1.0
    else:
        STICK_MAX = 2016.
        STICK_MID = 1500.
        STICK_MIN = 992.
    magt_pwm_signals = model_data[istart_model:iend_model,36:39]
    N = 84
    A = 0.02
    max_current = 0.04
    current = 1000*2*max_current*(magt_pwm_signals - STICK_MID)/(STICK_MAX-STICK_MIN)
    fig = plt.figure()    
    plti = fig.add_subplot(1,1,1)
    #plti.plot(sense_time[istart_sense:iend_sense],control_signals)
    axis = ['L','M','N']
    for i in range(0,3):
        plti.plot(model_time[istart_model:iend_model],current[:,i],label=axis[i])
    plti.grid()
    plti.legend()
    plti.set_xlabel('Time (sec)')
    #plti.set_ylabel('Control Signals (us)')
    plti.set_ylabel('Current (mA)')
    pp.savefig()

    fig = plt.figure()    
    plti = fig.add_subplot(1,1,1)
    rw_pwm_signals = model_data[istart_model:iend_model,39:42]
    RADRW = 0.042  # Radius of reaction wheel (m)
    MAXMOMENT = 0.015  # Maximum momentum Nms
    MASSRW = 0.13  # Mass of reaction wheel (kg)
    MAXTORQUE = 0.004 #Torque (N-m)
    Irw = (MASSRW / 2.0) * RADRW * RADRW
    MAXACCEL = MAXTORQUE / Irw
    MAXOMEGA = MAXMOMENT / Irw
    #print('TEST = ',1000*2*MAXTORQUE*(STICK_MAX - STICK_MID)/(STICK_MAX-STICK_MIN))
    #print('TEST=',np.max(np.max(rw_pwm_signals)))
    moments = 1000*2*MAXTORQUE*(rw_pwm_signals - STICK_MID)/(STICK_MAX-STICK_MIN)
    #print('TESTMOM=',np.max(np.max(moments)))
    #plti.plot(sense_time[istart_sense:iend_sense],control_signals)
    axis = ['L','M','N']
    for i in range(0,3):
        plti.plot(model_time[istart_model:iend_model],moments[:,i],label=axis[i])
    plti.grid()
    plti.legend()
    plti.set_xlabel('Time (sec)')
    #plti.set_ylabel('Control Signals (us)')
    plti.set_ylabel('RW Torque (mN-m)')
    pp.savefig()

    senseX = sense_data[istart_sense:iend_sense,1]
    senseY = sense_data[istart_sense:iend_sense,2]
    senseZ = sense_data[istart_sense:iend_sense,3]
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')
    ax.plot(modelX/REARTH,modelY/REARTH,modelZ/REARTH,'r-')
    ax.plot(modelX/REARTH,modelY/REARTH,modelZ/REARTH,'g-')
    ax.scatter(modelX[0]/REARTH,modelY[0]/REARTH,modelZ[0]/REARTH,'r*',s=20)
    u, v = np.mgrid[0:2*np.pi:20j, 0:np.pi:10j]
    ax.set_xlabel('X (meters/R)')
    ax.set_ylabel('Y (meters/R)')
    ax.set_zlabel('Z (meters/R)')
    xsph = np.cos(u)*np.sin(v)
    ysph = np.sin(u)*np.sin(v)
    zsph = np.cos(v)
    ax.plot_wireframe(xsph,ysph,zsph,color='blue')
    pp.savefig()

#Close file
datafile.close()
#Close PDF
pp.close()
