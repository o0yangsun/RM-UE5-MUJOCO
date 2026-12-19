"""RMUC field axes in metres, measured from the arena visual mesh (MJ coordinates)."""
import math
import numpy as np

h=math.sqrt(.5)
FRAME=np.array([[h,h,0],[-h,h,0],[0,0,1]])
RUNE=np.array([0.,0.,2.6])
ORIGINS={43:RUNE}
NORMAL={}
ARM={}
PEG={}
for side,sign in enumerate((1,-1)):
    ORIGINS[44+side]=np.array([sign*3.100,sign*3.891,1.460])
    for k in range(3):
        angle=2*math.pi*k/3
        n=sign*np.array([math.cos(angle),math.sin(angle),0])
        index=46+side*3+k
        NORMAL[index]=n
        ORIGINS[index]=np.array([11.624*sign,0,.782])+.253*n
    def world(x,y,z):
        return FRAME @ [sign*x-.003,sign*y,z]
    shoulder=world(-.192,.861,.778)
    elbow=world(-.135,.724,1.382)
    wrist=world(-.092,.242,1.032)
    core=world(.206,.283,1.153)
    ARM[side]=[shoulder,elbow,wrist,core]
    # CAD pin end, measured at the assembly marker in the initial pose.
    PEG[side]=world(.391,.284,.942)
    ORIGINS[70+side]=world(.282,.284,.942)
    ORIGINS[72+side]=ORIGINS[70+side].copy()
    for i,q in enumerate([core,shoulder,elbow]):
        ORIGINS[52+side*3+i]=q
    for k in range(6):
        a=math.pi*k/3+.025
        index=58+6*side+k
        n=np.array([0.,sign*math.sin(a),math.cos(a)])
        NORMAL[index]=n
        ORIGINS[index]=np.array([sign*13.201,sign*6.553,.528])+.148*n

# Separate reusable training unit, parked outside the arena until requested.
TRAIN_CELL=74
ORIGINS[TRAIN_CELL]=np.array([-50.,0.,-10.])
NORMAL[TRAIN_CELL]=NORMAL[58].copy()
