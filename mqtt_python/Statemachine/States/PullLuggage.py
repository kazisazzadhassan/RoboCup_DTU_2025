from Statehelpers.Stateinterface import State
from Statehelpers.Transition import Transition
from Statehelpers.systemVars import systemVars

#import needed instructions
import numpy as np
import time
import threading
import random as rand

#import states

from Libraries.saruco import SAruCo
from Libraries.RobotMover import robotmover

from orighelpers.uservice import service
from orighelpers.sedge import edge
from orighelpers.sir import ir
from Libraries.saruco import imageAnalysis, search_id_list,search_id
from States.DriveToCube import DriveToCube

def stopturn():
   
    service.send("robobot/cmd/T0/servo","2 0 0")
    
def turnout(out = True):
    if out:
        turnspeed = 500
    else:
        turnspeed = -500
    service.send("robobot/cmd/T0/servo", f"2 {turnspeed} 0")
    threading.Timer(1, stopturn).start()

class PullLuggage(State):
    def __init__(self,systemvars:systemVars):
        
        trans1 = Transition(DriveToCube, lambda: systemvars.var1 == 1 or self.systemvars.var2 > 10, []) # initialize with next state, condition as a lambda function and instruction

        transitions = [trans1]
        super().__init__(transitions, systemvars)
        
        self.distvalues = [0]*10
        
        self.stable = False
    def execute(self) -> Transition:
        print("Executing state Pullluggage")
        time.sleep(1)
        state = 0
        c = 0
        service.send("robobot/cmd/T0/servo","1 500 0")
        starttime = time.time_ns()/1000000
        lastfound = 0
        turnout(False)
        mindist = 2
        robotmover.driveDist(0.5, speed=0.2)
        robotmover.timer.join()
        while True:
            time.sleep(0.01)
            if c > 1000000:
                c = 0
            
            self.systemvars.var2 = time.time()/1000000 - starttime
            print(state)
            
            
            if state == 0:
               
              
                if not edge.lineValid:
                    print("line not valid")
                    state = 0.2
                    continue
            if state == 0.1:
                if (time.time_ns() - lastfound)/1000000 > 1000:
                    print("starting move agin-----")
                   
                    edge.setslow()
                    edge.lineControl(0.12, 0.0)
                    

     
                foundcube, _ , xyz , rotations=  search_id_list([20,53,5])

                if foundcube: # if the train is exactly in front of us, stop driving to avoind wrong distance

                    if abs(xyz[0][1]) < 0.2:
                        print("found cube and setting time-------------------")
                        edge.lineControl(0.0,0.0)
                        robotmover.stopmove()
                        lastfound = time.time_ns()

                if ir.getdist()[1] < 0.5 : # if the distance is less than 0.5m and the cube has not been found for 2 seconds
                   
                 
                    edge.lineControl(0.0,0.0)
                    while abs(ir.getdist()[1] - 0.5) > 0.01:
                        print(ir.getdist()[1])
                        robotmover.driveDist(ir.getdist()[1] - 0.5,speed=0.08)
                        robotmover.timer.join()
                        time.sleep(0.3)

                    state = 1
                    edge.lineControl(0.0,0.0)
                    robotmover.stopmove()
                    robotmover.turn(np.pi/7,0,1)
                    robotmover.timer.join()
                    
                    

            elif state == 0.2:
                robotmover.turn(np.pi/2,0,1)
                robotmover.timer.join()
                robotmover.driveDist(ir.getdist()[1] - 0.2,speed=0.15)
                robotmover.timer.join()
                service.send("robobot/cmd/ti/rc","-0.2 0.0 ")   
                while not edge.lineValid:
                    time.sleep(0.05)
                    pass
                print("line valid")
                robotmover.stopmove()
                robotmover.turn(-np.pi/2,0,1)
                robotmover.timer.join()
                state = 0.1

                    

            elif state == 1:
                print("state1")
                
                while True:
                    foundcube, _,_,_ =  search_id_list([20,53,5])

                    #print(foundcube)
                    
                    if foundcube:
                        lastfound = time.time_ns()
                    
                    elif (time.time_ns() - lastfound)/1000000 > 2000:
                        break
                
                robotmover.turn(np.pi/2-np.pi/7,0.5,1)
                service.send("robobot/cmd/T0/servo","1 -500 0")
                robotmover.timer.join()
                robotmover.driveDist(0.1)
                turnout()
                robotmover.timer.join()
                


                state = 2
                
            elif state == 2:
                
               
                ir.wallControl(0.2,0.11)
                mindist = min(ir.getdist()[0],mindist)
                
                if ir.getdist()[0] < 0.095:

                    print("stopping")
                    time.sleep(1.5)
                    robotmover.stopmove()
                    ir.wallControl(0,0)
                    turnout(False)
                    state = 3

            elif state == 3:
                
                robotmover.turn(np.pi,0.25,0.7)
                robotmover.timer.join()
                robotmover.turn(np.pi/2,0,1)
                robotmover.timer.join()
                state = 4
                
            elif state == 4:
                self.systemvars.var1 = 1
                print(f"mindist value: {mindist}------------------")

            trans_out = self.checkIfDone()
            if trans_out != None:
                return trans_out
