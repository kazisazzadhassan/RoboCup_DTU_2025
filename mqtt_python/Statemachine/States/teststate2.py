from Statehelpers.Stateinterface import State
from Statehelpers.Transition import Transition
from Statehelpers.systemVars import systemVars
#import needed instructions

from Libraries.RobotMover import robotmover,calculate_center
import time
import math
#import states
from orighelpers.uservice import service
import threading

from orighelpers.uservice import service
import threading

from States.Goalstate import Goalstate
from Libraries.saruco import aruco, search_id_list, search_id

def stopturn():
    print("stopped")
    service.send("robobot/cmd/T0/servo","2 0 0")

def turnout(out = True):
    if out:
        turnspeed = 100
    else:
        turnspeed = -100
    service.send("robobot/cmd/T0/servo", f"2 {turnspeed} 0")
    threading.Timer(1, stopturn).start()

def stopturn():
    print("stopped")
    service.send("robobot/cmd/T0/servo","2 0 0")

def turnout(out = True):
    if out:
        turnspeed = 100
    else:
        turnspeed = -100
    service.send("robobot/cmd/T0/servo", f"2 {turnspeed} 0")
    threading.Timer(1, stopturn).start()

class teststate2(State):
    def __init__(self,systemvars:systemVars):
        trans1 = Transition(None, lambda: systemvars.timeSinceLastSwap > 2000, [])
        transitions = [trans1]
        super().__init__(transitions, systemvars)


    def execute(self) -> Transition:
        print("Executing state 2")
        while True:
            found , ids, xyz, rotations = search_id_list([10,11,12,13,14,15,16,17])
            
            

            if found:
                print("Found luggage area")
                
                id1 = min(ids)
                id2 = max(ids)

                if id1 == id2:
                    print("only one id found")
                    found = False
                    continue

                succes, center , extra = calculate_center(ids, xyz, rotations)
                
                robotmover.move_to_unload(current=(id1,id2),destination=(10,11),centercords=center ,extra_travel = extra,radius=0.7 , ForcedDirection="left")
                robotmover.driveDist(-0.2, speed=0.2)
                robotmover.timer.join()

                found1 , ids, xyz, rotations = search_id_list([10,11])

                succes,center,extra = calculate_center(ids, xyz, rotations)
                if 16 in ids or 17 in ids:
                    robotmover.move_to_target(center[0],center[1], distfrom=0.2)
                    service.send("robobot/cmd/T0/servo",  f"1 {500} {200}")
                    robotmover.driveDist(-0.4, speed=0.2)
                    robotmover.timer.join()
                    break


        

        return None
        
