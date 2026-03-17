from Statehelpers.Stateinterface import State
from Statehelpers.Transition import Transition
from Statehelpers.systemVars import systemVars
#import needed instructions

from Libraries.RobotMover import robotmover
from orighelpers.sir import ir
import time
import math
#import states

from States.Goalstate import Goalstate


class Wallfollow(State):
    def __init__(self,systemvars:systemVars):
        self.done = False
        trans1 = Transition(None, lambda: self.done, [])
        transitions = [trans1]
        super().__init__(transitions, systemvars)

        self.distvalues = [0]*500
        
        self.stable = False
        


    def execute(self) -> Transition:
        print("Executing Wallfollow state")
        c = 0
        state = 0
        while True:
            if c > 10000:
                c = 0
            time.sleep(0.1)
            if state == 0:
                print(ir.getdist()[0])
                self.distvalues[c % 500] = ir.getdist()[0]
                ir.wallControl(0.2,0.11)

       
        
        
        
