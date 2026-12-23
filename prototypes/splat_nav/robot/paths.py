"""Single place for every folder. Scripts start with two lines that import this."""
import os,sys
ROBOT=os.path.dirname(os.path.abspath(__file__))+'/'; ATLAS=os.path.dirname(ROBOT[:-1])+'/atlas/'; CAL=ROBOT+'calibration/results/'; S=ROBOT+'data/'; RUNS=ROBOT+'runs/'; LIVE=RUNS+'_live/'
for d in('../src','calibration','offboard','onboard'): sys.path.insert(0,os.path.normpath(ROBOT+d))
