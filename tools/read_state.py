import sys;sys.path.insert(0,'.')
from so101_draw.arm import _open_follower
from so101_draw.controller import read_joints
from so101_draw.kinematics import tip_positions
from control.port import PORT
with _open_follower(PORT,'dara_follower') as b:
    for r in ('Torque_Enable','Present_Position','Goal_Position','P_Coefficient','I_Coefficient','D_Coefficient','Present_Load','Present_Temperature','Present_Voltage','Status','Moving','Acceleration','Goal_Velocity','Torque_Limit','CW_Dead_Zone','CCW_Dead_Zone','Minimum_Startup_Force'):
        try: print(r,b.sync_read(r,normalize=False,num_retry=2))
        except Exception as e: print(r,'ERR',e)
    q=read_joints(b);print('deg',q.round(2),'tip',tip_positions(q).round(1))
