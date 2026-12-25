from pathlib import Path
import sys, numpy as np,mujoco as mj
sys.path.insert(0,'.')
import unified_fsm as U
a=U.UnifiedFSM(lane='flat')
a._enter_walk('w3l_2000')
b=U.H.StrictRunner(str(Path.home()/'as2w-op-runs-20261217/him_w2_unified_s601_r01/w3_r05/worlds/w3_world.xml'),a.w3_2000.c)
m,n=a.sim.model,b.model
for key in ['timestep','cone','iterations','integrator','impratio','tolerance','solver','gravity']:
 print('option',key,getattr(m.opt,key),getattr(n.opt,key))
for key in ['body_pos','body_mass','body_inertia','body_iquat','body_ipos','jnt_axis','jnt_range','dof_armature','dof_frictionloss','dof_damping','actuator_ctrlrange','actuator_gainprm','actuator_biasprm','actuator_forcerange']:
 x,y=[getattr(j,key) for j in [m,n]]
 if key.startswith('body'):x=np.array([x[m.body(n.body(i).name).id] for i in range(1,18)]);y=y[1:18]
 print(key,np.max(abs(x-y)))
for j,name in [(m,'ground'),(n,'floor')]:
 for k in [name,'FL_foot_wheel_cyl','FL_foot_mesh_col']:
  g=j.geom(k);print(k,g.friction,g.solref,g.solimp,g.priority,g.solmix)
