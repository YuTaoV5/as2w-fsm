import sys,runpy,mujoco.viewer as v,time
sys.path.insert(0,'.')
sync=v.Handle.sync
count=0
def check(self,*args,**kwargs):
 global count
 sync(self,*args,**kwargs)
 count+=1
 if count==15:self.close()
v.Handle.sync=check
sys.argv=['unified_fsm.py','--no-gamepad','--lane','flat','--log-csv','../evidence/window.csv']
runpy.run_path('unified_fsm.py',run_name='__main__')
time.sleep(1)
assert count>=15
print('VIEWER_OK',count)
