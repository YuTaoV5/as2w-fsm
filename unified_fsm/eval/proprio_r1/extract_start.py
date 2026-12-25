"""Use only the first contiguous 3 s after the first long hold, 55/2 and wheel 1."""
from check_real import d,l,slots,here,csv,np
cmd=[]
for row in csv.reader(d.open(errors='ignore')):
    if len(row)<119 or row[0]!='DEBUG_LOWCMD' or row[3]!='13' or row[11]!='55': continue
    t=int(row[2])
    if cmd and t>cmd[0][0]+3000:break
    controls={int(row[i]):list(map(float,row[i+2:i+7])) for i in range(7,119,7)}
    assert all(controls[i][1:]==[0,55,2,0] for i in slots)
    assert all(controls[i][2:]==[0,1,0] for i in range(12,16))
    cmd.append([t]+[controls[i][0] for i in slots]+[controls[i][1] for i in [13,12,15,14]])
cmd=np.array(cmd)
assert np.all(np.diff(cmd[:,0])>=0)
start=cmd[0,0]
t=start+np.arange(600)*5
ctrl=cmd[np.searchsorted(cmd[:,0],t,side='right')-1,1:]
assert np.max(t-cmd[np.searchsorted(cmd[:,0],t,side='right')-1,0])<10
states=[]
for line in l.open(errors='ignore'):
    if not line.startswith('LOW_SAMPLE,'):continue
    r=line.split(',')
    if len(r)<110:continue
    if start-10<=int(r[4])<=start+3010:
        states.append([float(r[4])]+[float(r[14+i*6]) for i in slots]+[float(r[15+i*6]) for i in [13,12,15,14]])
states=np.array(states)
assert states.shape[0]>1450
ref=np.stack([np.interp(t+5,states[:,0],x) for x in states[:,1:].T],axis=1)
print('start',start,'max request',abs(ctrl[:,12:]).max(),'over12',int((abs(ctrl[:,12:])>12).sum()))
np.savetxt(here/'start_cmd.txt',ctrl,fmt='%.10g')
np.savetxt(here/'start_ref.txt',ref)
