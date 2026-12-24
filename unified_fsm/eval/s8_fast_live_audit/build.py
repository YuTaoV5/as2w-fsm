from pathlib import Path
import subprocess
p=Path('getup.hpp').read_text().replace('fold[3*i]=0;', 'fold[3*i]=(i%2?hip:-hip);')
for name in ['candidate','fast']:
 if name=='fast':
  p=p.replace('case SOFTEN:case HOLD:', '''case SOFTEN:case HOLD:
            if(omega>.42 || wv>1.3 || v>.85 || up<.975){go(CONFIRM,stand,.18); break;}''')
  p=p.replace('fold[3*i]=(i%2?hip:-hip);','fold[3*i]=(i%2?.18:-.18);').replace('phase==CAPTURE || phase==FOLD','phase==CAPTURE || (phase==FOLD && t<.72)')
  p=p.replace(')/1.60',')/1.75').replace('rate=1.60','rate=1.75')
  for a,b in [('fold,1.6','fold,.88'),('RISE,stand,2.0','RISE,stand,1.16'),('t>=.82','t>=.42'),('(t-.42)/.38','(t-.12)/.29'),('SOFTEN,stand,1.2','SOFTEN,stand,.56')]:
   assert a in p
   p=p.replace(a,b)
 Path(name+'.hpp').write_text(p)
 subprocess.run(['g++','-x','c++','-std=c++17','-O2','-shared','-fPIC','-','-o',name+'.so'],input=Path('s8_capi.cpp').read_text().replace('getup.hpp',name+'.hpp'),text=True,check=True)
