import csv,sys
for f in sys.argv[1:]:
 a=list(csv.DictReader(open(f)))
 for m in sorted(set(r['model'] for r in a)):
  for n in sorted(set(r['steps'] for r in a)):
   b=[r for r in a if r['model']==m and r['steps']==n]
   print(m,n,len(b),sum(int(r['ok']) for r in b),sum(r['cause']=='fall' for r in b),sum(int(r['ok']) and float(r['side'])<=.2 for r in b))
   for y in ['0','10','-10','15','-15']:
    c=[r for r in b if r['yaw']==y]
    if c:print(y,len(c),sum(int(r['ok']) for r in c),sum(r['cause']=='fall' for r in c))
