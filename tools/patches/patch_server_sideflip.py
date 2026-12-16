from pathlib import Path
p=Path('/home/robot/as2w_fsm/as2w_fsm.py')
s=p.read_text(encoding='utf-8')
start=s.index('class SideFlip(Skill):')
end=s.index('class Spin(Skill):')
new=Path('/home/robot/as2w_fsm/sideflip_fix_class.txt').read_text(encoding='utf-8')
s=s[:start]+new+'\n\n'+s[end:]
p.write_text(s,encoding='utf-8')
print('patched', len(s))
