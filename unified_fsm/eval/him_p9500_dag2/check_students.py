"""Paired autonomous closed-loop replay. PT policy is the only source of actions."""
from replay import *
from distill import complete,validate_replay
def score_students(e):
    check(e);preflight()
    summary={}
    assert len(tags)>0 and len(set(tags))==len(tags)
    for tag in tags:
        assert tag not in summary
        m=read(src/(tag+'.manifest.json'))
        assert m['tag']==tag and m['lock']==complete() and m['actual_runtime_flags']==U and m['pt']==sha(src/(tag+'.pt')) and m['onnx']==sha(src/(tag+'.onnx'))
        assert m['student']==sha(P) and m['teacher']==sha(T) and m['promotable'] is False
        pt=src/(tag+'.pt')
        Path(tag+'.pt').symlink_to(pt)
        x=evaluate(e,tag,Student(pt).cuda().eval())
        err=parity(Student(pt),src/(tag+'.onnx'),x[::4])
        print('STUDENT',tag,err,flush=True)
        assert err<1.e-5
        summary[tag]=dict(metrics=validate_replay(Path.cwd(),tag,pt),parity=err,frames=len(x[::4]))
    write('summary.json',dict(students=summary,lock=complete(),eval_sha=sha(__file__),sim_only=True,continue_training=False,promotable=False))
if __name__=='__main__':
    src=ROOTD/sys.argv[1]
    tags=tuple(sys.argv[2:])
    launch(NE,score_students)
