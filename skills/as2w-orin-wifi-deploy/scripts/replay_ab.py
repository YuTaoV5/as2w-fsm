"""Reproduce the frozen r01 A/B fixture only. No network, no keyboard control."""
import argparse, hashlib, json, math, os, subprocess, sys
from pathlib import Path
from check_policy import inspect, require

PINNED={
 'ab_core.py':'9e3badcb931300750d2d3f1ddf484ec51250c29e69d722603f046c4d23f90439',
 'test_ab.py':'747662fb3f7f985858fb1dcfcd4e64de4df2dff23a557c814a2e91f1687c306d',
 'sim_ab.py':'4aba5bb98fdebd83bc59181f64443b0c48ac4a2347501f2ac62f0edb28522bb5',
 'shadow.py':'e39f01b93f0be534076410528076468c9e743b6790ab30f202692d5dc09e079e',
 'repro/controller.py':'fc2321097592844c551fdf9cf588e56be35bf3e8e3db7faff010394fbe4b9d14',
 'repro/evaluate.py':'69a24d15cb32263ff8b6f7bbb49fe9e1d3d9aa28104daf2d041e30310d943064',
}

def replay(repo):
    dep=repo/'04-部署'
    bundle=(dep/'H3D2251-Orin-AB-r01').resolve(strict=True)
    info=inspect(bundle)
    for name,pin in PINNED.items():
        require(hashlib.sha256((bundle/name).read_bytes()).hexdigest()==pin,'fixture changed: '+name)
    env=dict(os.environ,PYTHONPATH=str((dep/'H3D2251-AB-Windows-runtime').resolve(strict=True)),
             PYTHONDONTWRITEBYTECODE='1',PYTHONUTF8='1')
    for args in (['test_ab.py','-v'],['sim_ab.py','--test']):
        r=subprocess.run([sys.executable,'-B',*args],cwd=bundle,env=env,
                         capture_output=True,timeout=180,encoding='utf-8')
        print(r.stderr,file=sys.stderr)
        require(r.returncode==0,'failed: '+args[0])
        if args[0]=='test_ab.py':
            require('Ran 9 tests' in r.stderr and r.stderr.rstrip().endswith('OK'),'test set incomplete')
            print(r.stdout,file=sys.stderr)
    data=json.loads(r.stdout)
    trials=data['runs']
    require(data['scope']=='SIM_ONLY' and [x['seed'] for x in trials]==list(range(101,107)),'trials')
    require(data['mujoco']=='3.5.0' and 0<=data['max_action_error']<5e-5,'PT/ONNX or engine')
    for row in trials:
        require(row['brake'] is True and row['wheel_target_rad_s']==0 and row['min_up']>.70,'transition')
        require(len(row['delta_rad'])==12 and all(math.isfinite(v) for v in row['delta_rad']),'delta')
        require(math.isclose(row['q_target_jump_rad'],max(map(abs,row['delta_rad']))),'jump')
    data.update(policy_id=info['policy_id'],motion_authorized=False,holds=info['holds'],
                onnx=info['sha256']['model/exported/policy.onnx'],
                max_B_jump_rad=max(x['q_target_jump_rad'] for x in trials))
    return data

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('repo',type=Path)
    try:
        print(json.dumps(replay(p.parse_args().repo),allow_nan=False,ensure_ascii=False))
    except Exception as exc:
        print(json.dumps(dict(scope='ABORT',reason=str(exc)[:200],motion_authorized=False)))
        sys.exit(2)
