"""Summarize existing r03 getter and remote logs. Does not contact hardware or certify takeover."""
from pathlib import Path
import argparse, hashlib, json, math, re, sys

def require(condition,reason):
    if not condition: raise ValueError(reason)

def unique(pairs):
    obj={}
    for k,v in pairs:
        require(k not in obj,'repeated JSON key')
        obj[k]=v
    return obj

def field(pattern,text):
    hits=re.findall(pattern,text,re.M)
    require(len(hits)==1,'missing or ambiguous field '+pattern)
    return hits[0]

def check(folder):
    files=['remote.log','dds.log','motion_switcher.log','sport.log']
    raw=[(folder/f).read_bytes() for f in files]
    rem,dds,mode,sport=[x.decode('utf-8') for x in raw]
    state=json.loads(rem,object_pairs_hook=unique,parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x)))
    require(state['scope']=='READ_ONLY' and state['publisher'] is False,'wrong evidence type')
    counts=state['counts']
    n=counts['received']
    dup=counts.get('duplicate',0)
    require(all(type(x) is int and x>=0 for x in counts.values()) and n>0 and
            counts['unique']+dup==n and counts['crc_ok']==n,'accounting or CRC')
    require(sum(state['keys'].values())==n and state['remote_headers']=={'5551':n},'remote keys/header')
    writers=int(field(r'^DDS rt/lowcmd writers=(\d+) readers=\d+$',dds))
    cmds,active=map(int,field(r'^Observed LowCmd samples=(\d+) nonzero_mode_samples=(\d+)$',dds))
    require(0<=active<=cmds,'LowCmd counts')
    name=field(r'^CheckMode rc=0 form=\d+ name=(\S*)$',mode)
    field(r'^GetState rc=0 n=\d+$',sport)
    fsm=field(r'^fsm_name=(\S+)$',sport)
    process=field(r'^process_state=(\S+)$',sport)
    auto=field(r'^auto_recovery_switch=(true|false)$',sport)
    gaps=[state['max_gap_ms'],state['max_delivery_ms']]
    require(all(type(v) in (int,float) and math.isfinite(v) and v>=0 for v in gaps),'timing')
    holds=['historical_snapshot_only','independent_estop_and_current_ownership_require_field_check',
           'no_verified_physical_AB_sequence_in_summary']
    if writers or cmds: holds.append('observed_lowcmd_owner_or_traffic')
    if name or process=='active' or auto=='true': holds.append('factory_control_or_recovery')
    if state['strict_tick_ok'] is not True or dup: holds.append('strict_tick')
    if state['readable'] is not True or counts['unique']<100 or max(gaps)>25:holds.append('state_quality')
    if state['keys']=={'0':n} and state['distinct_40B']==1:holds.append('unchanged_remote_not_link_proof')
    return dict(scope='EVIDENCE_HOLD',motion_authorized=False,received=n,duplicates=dup,
                writers=writers,command_frames=cmds,nonzero_frames=active,mode=name,fsm=fsm,
                auto_recovery=auto,holds=holds,
                hashes={k:hashlib.sha256(v).hexdigest() for k,v in zip(files,raw)})

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory',type=Path)
    try:
        print(json.dumps(check(p.parse_args().directory)))
    except Exception as exc:
        print(json.dumps(dict(scope='ABORT',reason=str(exc)[:180],motion_authorized=False)))
        sys.exit(2)
    sys.exit(3)
