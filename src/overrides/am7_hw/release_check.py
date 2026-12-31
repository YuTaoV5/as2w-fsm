"""Validate this revision's runtime independently of the flat model hash."""
import hashlib
import json

FILES=('field_session.py','fsm.py','handover.py','policy.py','pose.py','damping.py',
       'cadence.py','sdk_read.py','hg_command.py','stream.py','net.py','check_dds.py',
       'release_check.py','env.sh','down_raw.txt','glide_d.onnx','assets.json',
       'am7.py','anymotion_preview.py')
VERSION='H3D-2251-R08-FSM03-AM7-HW01'
LIB_SHA='8771dae52eb3fb982a5395dbb1a66edae401372e9ebb3b7d7fe6fd9b42135038'

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def validate(root):
    r=json.loads((root/'orin_release.json').read_bytes())
    if r['policy_id']!=VERSION or set(r['runtime'])!=set(FILES):
        raise ValueError('revision or runtime file set')
    for path in FILES:
        if sha(root/path)!=r['runtime'][path]:raise ValueError('runtime mismatch '+path)
    if r['field_transport_sha256']!=r['runtime']['field_session.py']:
        raise ValueError('entry mismatch')
    if r['contract_sha256']!=sha(root/'assets/flat/contract.json'):
        raise ValueError('contract mismatch')
    if r['assets_sha256']!=sha(root/'assets.json'):raise ValueError('asset manifest')
    return r

def require_motion_release(root,scope):
    r=validate(root)
    c=json.loads((root/'assets/flat/contract.json').read_bytes())
    flags=c['actual_runtime_flags']
    if not (c['hardware_enabled'] is True and c['sim_only'] is False and
            flags['hardware_enabled'] is True and flags['sim_only'] is False and
            c['promotable'] is True and flags['policy_id']==VERSION and
            scope in r.get('accepted_scopes',[])):
        raise RuntimeError('HOLD: no hardware acceptance for '+VERSION+' '+scope)
    receipt=json.loads((root/'field_receipt.json').read_bytes())
    if (receipt['policy_id']!=VERSION or receipt['scope']!=scope or
        receipt['result']!='PASS' or receipt['orin_release_sha256']!=sha(root/'orin_release.json') or
        receipt['contract_sha256']!=r['contract_sha256'] or sha(root/'libfsm_ort.so')!=LIB_SHA):
        raise RuntimeError('HOLD: field evidence mismatch')
