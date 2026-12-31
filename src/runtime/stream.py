"""Bounded Python CycloneDDS subscriber with official HG IDL. No write path."""
import os,time,struct,sys,json,gc
from pathlib import Path
from collections import Counter
from cyclonedds.core import ReadCondition,WaitSet,SampleState,ViewState,InstanceState
from cyclonedds.domain import Domain,DomainParticipant
from cyclonedds.qos import Qos,Policy
from cyclonedds.topic import Topic
from cyclonedds.sub import DataReader,ddspy_take
from unitree_sdk2py.core.channel_config import ChannelConfigHasInterface
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_,IMUState_,MotorState_
from check_dds import mapped
from handover import Session
from net import load

# XCDR1 starts the first uint8 motor mode immediately after IMU.temperature.
# It is not the padded CRC layout. Check the fast path against the SDK decoder.
H=struct.Struct('<2I2B2xI13fh')
FIRST=struct.Struct('<Bx4f2hf7I')
MORE=struct.Struct('<B3x4f2hf7I')
T=struct.Struct('<5I')
def decode_cdr(data):
    if len(data)!=2092 or data[:4]!=b'\x00\x01\x00\x00':
        raise ValueError(('HG encoding',len(data),data[:4].hex()))
    h=H.unpack_from(data,4)
    imu=IMUState_(h[5:9],h[9:12],h[12:15],h[15:18],h[18])
    v=memoryview(data)
    first=FIRST.unpack_from(v,74)
    rows=[first]
    rows.extend(MORE.iter_unpack(v[128:2032]))
    motors=[MotorState_(*m[:5],m[5:7],m[7],m[8:10],m[10],m[11:15]) for m in rows]
    tail=T.unpack_from(v,2072)
    return LowState_(h[:2],h[2],h[3],h[4],imu,motors,data[2032:2072],tail[:4],tail[4])

def watch(seconds):
    mapped()
    policy=Session(load(),coalesce=True)
    cfg=ChannelConfigHasInterface.replace('$__IF_NAME__$','eth0').replace('/tmp/cdds.LOG',str(Path.cwd()/('rx-'+str(os.getpid())+'.log')))
    domain=Domain(0,cfg)
    dp=DomainParticipant(0)
    topic=Topic(dp,'rt/lowstate',LowState_)
    reader=DataReader(dp,topic,qos=Qos(Policy.History.KeepLast(16)))
    cond=ReadCondition(reader,ViewState.Any|InstanceState.Alive|SampleState.NotRead)
    wait=WaitSet(dp)
    wait.attach(cond)
    first=last=last_tick=last_source=minimum=None
    progress=None
    got=holes=max_gap=max_delay=max_batch=checks=0
    batches=Counter()
    try:
        while first is None or last-first<seconds*10**9:
            if wait.wait(5000000000 if first is None else 25000000)==0:
                raise TimeoutError('LowState unavailable')
            batch=ddspy_take(reader._ref,16)
            if isinstance(batch,int) or not batch:raise RuntimeError('no data after signal')
            batches[len(batch)]+=1
            max_batch=max(max_batch,len(batch))
            for data,info in batch:
                if not info.valid_data:raise ValueError('invalid DDS sample')
                now=time.monotonic_ns()
                if first is None:first=progress=now
                source=info.source_timestamp
                if source<=0 or (last_source is not None and source<last_source):raise ValueError('source clock')
                diff=now-source
                minimum=diff if minimum is None else min(minimum,diff)
                max_delay=max(max_delay,diff-minimum)
                if max_delay>25000000:raise TimeoutError('relative backlog')
                m=decode_cdr(data)
                if got%512==0:
                    ref=LowState_.deserialize(data)
                    if ref.serialize()!=m.serialize() or policy.crc.Crc(ref)!=m.crc:raise RuntimeError('IDL cross-check')
                    checks+=1
                if any(m.wireless_remote[2:4]):raise RuntimeError('remote buttons not neutral')
                if last_tick is not None and m.tick!=last_tick:
                    delta=(m.tick-last_tick)&0xffffffff
                    if delta>=0x80000000:raise RuntimeError('tick regression')
                    holes+=delta-1
                    max_gap=max(max_gap,now-progress)
                    progress=now
                if policy.ingest(m,now/1e9,time.monotonic_ns()/1e9) is not None:
                    raise RuntimeError('unexpected output')
                last_tick=m.tick
                last=now
                last_source=source
                got+=1
    finally:
        wait.detach(cond)
        del wait,cond,reader,topic,dp,domain
        gc.collect()
    if not got or policy.fsm.state!='WAIT':raise RuntimeError('no valid WAIT session')
    return dict(scope='PYTHON_DDS_RX',writer=False,mode_rpc=False,frames=got,crc_valid=got,
        idl_checks=checks,seconds=round((last-first)/1e9,4),same_tick=policy.lock.repeats,
        tick_holes=holes,relative_backlog_ms=max_delay/1e6,max_progress_gap_ms=max_gap/1e6,
        batches=dict(batches),max_batch=max_batch,state=policy.fsm.state)

if __name__=='__main__':print(json.dumps(watch(5)),flush=True)
