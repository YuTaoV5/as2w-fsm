"""Recorded HG LowState -> FSM03-AM7 -> diagnostics. No participant or writer.

Offline logical clock only. A measured record may be between two logical
slots. It is checked for faults and RC edges but cannot advance the clip.
"""
from dataclasses import dataclass
import numpy as np
from unitree_sdk2py.utils.crc import CRC
from sdk_read import state_crc,decode_state
from am7 import Seven,check,ACTIVE,STEP,X
from policy import SLOTS

@dataclass(frozen=True)
class Diagnostic:
    timestamp_ns:int
    next_slot_ns:int
    state:str
    clip:object
    raw_target:tuple
    raw_kp:tuple
    raw_kd:tuple
    # First 12 values in raw_target are rad. Last four are rad/s.
    # The flat policy can include a separate angular brake reference.
    wheel_brake:object

class HGReplay:
    def __init__(self,nets,reserve):
        self.f=Seven(nets,reserve,'recorded_hg')
        self.crc=CRC()
        self.previous=self.tick=self.key=None
        self.edges=0

    def observe(self,msg,stamp_ns,height=None,*,finish=False):
        """Accept an in-memory decoded IDL record. Never invent a timestamp or z."""
        f=self.f
        if f.state=='STOP':raise ValueError('latched '+f.fault)
        try:
            check(type(stamp_ns) is int and (self.previous is None or stamp_ns>self.previous),'HG timestamp')
            check(state_crc(msg,self.crc)==msg.crc,'HG CRC')
            x,(keys,axes)=decode_state(msg)
            check(msg.motor_state[0].mode==1,'HG enable')
            check(max(abs(x.gyro))<20.,'HG gyro')
            check(not keys&X,'X')
            if self.tick is not None:
                check(0<((msg.tick-self.tick)&0xffffffff)<0x80000000,'HG progress')
            self.previous,self.tick=stamp_ns,msg.tick
            self.edges+=int(keys!=self.key or axes.any())
            self.key=keys
            if f.state in ACTIVE:
                check(not keys and not axes.any() and not finish,'interrupted between slots')
            if finish:f.request_finish()
            if f.next_ns is not None and stamp_ns<f.next_ns:return None
            previous_clip=f.selected
            plan=f.advance(stamp_ns,x,bytes(msg.wireless_remote),height,finish=finish,edge=self.edges)
            if plan is None:return None
            # Inverse of the *parent* FSM permutation only. Motion.sample has
            # already converted the interleaved AM7 axes to the HG slot order.
            raw=[tuple(map(float,v[SLOTS])) for v in (plan.target,plan.kp,plan.kd)]
            brake=None if plan.hold is None else tuple(map(float,plan.hold[SLOTS[12:]-12]))
            return Diagnostic(stamp_ns,f.next_ns,f.state,f.selected or previous_clip,*raw,brake)
        except Exception as err:
            f.pending=None
            f.stop(str(err))
            raise
