"""FSM03 AM7 hardware candidate (height guard removed by user decision 2026-12-31)."""
from dataclasses import dataclass
from pathlib import Path
import numpy as np
from anymotion_preview import PreviewMachine, load_bank, resting, STEP, AM_PHASES
from fsm import L1, R1, A, X, decode, y_ready
from policy import Plan, SLOTS, STAND
from release_check import validate, sha

ROOT=Path(__file__).resolve().parent
PROFILE='FSM03-AM7-HW01'
PERIOD=4*STEP
UP,RIGHT,DOWN,LEFT=(1<<i for i in range(12,16))
DIRECTION=UP|RIGHT|DOWN|LEFT
MENU={94:(L1|DOWN,'L1 + ↓','后空翻'), 96:(R1|DOWN,'R1 + ↓','后空翻两周'),
      97:(L1|UP,'L1 + ↑','前空翻'),100:(R1|UP,'R1 + ↑','原地跳跃'),
      101:(R1|RIGHT,'R1 + →','跳转 180°'),103:(L1|LEFT,'L1 + ←','左侧翻'),
      104:(L1|RIGHT,'L1 + →','右侧翻')}
BY_KEY={v[0]:k for k,v in MENU.items()}
ACTIVE=AM_PHASES+('AM_ENTRY','AM_RECOVER')
SELECT_TICKS=50
SETTLE_TICKS=15

def check(ok,why):
    if not ok:raise ValueError(why)

def verified_bank():
    v=validate(ROOT)
    check(v.get('release_kind')=='field_hardware_candidate'
          and 'am7' in v.get('accepted_scopes',[]),'am7 hardware candidate scope')
    bank=load_bank()
    c,_,models=bank.inventory()
    check(c['map_sha256']==v.get('map_sha256') and len(BY_KEY)==7 and set(MENU)<=set(models),'bank or map')
    check(np.array_equal(SLOTS[SLOTS],np.arange(16)),'unexpected FSM slot inverse')
    return bank

class Reserve:
    """One preloaded motion per requested clip, never reuse temporal state."""
    def __init__(self,bank,clips):
        self.raw=bank.raw
        self.bank=bank
        self.fresh={}
        for clip in clips:self.prepare(clip)
    def prepare(self,k):
        # Call in idle setup, outside the control step.
        check(type(k) is int and k in MENU and k not in self.fresh,'unavailable clip')
        m=self.bank.Motion(k)
        check(m.info['clip']==k and m.i==0 and m.history is None and
              np.array_equal(self.raw(m.stand)[SLOTS[:12]],STAND) and
              np.array_equal(self.raw(m.sk)[SLOTS],np.r_[[200.]*12,[0.]*4]) and
              np.array_equal(self.raw(m.sd)[SLOTS],np.r_[[4.]*12,[2.]*4]),'motion entry contract')
        self.fresh[k]=m
    def Motion(self,k):
        check(k in self.fresh,'no fresh motion')
        return self.fresh.pop(k)

@dataclass(frozen=True)
class Height:
    stamp_ns:int
    z_m:float
    source:str
    valid:bool=True
    def usable(self,now_ns,expected):
        return (type(self.stamp_ns) is int and self.stamp_ns==now_ns and self.valid is True
                and self.source==expected and type(self.z_m) in (float,int)
                and np.isfinite(self.z_m) and self.z_m>0.)

class Seven(PreviewMachine):
    """Exactly one clock and one numeric output per call; no network transports."""
    def __init__(self,nets,reserve,source='no_height'):
        # 2026-12-31 user decision: the base-height input is removed from this
        # hardware candidate (height guard is not wanted).  source is only a
        # provenance label now.
        check(source in ('golden','mujoco','recorded_hg','no_height'),'unknown height source')
        super().__init__(nets,reserve)
        self.source=source
        self.next_ns=None
        self.pending=None
        self.menu='IDLE'
        self.trace=[]
        self.released=0
        self.last_edge=None
        self.now_ns=0
        self.done=False

    def select(self,clip,x):
        # The base ten-clip shortcut is not an AM7 entry point.
        raise ValueError('selection requires the AM7 remote sequence')

    def _phase(self,name):
        self.menu=name
        self.trace.append([self.now_ns,name,self.pending])

    def _cancel(self,reason):
        self._phase('cancel_'+reason)
        self.pending=None
        self.menu='LOCK'
        self.released=0
        self.arm=0
        self.chord=False
        self.finish_since=None

    def _drive(self,x,key,axes):
        return super().tick(x,key,axes,self.now_ns/1e9)

    def _masked(self,x):
        # Suppress the entire aborted chord, including any trailing B or Y.
        p=self._drive(x,0,np.zeros(5))
        self.quiet=0
        return p

    def _route(self,x,key,axes,zok,broken):
        n=self.now_ns
        if self.menu=='LOCK':
            self.released=self.released+1 if key==0 and not axes.any() else 0
            p=self._masked(x)
            if self.released>=SETTLE_TICKS:
                self.quiet=SETTLE_TICKS
                self._phase('IDLE')
            return p
        if self.menu=='IDLE':
            if not key&DIRECTION or self.state not in ('STAND','FLAT'):
                return self._drive(x,key,axes)
            clip=BY_KEY.get(key)
            if (clip is None or clip not in self.bank.fresh
                    or self.auto_since is not None or self.finishing or self.post_flip is not None
                    or (self.state=='STAND' and (self.stable<15 or not resting(x)))):
                self._cancel('selection')
                return self._masked(x)
            self.pending=clip
            self.done=False
            self.chosen=key
            self.held=self.stopped=0
            # 2026-12-31 user: pressing the combination is enough. In STAND
            # there is no 50-tick hold, no WAIT_STAND/CONFIRM(A) and no
            # neutral-count gate.  Just release the keys: once quiet>=15 and
            # resting, WAIT_STAND auto-commits below.
            if self.state=='FLAT':
                self._phase('PICK')
            else:
                self.expire=n+15_000_000_000
                self._phase('WAIT_STAND')
        if self.finishing or not zok or axes.any() or broken:
            self._cancel('finish' if self.finishing else 'height' if not zok else 'input')
            return self._masked(x)
        if self.menu=='PICK':
            if key!=self.chosen or self.state not in ('STAND','FLAT') or (self.state=='STAND' and not resting(x)):
                self._cancel('interrupted')
                return self._masked(x)
            p=self._drive(x,key,axes)
            if self.state=='STOP':return None
            self.held+=1
            self.stopped=self.stopped+1 if self.held>1 and y_ready(x) and max(abs(x.gyro))<.35 else 0
            if self.held==SELECT_TICKS:
                if self.state=='FLAT':
                    returned=self.y_return(x) if self.stopped>=15 else None
                    if returned is None:
                        self._cancel('y_rejected')
                        return p
                    self.trace.append([n,'AUTO_Y',self.pending])
                    p=returned
                self.expire=n+15_000_000_000
                self._phase('WAIT_STAND')
            return p
        if n>=self.expire:
            self._cancel('timeout')
            return self._masked(x)
        if self.menu=='WAIT_STAND':
            if key not in (0,self.chosen,self.chosen&3,self.chosen&DIRECTION) or self.state not in ('RETURN','STAND'):
                self._cancel('return')
                return self._masked(x)
            p=self._drive(x,key,axes)
            if self.state=='STAND' and self.stable>=15 and self.quiet>=15 and resting(x):
                # 2026-12-31 user: auto-trigger. No A confirmation / NEUTRAL stage.
                super().select(self.pending,x)
                self._phase('COMMITTED')
                self.pending=None
            return p
        if self.state!='STAND' or not resting(x) or key not in (0,A):
            self._cancel('confirmation')
            return self._masked(x)
        if self.menu=='CONFIRM':
            p=self._drive(x,key,axes)
            if key==A:
                self.expire=n+1_000_000_000
                self._phase('RELEASE_A')
            return p
        if self.menu=='RELEASE_A':
            p=self._drive(x,key,axes)
            if not key:self._phase('NEUTRAL')
            return p
        check(self.menu=='NEUTRAL','menu state')
        if key:
            self._cancel('repress')
            return self._masked(x)
        p=self._drive(x,0,axes)
        if self.quiet>=15:
            check(self.pending in MENU and self.auto_since is None,'invalid commit')
            super().select(self.pending,x)
            self._phase('COMMITTED')
            self.pending=None
        return p

    def advance(self,now_ns,x,remote,height=None,*,finish=False,edge=None):
        """Pass a decoded FSM03 Frame and the original 40 remote bytes.
        edge is the per-raw-frame change counter, when using a decimated stream.
        Return a Plan in FSM order for numerical evaluation only."""
        if self.state=='STOP':raise ValueError('latched '+self.fault)
        try:
            check(type(now_ns) is int and now_ns>=0 and (self.next_ns is None or now_ns==self.next_ns),
                  'wrong scheduler slot')
            self.now_ns=now_ns
            key,axes=decode(remote)
            check(not key&X,'X')
            if finish:self.request_finish()
            if edge is not None:
                check(type(edge) is int and (self.last_edge is None or edge>=self.last_edge),'edge counter')
            broken=(self.last_edge is not None and (edge is None or
                    edge-self.last_edge>int(key!=self.keys)))
            self.last_edge=edge
            # 2026-12-31 user decision: height protection removed completely.
            zok=True
            before=self.state
            if before in ACTIVE:
                # 2026-12-31 user: during AnyMotion ignore stick/key input
                # completely; only X (checked above, before masking) still stops.
                if key or axes.any():
                    self.masked_inputs=getattr(self,'masked_inputs',0)+1
                key=0
                axes=np.zeros(5)
                if before in AM_PHASES:
                    raw=np.r_[x.q[SLOTS],x.dq[SLOTS],x.quat,x.gyro,0.0]
                    target=super().sample(now_ns,raw,height_ns=now_ns)
                    plan=Plan(*target[:,SLOTS])
                else:plan=self._drive(x,0,axes)
            elif self.menu=='COMMITTED':
                check(before=='SETTLE','unexpected motion exit')
                plan=self._drive(x,key,axes)
                if self.state=='STAND':
                    self.done=True
                    self._phase('IDLE')
            else:plan=self._route(x,key,axes,zok,broken)
            check(self.state!='STOP',self.fault or 'stop')
            check(plan is not None or self.state=='WAIT','absent target')
            self.next_ns=now_ns+(STEP if before in AM_PHASES else PERIOD)
            return plan
        except Exception as err:
            self.pending=None
            self.stop(str(err))
            raise
