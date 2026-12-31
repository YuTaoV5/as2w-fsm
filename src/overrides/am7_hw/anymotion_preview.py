"""AnyMotion r1 extension of Machine for recorded data and MuJoCo only.
Never imported by the transport. No DDS, publisher, live remote or auto-restart.
"""
import hashlib
import importlib.util
from pathlib import Path
import numpy as np
from fsm import Machine, X
from policy import Frame, STAND, SLOTS, stand

_BANK_LOCAL=Path(__file__).resolve().parents[3]/'交付包'/'AS2W-AnyMotion10-Orin-Deploy-r1'
_BANK_ORIN=Path('/home/unitree/as2w_am10_r1_20261230/AS2W-AnyMotion10-Orin-Deploy-r1')
BANK=_BANK_LOCAL if _BANK_LOCAL.is_dir() else _BANK_ORIN
INDEX_SHA='e445e92ae8f580b07327176677af5cc63c9780ec0432a72fbfc1809954f2f4bd'
IDS=(94,95,96,97,98,100,101,102,103,104)
AM_PHASES=('AM_PREPARE','AM_TRACK','AM_RETURN')
STEP=5_000_000

def load_bank():
    index=(BANK/'SHA256SUMS').read_bytes()
    if hashlib.sha256(index).hexdigest()!=INDEX_SHA:raise ValueError('AnyMotion index')
    seen=set()
    for line in index.decode('utf8').splitlines():
        digest,name=line.split('  ',1)
        file=BANK/name
        if (name in seen or file.is_symlink() or BANK not in file.resolve().parents
                or hashlib.sha256(file.read_bytes()).hexdigest()!=digest):
            raise ValueError('AnyMotion file '+name)
        seen.add(name)
    disk={p.relative_to(BANK).as_posix() for p in BANK.rglob('*')
          if p.is_file() and '__pycache__' not in p.parts and p!=BANK/'SHA256SUMS'}
    if len(seen)!=71 or seen!=disk:raise ValueError('AnyMotion inventory')
    spec=importlib.util.spec_from_file_location('am10_offline',BANK/'am10.py')
    am=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(am)
    # 2026-12-31 user decision: the height guard is removed from this
    # hardware candidate.  am10.py in the original HOLD package is NOT
    # modified (its SHA256SUMS stay valid); we only bypass that one guard at
    # runtime.  Every other guard (tilt / orientation / wheel etc.) stays.
    _require=am.require
    def _require_no_height(ok,label):
        if label=='Height guard':return
        _require(ok,label)
    am.require=_require_no_height
    c,_,models=am.inventory()
    if tuple(models)!=IDS or c['actual_runtime_flags']['control']['physics_dt']!=.005:
        raise ValueError('AnyMotion contract')
    return am

def from_raw(state):
    a=np.asarray(state,dtype=float)
    if a.shape!=(40,) or not np.isfinite(a).all():raise ValueError('missing state or height')
    return Frame(a[SLOTS],a[16+SLOTS],a[32:36],a[36:39])

def resting(x):
    return (x.up>.98 and max(abs(x.q[:12]-STAND))<.2 and max(abs(x.gyro))<.35
            and max(abs(x.dq[:12]))<.6 and max(abs(x.dq[12:]))<1.)

class PreviewMachine(Machine):
    """50 Hz parent, explicit 200 Hz substeps while inside AnyMotion."""
    def __init__(self,nets,bank):
        super().__init__(nets)
        self.bank=bank
        self.motion=None
        self.selected=None
        self.begin_ns=None

    def select(self,clip,x):
        if type(clip) is not int or clip not in IDS:raise ValueError('clip id')
        if (self.state!='STAND' or self.stable<15 or self.quiet<15 or self.keys
                or self.post_flip is not None or self.finishing or not resting(x)):
            raise ValueError('select requires settled STAND')
        m=self.bank.Motion(clip)
        if (m.pre,m.ret,m.dec)!=(55,140,4):raise ValueError('motion timing')
        if not np.array_equal(self.bank.raw(m.stand)[SLOTS[:12]],STAND):
            raise ValueError('stand signs')
        if not np.array_equal(self.bank.raw(m.sd)[12:],[2.]*4):
            raise ValueError('stand wheel damping')
        self.selected=clip
        self.motion=m
        self.enter('AM_ENTRY',x)

    def tick(self,x,keys,axes,stamp):
        if self.state in AM_PHASES:
            self.stop('expected 5 ms sample')
            return None
        if self.state not in ('AM_ENTRY','AM_RECOVER'):
            return super().tick(x,keys,axes,stamp)
        if keys&X:self.stop('X');return None
        if (self.last is None or not 0<stamp-self.last<=.05 or keys or
                np.asarray(axes).shape!=(5,) or np.any(axes) or self.finishing or not resting(x)):
            self.stop('AnyMotion bridge guard')
            return None
        self.last=stamp
        self.count+=1
        entry=self.state=='AM_ENTRY'
        u=self.count/20.
        alpha=u*u*(3.-2.*u)
        if self.count==20:
            if entry:
                self.enter('AM_PREPARE',x)
                self.begin_ns=round(stamp*1e9)+4*STEP
            else:
                self.motion=None
                self.selected=None
                self.enter('SETTLE',x)
        return stand(wheel=.5+1.5*(alpha if entry else 1.-alpha))

    def sample(self,now_ns,state,*,height_ns=None,keys=0):
        """Return raw diagnostic arrays, never a motor message. Height is measured
        in the same snapshot as the 16 raw q/dq and wxyz/gyro. No substitution."""
        try:
            if self.state not in AM_PHASES:raise ValueError('inactive motion')
            if keys&X:raise ValueError('X')
            m=self.motion
            if (type(now_ns) is not int or now_ns!=self.begin_ns+m.i*STEP):
                raise ValueError('substep timestamp')
            x=from_raw(state)
            if m.i==0 and not resting(x):raise ValueError('entry not settled')
            raw=m.sample(m.i,state)
            phase=AM_PHASES[m.phase]
            if self.state!=phase:self.enter(phase,x)
            self.last=now_ns/1e9
            self.count+=1
            if m.i==m.steps:
                if phase!='AM_RETURN' or not resting(x):
                    raise ValueError('return not settled')
                self.enter('AM_RECOVER',x)
            return raw
        except Exception as exc:
            self.stop(str(exc))
            raise
