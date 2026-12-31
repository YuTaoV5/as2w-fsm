"""Fixed AS2-W HG command layout. Only used for offline fixture timing.
The official SDK is the implementation used as our byte and CRC reference."""
import ctypes,struct,sys
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
_MOTOR=struct.Struct('<B3x5fI')
_TAIL=struct.Struct('<4I')
def words(cmd):
    if not isinstance(cmd,LowCmd_) or len(cmd.motor_cmd)!=35 or len(cmd.reserve)!=4:
        raise ValueError('wrong HG ABI')
    b=bytearray(1000)
    b[0],b[1]=cmd.mode_pr,cmd.mode_machine
    for i,m in enumerate(cmd.motor_cmd):
        _MOTOR.pack_into(b,4+28*i,m.mode,m.q,m.dq,m.tau,m.kp,m.kd,m.reserve)
    _TAIL.pack_into(b,984,*cmd.reserve)
    return b
def command_crc(cmd,crc):
    if sys.byteorder!='little' or getattr(crc,'crc_lib',None) is None:return crc.Crc(cmd)
    return crc.crc_lib.crc32_core((ctypes.c_uint32*250).from_buffer(words(cmd)),250)
def to_cdr(cmd):
    b=words(cmd)
    return b'\x00\x01\x00\x00'+b[:2]+b[4:6]+b[8:]+struct.pack('<I',cmd.crc)
