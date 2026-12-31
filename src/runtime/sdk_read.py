"""r06 Unitree SDK2 Python HG state adapter. No transport or DDS side effects."""
import ctypes
import struct
import sys

from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from policy import SLOTS, Frame
from fsm import decode

# Python SDK's CRC layout is independent of the CycloneDDS CDR representation.
# The last 32-bit word (received CRC) is excluded. Every buffer is call-local.
_HEADER = struct.Struct('<2I2B2xI13fh2x')
_MOTOR = struct.Struct('<B3x4f2hf7I')
_TAIL = struct.Struct('<40B4I')
_SIZE = _HEADER.size + 35 * _MOTOR.size + _TAIL.size
if _SIZE != 2088:
    raise RuntimeError('HG state ABI')
_WORDS = ctypes.c_uint32 * (_SIZE // 4)

def _state_words(msg):
    im = msg.imu_state
    words = _WORDS()
    _HEADER.pack_into(words, 0, *msg.version, msg.mode_pr, msg.mode_machine,
                      msg.tick, *im.quaternion, *im.gyroscope, *im.accelerometer,
                      *im.rpy, im.temperature)
    offset = _HEADER.size
    put = _MOTOR.pack_into
    for m in msg.motor_state:
        put(words, offset, m.mode, m.q, m.dq, m.ddq, m.tau_est,
            *m.temperature, m.vol, *m.sensor, m.motorstate, *m.reserve)
        offset += _MOTOR.size
    _TAIL.pack_into(words, offset, *msg.wireless_remote, *msg.reserve)
    return words

def state_crc(msg, crc):
    """Return the SDK checksum of a Python LowState_ including all 35 motor slots."""
    if not isinstance(msg, LowState_) or len(msg.motor_state) != 35:
        raise ValueError('HG state type or slots')
    if len(msg.wireless_remote) != 40 or len(msg.reserve) != 4:
        raise ValueError('HG state tail')
    if sys.byteorder != 'little' or getattr(crc, 'crc_lib', None) is None:
        return crc.Crc(msg)
    words = _state_words(msg)
    return crc.crc_lib.crc32_core(words, len(words))

def decode_state(msg, *, absent_wait=False, remote_loss=False):
    """Decode machine state and the factory remote block.

    remote_loss=True returns rc=None for an invalid/absent 40-byte RC block
    (header, NaN, |value|>1.5) instead of raising 'remote'.  Only the
    FSM03_REAL Feedback uses it, to apply the remote-loss policy; the
    verified offline path keeps its strict default.
    """
    if msg.mode_machine != 2 or msg.mode_pr != 0:
        raise ValueError('machine')
    motors = [msg.motor_state[i] for i in SLOTS]
    if any(m.motorstate != 0 for m in motors):
        raise ValueError('motor fault')
    mode = motors[0].mode
    if mode not in (0, 1) or any(m.mode != mode for m in motors):
        raise ValueError('motor mode')
    x = Frame([m.q for m in motors], [m.dq for m in motors],
              msg.imu_state.quaternion, msg.imu_state.gyroscope)
    if absent_wait and bytes(msg.wireless_remote)==bytes(40):
        return x, None
    try:
        return x, decode(msg.wireless_remote)
    except ValueError:
        if remote_loss:
            return x, None
        raise

