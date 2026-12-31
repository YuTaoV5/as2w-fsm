"""Private-domain HG command roundtrip, on loopback only. No motor namespace."""
import gc,sys,time,hashlib,json,os
from pathlib import Path
def mapped():
    import cyclonedds
    from unitree_sdk2py.core import channel
    from importlib.metadata import version
    root=Path(__file__).resolve().parent
    actual={Path(line.split()[-1]).resolve() for line in Path('/proc/self/maps').read_text().splitlines() if 'libddsc.so' in line}
    pinned=root/'core/lib/libddsc.so.0'
    if (actual!={pinned} or version('cyclonedds')!='0.10.2' or
         hashlib.sha256(pinned.read_bytes()).hexdigest()!='1414dc15052a886e2bdd9192dfa30dcec551cde3492f143aa471646bd877c198'
         or Path(cyclonedds.__file__).resolve().parent!=root/'py/cyclonedds'
         or Path(channel.__file__).resolve()!=root/'py/unitree_sdk2py/core/channel.py'):
        raise RuntimeError('wrong library '+str(actual))
    return str(pinned)
def init(loop):
    from unitree_sdk2py.core import channel as ch
    # Dedicated process per session, with private log destination.
    nic='lo' if loop else 'eth0'
    ch.ChannelConfigHasInterface=ch.ChannelConfigHasInterface.replace('/tmp/cdds.LOG',str(Path.cwd()/('dds-'+str(os.getpid())+'.log')))
    ch.ChannelFactoryInitialize(67 if loop else 0,nic)
    return ch
def close_channels(*channels):
    for c in channels:c.Close()
def loop():
    from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_ as blank
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
    from unitree_sdk2py.utils.crc import CRC
    crc=CRC()
    ch=init(True)
    topic='as2w_r06/offline_'+str(os.getpid())
    rx=ch.ChannelSubscriber(topic,LowCmd_)
    rx.Init()
    tx=ch.ChannelPublisher(topic,LowCmd_)
    tx.Init()
    try:
        for k in range(8):
            cmd=blank()
            cmd.reserve[0]=k+1
            cmd.crc=crc.Crc(cmd)
            if not tx.Write(cmd,1.):raise RuntimeError('no local match')
            got=rx.Read(.5)
            if got is None or got.crc!=crc.Crc(got) or got.reserve[0]!=k+1:raise RuntimeError('bad self-read')
    finally:
        close_channels(tx,rx)
    del rx,tx
    gc.collect()
    print('LOOPBACK 8 OK',flush=True)
if __name__=='__main__':
    lib=mapped()
    if sys.argv[1:]==['loop']:loop()
    else:print('isolated',lib)
