"""Windows launcher. Optional pinned SSH transport, no robot SDK commands."""
import argparse
import hashlib
import http.client
from http.server import ThreadingHTTPServer
import io
import os
from pathlib import Path
import secrets
import socket
import subprocess
import sys
import tarfile
import time
import webbrowser
from app import PUBLIC,server
from domain import ROOT,require

SOURCES=['app.py','domain.py','catalog.json']+['web/'+f for f,k in PUBLIC.values()]
def package():
    blobs={name:(ROOT/name).read_bytes() for name in SOURCES}
    blobs['debug.json']=(ROOT.parent/'config/debug.json').read_bytes()
    listing=''.join(hashlib.sha256(buf).hexdigest()+'  '+name+'\n' for name,buf in blobs.items())
    blobs['FILES.sha256']=listing.encode()
    stream=io.BytesIO()
    with tarfile.open(fileobj=stream,mode='w:gz') as tar:
        for name,buf in blobs.items():
            f=tarfile.TarInfo(name)
            f.size=len(buf)
            f.mode=0o600
            tar.addfile(f,io.BytesIO(buf))
    return hashlib.sha256(listing.encode()).hexdigest(),stream.getvalue()

def install():
    sys.path.insert(0,str(ROOT.parent/'workstation'))
    import host
    src,dst=host.wireless()
    ssh=['ssh.exe','-4','-T','-b',src,'-o','HostKeyAlias='+host.settings()['known_hosts_alias'],
         '-o','HostKeyAlgorithms=ssh-ed25519','-o','StrictHostKeyChecking=yes',
         '-o','BatchMode=yes','-o','ConnectTimeout=8','-o','ServerAliveInterval=5',
         '-o','ServerAliveCountMax=2','-o','ExitOnForwardFailure=yes']
    target='unitree@'+dst
    ver,blob=package()
    check=host.remote_guard()+'''base="$HOME/as2w_console"
test ! -L "$base"
'''+'dest="$base/'+ver[:16]+'"\n'
    verify='cd "$dest"\ntest ! -L "$dest"\necho "'+ver+'  FILES.sha256" | sha256sum --quiet -c -\nsha256sum --quiet -c FILES.sha256\n'
    write=check+"""mkdir -p "$base"
if [ ! -d "$dest" ]; then
    temp=$(mktemp -d "$base/upload.XXXXXXXX")
    tar -xzf - -C "$temp"
    (cd "$temp" && sha256sum --quiet -c FILES.sha256)
    mv -T -n "$temp" "$dest"
else
    cat >/dev/null
fi
"""+verify+'echo "$dest"\n'
    subprocess.run(ssh+[target,write],input=blob,check=True,timeout=45)
    return ssh,target,check+verify

def connect():
    ssh,target,script=install()
    with socket.socket() as s:
        s.bind(('127.0.0.1',0))
        port=s.getsockname()[1]
    key=secrets.token_hex(32)
    forward='127.0.0.1:%d:127.0.0.1:%d'%(port,port)
    proc=subprocess.Popen(ssh+['-L',forward,target,script+'exec python3 -B -u app.py --board '+str(port)],
                          stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    try:
        proc.stdin.write((key+'\n').encode())
        proc.stdin.flush()
        import threading
        timer=threading.Timer(30,proc.terminate)
        timer.start()
        try:require(proc.stdout.readline().strip()==b'CONSOLE_READY','Orin 控制台启动失败')
        finally:timer.cancel()
        return proc,port,key
    except BaseException:
        proc.terminate()
        raise

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--local',action='store_true')
    ap.add_argument('--install',action='store_true')
    ap.add_argument('--no-browser',action='store_true')
    opt=ap.parse_args()
    if opt.install:
        install()
        return
    port=18732 if opt.local else 18731
    # HTTPServer enables SO_REUSEADDR. On Windows that lets a second launcher
    # bind the same endpoint, intermittently invalidating browser sessions.
    if os.name=='nt':
        ThreadingHTTPServer.allow_reuse_address=False
        ThreadingHTTPServer.allow_reuse_port=False
    url='http://127.0.0.1:%d/'%port
    try:
        local=server(port,proxy=not opt.local)
    except OSError:
        # A double-click may arrive while the first process still verifies SSH.
        check=http.client.HTTPConnection('127.0.0.1',port,timeout=45)
        try:
            check.request('GET','/')
            res=check.getresponse()
            require(res.status==200 and b'AS2-W Console' in res.read(65536),'端口已被其他程序占用')
        finally:check.close()
        if not opt.no_browser:webbrowser.open(url)
        print('Console already running',url)
        return
    proc=None
    with local:
        try:
            if not opt.local:
                proc,local.tunnel,local.remote_key=connect()
            print('LOCAL' if opt.local else 'ORIN via SSH',url,flush=True)
            print('Close this window to end the console. No motor commands.',flush=True)
            if not opt.no_browser:webbrowser.open(url)
            local.timeout=.5
            while proc is None or proc.poll() is None:
                local.handle_request()
                if local.closing.is_set():return
            raise ConnectionError('Wi-Fi / SSH 已断开，重新打开控制台即可')
        except KeyboardInterrupt:pass
        finally:
            if proc:
                try:
                    proc.stdin.close()
                    proc.wait(timeout=4)
                except (OSError,subprocess.TimeoutExpired):
                    proc.terminate()

if __name__=='__main__':main()
