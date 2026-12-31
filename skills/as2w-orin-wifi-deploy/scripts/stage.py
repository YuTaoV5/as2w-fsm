"""Plan or SFTP-stage an independently pinned file allowlist. No execution, sudo, overwrite or arming."""
import argparse, getpass, hashlib, json, re, socket, stat, sys
from pathlib import Path, PurePosixPath
from check_policy import FILES, inspect, require, unique
import wifi

def digest(data):
    return hashlib.sha256(data).hexdigest()

def plan(root, manifest, expected):
    raw=manifest.read_bytes()
    require(digest(raw)==expected, 'untrusted manifest digest')
    items=json.loads(raw,object_pairs_hook=unique)
    require(type(items) is dict and set(FILES)<=set(items), 'missing contract files')
    blobs={}
    names=set()
    for n,h in items.items():
        require(all(re.fullmatch('[A-Za-z0-9_][A-Za-z0-9_.-]*',x) and not x.endswith('.') for x in n.split('/')),
                'non-portable or unsafe path')
        require(n.casefold() not in names and not n.lower().endswith(('.pem','.key','.pfx','.ppk','.env','.nmconnection')),
                'ambiguous or sensitive path')
        names.add(n.casefold())
        file=(root/n).resolve(strict=True)
        require(file.is_relative_to(root) and file.is_file(),'unexpected asset')
        data=file.read_bytes()
        require(digest(data)==h,'asset digest '+n)
        blobs[n]=data
    policy=inspect(root,{n:items[n] for n in FILES})
    tag=policy['policy_id']
    require(re.fullmatch('[A-Za-z0-9_][A-Za-z0-9_.-]{0,79}',tag),'unsafe policy identifier')
    return blobs,policy,'/home/unitree/as2w_stage/'+tag+'_'+expected[:12]

def make_directory(sftp,path,shared=False):
    try:
        attr=sftp.lstat(path)
    except FileNotFoundError:
        sftp.mkdir(path,mode=0o700)
        attr=sftp.lstat(path)
    else:
        require(shared, 'destination already exists; inspect it without overwriting')
    require(stat.S_ISDIR(attr.st_mode) and not attr.st_mode & 0o022,'not a private staging directory')

def transfer(sftp,folder,blobs):
    require(str(PurePosixPath(folder).parent)=='/home/unitree/as2w_stage','wrong staging parent')
    require(sftp.normalize('/home/unitree')=='/home/unitree','unexpected remote home')
    make_directory(sftp,'/home/unitree/as2w_stage',True)
    make_directory(sftp,folder)
    parents=set()
    for name,data in sorted(blobs.items()):
        path=folder
        for component in name.split('/')[:-1]:
            path+='/'+component
            if path not in parents:
                make_directory(sftp,path)
                parents.add(path)
        target=folder+'/'+name
        with sftp.open(target,'wx') as w:
            w.write(data)
        with sftp.open(target,'rb') as reader:
            value=hashlib.sha256()
            for block in iter(lambda:reader.read(131072),b''): value.update(block)
        require(value.hexdigest()==digest(data),'readback mismatch '+name)

def send(source,dest,folder,blobs,site=None,password=False):
    import paramiko
    c=wifi.read_site(site)
    source,dest=wifi.endpoints(c,source,dest)
    wifi.wlan(source,c)
    wifi.verify(source,dest,c)
    alias=c['known_hosts_alias']
    key=wifi.trusted_key(c)
    if password:
        require(sys.stdin.isatty(),'use an interactive console')
    with socket.create_connection((dest,22),timeout=8,source_address=(source,0)) as sock:
        with paramiko.SSHClient() as client:
            client.get_host_keys().add(alias,'ssh-ed25519',key)
            client.set_missing_host_key_policy(paramiko.RejectPolicy())
            opts=dict(sock=sock,username='unitree',allow_agent=not password,look_for_keys=False,
                      timeout=10,banner_timeout=10,auth_timeout=15)
            if password:
                opts['password']=getpass.getpass('Orin account password: ')
            else:
                identity=Path.home()/'.ssh/id_ed25519'
                if identity.is_file():
                    opts['key_filename']=str(identity)
            client.connect(alias,**opts)
            with client.open_sftp() as sftp:
                sftp.get_channel().settimeout(30)
                transfer(sftp,folder,blobs)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    p.add_argument('manifest',type=Path,help='JSON mapping relative paths to SHA256')
    p.add_argument('--manifest-sha256',required=True)
    p.add_argument('--upload',action='store_true',help='requires a deployment request')
    p.add_argument('--site',type=Path)
    p.add_argument('--password',action='store_true',help='explicit interactive alternative to SSH keys')
    p.add_argument('--source')
    p.add_argument('--orin')
    a=p.parse_args()
    try:
        blobs,policy,folder=plan(a.root.resolve(strict=True),a.manifest,a.manifest_sha256)
        print(json.dumps(dict(scope='PLAN_ONLY',target=folder,files=list(blobs),holds=policy['holds'],
                              motion_authorized=False)))
        if policy['holds']:return 3
        if a.upload:
            send(a.source,a.orin,folder,blobs,a.site,a.password)
            print(json.dumps(dict(scope='STAGED_BYTES_ONLY',target=folder,files=len(blobs),motion_authorized=False)))
        return 0
    except Exception as e:
        print(json.dumps(dict(scope='ABORT',reason=str(e)[:180],motion_authorized=False)))
        return 2

if __name__=='__main__':
    sys.exit(main())
