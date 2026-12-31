"""Loopback dashboard. Board hosts the site, profiles and trace reader.
The workstation forwards authenticated requests and runs the local simulator."""
import http.client
import json
import os
import secrets
import subprocess
import sys
import threading
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from domain import (ACTIONS,BASE,OPTIONS,ROOT,Conflict,Store,catalog,decode,packed,
                    parse,require,revision,runtime,speeds,trace,translate,validate)

PUBLIC={'/':('index.html','text/html'),'/style.css':('style.css','text/css'),
        '/ui.js':('ui.js','text/javascript')}
API={'/api/open','/api/trace','/api/preview','/api/save','/api/load','/api/sim','/api/inspect','/api/close'}
MAX=16384
SIM=threading.Lock()

class Dashboard:
    def __init__(self,root,board=False):
        self.store=Store(root)
        self.board=board

    def call(self,path,arg):
        if path=='/api/open':
            return dict(self.store.status(),catalog=catalog(),runtime=runtime(self.board),base=BASE,actions=ACTIONS,order=list(ACTIONS),
                        options=OPTIONS,location='Orin' if self.board else '本机',hardware=False)
        if path=='/api/inspect':
            return runtime(self.board)
        if path=='/api/trace':return trace(self.board,arg.get('id'),arg.get('stamp'))
        if path=='/api/load':return dict(profile=self.store.load(arg['id']))
        if path=='/api/save':
            require('base' in arg,'缺少当前版本号')
            return self.store.save(arg['profile'],arg['base'])
        if path=='/api/preview':
            p=validate(arg['profile'])
            require(type(arg['boost'])==bool,'无效按键状态')
            key=translate(p,arg['bits']) if 'bits' in arg else decode(p,arg['combo'])
            axes,cmd=speeds(p,arg['axes'],arg['boost'] or key=='boost')
            return dict(action=key,command=cmd,axes=axes,revision=revision(p))
        raise ValueError('无此操作')

def simulate(arg):
    if not SIM.acquire(False):raise Conflict('已有试跑进行中')
    try:
        run=subprocess.run([sys.executable,'-X','utf8','-B',str(ROOT/'sim_runner.py')],
                           input=packed(arg),cwd=str(ROOT),stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE,timeout=100)
        if not run.stdout.strip():raise ValueError('本机仿真未启动，请检查 Python 仿真依赖')
        ans=parse(run.stdout.splitlines()[-1])
        require(not run.returncode and 'error' not in ans,ans.get('error','仿真失败'))
        return ans
    finally:SIM.release()

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass

    def reply(self,status,body,kind='application/json'):
        self.send_response(status)
        self.send_header('Content-Type',kind+'; charset=utf-8')
        self.send_header('Content-Length',str(len(body)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Cross-Origin-Resource-Policy','same-origin')
        self.send_header('Referrer-Policy','no-referrer')
        self.send_header('Content-Security-Policy',"default-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'; style-src 'self' 'unsafe-inline'")
        self.end_headers()
        self.wfile.write(body)

    def handle_page(self,post):
        s=self.server
        # Consume bounded requests before returning errors. On Windows closing
        # a socket with unread POST data can discard the entire 403/404 reply.
        data=None
        if post:
            lengths=self.headers.get_all('Content-Length') or []
            if len(lengths)!=1 or not lengths[0].isascii() or not lengths[0].isdigit() or len(lengths[0])>6 or self.headers.get('Transfer-Encoding'):
                return self.reply(400,b'{}')
            size=int(lengths[0])
            if size>MAX:return self.reply(413,b'{}')
            self.connection.settimeout(10)
            data=self.rfile.read(size)
            if len(data)!=size:return self.reply(400,b'{}')
        origin='http://127.0.0.1:%s'%s.server_port
        if self.headers.get_all('Host')!=[origin[7:]]:
            return self.reply(403,b'{}')
        if post or s.board:
            token=self.headers.get('X-Console','')
            if not secrets.compare_digest(token.encode(),s.token.encode()) or self.headers.get('Origin')!=origin:
                return self.reply(403,b'{}')
        if (post and self.path not in API) or (not post and self.path not in PUBLIC):
            return self.reply(404,b'{}')
        if not post and self.headers.get('Sec-Fetch-Site')=='cross-site':
            return self.reply(403,b'{}')
        try:
            if post:
                require(self.headers.get_content_type()=='application/json','需要 JSON')
                arg=parse(data)
                require(type(arg)==dict,'请求格式错误')
            if self.path=='/api/sim':
                if s.board:return self.reply(404,b'{}')
                return self.reply(200,packed(simulate(arg)))
            if self.path=='/api/close':
                if s.board:return self.reply(404,b'{}')
                if SIM.locked():raise Conflict('请等本机仿真结束')
                self.reply(200,packed(dict(closed=True)))
                s.closing.set()
                return
            kind='application/json' if post else PUBLIC[self.path][1]
            code=200
            if s.tunnel:
                conn=http.client.HTTPConnection('127.0.0.1',s.tunnel,timeout=7)
                try:
                    conn.request(self.command,self.path,data,{'X-Console':s.remote_key,
                        'Origin':'http://127.0.0.1:%d'%s.tunnel,'Content-Type':'application/json'})
                    resp=conn.getresponse()
                    code=resp.status
                    out=resp.read(2**21)
                finally:conn.close()
            elif post:out=packed(s.dashboard.call(self.path,arg))
            else:out=(ROOT/'web'/PUBLIC[self.path][0]).read_bytes()
            if self.path=='/' and not s.board:
                out=out.replace(b'__CONSOLE_KEY__',s.token.encode())
            return self.reply(code,out,kind)
        except Conflict as e:self.reply(409,packed(dict(error=str(e))))
        except (KeyError,TypeError,ValueError,RecursionError) as e:
            self.reply(400,packed(dict(error=str(e)[:200])))
        except (OSError,http.client.HTTPException,subprocess.TimeoutExpired):
            self.reply(503,packed(dict(error='连接或文件不可用，请检查窗口和 Wi-Fi 后重试')))

    def do_GET(self):self.handle_page(False)
    def do_POST(self):self.handle_page(True)

def server(port,board=False,tunnel=None,key=None,folder=None,proxy=False):
    srv=ThreadingHTTPServer(('127.0.0.1',port),Handler)
    srv.board=board
    srv.closing=threading.Event()
    srv.tunnel=tunnel
    srv.remote_key=key
    srv.token=key if board else secrets.token_hex(32)
    if not tunnel and not proxy:
        srv.dashboard=Dashboard(folder or PathRoot(board),board)
    return srv

def PathRoot(board):
    from pathlib import Path
    return Path.home()/('.as2w-console' if board else '.as2w-console-local')

if __name__=='__main__':
    os.umask(0o077)
    require(sys.argv[1]=='--board','use start.py on workstation')
    key=sys.stdin.readline().strip()
    require(len(key)==64,'invalid session')
    with server(int(sys.argv[2]),board=True,key=key) as httpd:
        def monitor():
            # SSH closes stdin when the local launcher exits.
            sys.stdin.read(1)
            httpd.shutdown()
        threading.Thread(target=monitor,daemon=True).start()
        print('CONSOLE_READY',flush=True)
        httpd.serve_forever()
