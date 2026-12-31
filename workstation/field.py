"""Windows operator entry. Offline preparation and release checks precede any SSH."""
import argparse
import hashlib
import json
import re
import subprocess
import sys
from pathlib import Path, PurePosixPath

import host

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from src.project import build, verify

VERSIONS={
    'glide_r2': ('H3D-2251-R08-FSM03-GLIDE-R2', 'fsm'),
    'am7_board': ('H3D-2251-R08-FSM03-AM7-HW01', 'am7'),
    'am7_hw': ('H3D-2251-R08-FSM03-AM7-HW01', 'am7'),
}
MODEL = '86072186e56beaeb964f182f3492f741b4ddad2e09608400c17f4a53272234d0'
MAP = 'f33fcae4d72e353efdb3d9b727b131fa72965890b9c5f97be14b1d58c3de598c'
class Hold(Exception):
    pass


def require(ok, why):
    if not ok:
        raise Hold(why)


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def read(p):
    return json.loads(p.read_text(encoding='utf-8-sig'))


def release(key):
    VERSION, scope = VERSIONS[key]
    RELEASE = build(key)/'field'
    sys.path.insert(0, str(RELEASE))
    from release_check import validate, LIB_SHA
    revision = validate(RELEASE)
    require(revision['policy_id'] == VERSION, '所选硬件包 版本不匹配。')
    require(scope in revision.get('accepted_scopes', []),
            '所选硬件包 尚无本版本实机验收，未联系 Orin。')
    receipt = read(RELEASE / 'field_receipt.json')
    require(receipt['scope'] == scope and receipt['result'] == 'PASS'
            and receipt['policy_id'] == revision['policy_id']
            and receipt['contract_sha256'] == revision['contract_sha256']
            and receipt['orin_release_sha256'] == digest(RELEASE / 'orin_release.json'),
            '实机证据与程序不匹配。')
    package = RELEASE
    contract_path = package / 'assets/flat/contract.json'
    require(contract_path.is_file(), '缺少完整实机合同。')
    contract = read(contract_path)
    flags = contract.get('actual_runtime_flags', {})
    problems = []
    if not (contract.get('sim_only') is False and contract.get('hardware_enabled') is True
            and contract.get('promotable') is True and flags.get('hardware_enabled') is True
            and flags.get('sim_only') is False and flags.get('policy_id')
            and flags['policy_id'] != 'H3-SIM-r01'):
        problems.append('当前合同未放行实机。' + str(contract_path) + '  ' +
                        str(flags.get('policy_id')) + '  hardware_enabled=' +
                        str(contract.get('hardware_enabled')) + '  sim_only=' + str(contract.get('sim_only')))
    transport = contract.get('field_transport_sha256', '')
    if not re.fullmatch('[a-f0-9]{64}', str(transport)) or not (RELEASE / 'orin_release.json').is_file():
        problems.append('缺少与该合同匹配、已验收的 Orin 完整状态机入口及其发布指纹。')
    require(not problems, '\n'.join(problems))
    import yaml
    profile = read(RELEASE / 'orin_release.json')
    require(profile.get('policy_id') == flags['policy_id'], '权重版本不匹配。')
    require(profile.get('contract_sha256') == digest(contract_path), '合同指纹不匹配。')
    manifest = RELEASE / 'assets.json'
    require(profile.get('assets_sha256') == digest(manifest), '资产清单不匹配。')
    pins = read(manifest)
    require(pins.get('flat/exported/policy.onnx') == MODEL and pins.get('unitree58_measured.map') == MAP,
            'model_2250 或 16 轴映射不匹配。')
    require(pins.get('flat/contract.json') == digest(contract_path) and
            flags.get('state_sign') == [1] * 16 and flags.get('target_sign') == [1] * 16,
            '合同或轴方向错误。')
    require(yaml.safe_load((RELEASE / 'assets/flat/params/deploy.yaml').read_text(encoding='utf8')) == flags,
            '训练和部署运行参数不一致。')
    require(set(read(ROOT / 'config/base_assets.json')) <= set(pins), '完整状态机资产缺失。')
    checks = []
    for name, sha in pins.items():
        require(re.fullmatch('[A-Za-z0-9_./-]+', name) and not name.startswith('/')
                and '..' not in PurePosixPath(name).parts, '资产路径异常。')
        require(sha == digest(RELEASE / 'assets' / name), '本机资产不匹配 ' + name)
        checks.append(sha + '  assets/' + name)
    directory = profile.get('orin_dir', '')
    require(re.fullmatch('/home/unitree/as2w_[A-Za-z0-9_.-]+', directory), '缺少有效的 Orin 目录。')
    require(profile.get('entry') == 'field_session.py' and profile.get('field_transport_sha256') == transport
            and digest(RELEASE / 'field_session.py') == transport, '机载入口指纹不匹配。')
    checks.extend(sha + '  ' + name for name, sha in revision['runtime'].items())
    checks.extend((LIB_SHA + '  libfsm_ort.so', digest(RELEASE / 'orin_release.json') + '  orin_release.json',
                   digest(RELEASE / 'field_receipt.json') + '  field_receipt.json'))
    return directory, '\n'.join(checks)



def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=VERSIONS)
    parser.add_argument("mode", choices=("validate","check","start"), default="validate", nargs="?")
    args=parser.parse_args()
    verify()
    directory, checks = release(args.profile)
    print(args.profile,directory,len(checks.splitlines()),"pins")
    if args.mode=="validate":
        return 0
    src,dst=host.wireless()
    if args.mode=="start":
        print("本次启动机载状态机并可能交接电机控制权。请确认已取得本次许可、四腿趴稳、现场隔离、物理急停在手。")
        if args.profile.startswith("am7_"):
            print("AM7 候选。STAND 组合键选择后，松开并站稳会自动执行。无需再按 A。")
            print("此版没有高度保护，动作中只处理 X。软件停止可能卸力。")
        else:
            print("GLIDE-R2。A 起身，B 平地，L1+B 双足，Y 请求回站，翻转请求可能触发 DR199。")
        print("X 停发可能卸力，SSH 断开不保证停机。")
        require(input("本次接管请输入 TAKEOVER，其他输入取消 > ").strip()=="TAKEOVER","已取消")
    flags=" --check" if args.mode=="check" else (" --am7" if args.profile.startswith("am7_") else "")
    command = host.remote_guard()+"""cd "$DIR"
test "$(pwd -P)" = "$DIR"
sha256sum -c --quiet - <<'AS2W_PINS'
$CHECKS
AS2W_PINS
source ./env.sh
exec python3 -B -u field_session.py""".replace('$DIR',directory).replace('$CHECKS',checks)+flags
    result = subprocess.run(['ssh.exe', '-4', '-tt', '-b', src,
                             '-o', 'HostKeyAlias=' + host.settings()['known_hosts_alias'], '-o', 'HostKeyAlgorithms=ssh-ed25519',
                             '-o', 'StrictHostKeyChecking=yes', '-o', 'ClearAllForwardings=yes',
                             '-o', 'NumberOfPasswordPrompts=1', '-o', 'ConnectTimeout=8', '-o', 'ConnectionAttempts=1',
                             'unitree@' + dst, command])
    if result.returncode != 0:
        print('会话异常结束。实际电机状态待现场确认，未自动重连或回切。')
        return 2
    print('机载入口已退出，请以现场反馈确认控制状态。')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Hold as e:
        print('[HOLD]', e)
        sys.exit(3)
    except (Exception, KeyboardInterrupt) as e:
        print('[ERROR]', type(e).__name__, str(e)[:220])
        sys.exit(2)
