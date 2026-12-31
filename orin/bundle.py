"""Create a relative archive matching the operator's home. No network or actuators."""
import gzip
import io
import tarfile
import tempfile
from pathlib import Path, PurePosixPath

from src.project import ROOT, BUILD, BANK, build, read, require, sha, verify, validate_yaml

ORT = "as2w_orin/deps/onnxruntime-linux-aarch64-1.22.0"
ADAPTER = "as2w_sdk_fsm_r03_82c10b89ffe5/libfsm_ort.so"
AM = "as2w_am10_r1_20261230"


def members(key):
    """Only named and checked files are archived, never a recursive live directory."""
    require(key in ("glide_r2","am7_board","am7_hw"),"no hardware bundle for sim03")
    files, links = {}, {}
    lock = read(ROOT/"config/layout.lock.json")
    field = build(key)/"field"
    release = read(field/"orin_release.json")
    dirname = PurePosixPath(release["orin_dir"]).name
    require(release["orin_dir"]=="/home/unitree/"+dirname and dirname.startswith("as2w_"),"destination")
    for name in lock["profiles"][key]["files"]:
        files[f"{dirname}/{name}"] = field/name
    files[ADAPTER] = ROOT/"orin/native/libfsm_ort.so"
    links[dirname+"/libfsm_ort.so"] = "../"+ADAPTER
    deps = read(ROOT/"orin/dependencies.lock.json")
    for rel in deps["runtime"]:
        if rel=="libfsm_ort.so":continue
        if rel=="core/lib/libddsc.so":
            links[dirname+"/"+rel] = "libddsc.so.0"
        else:
            files[dirname+"/"+rel] = ROOT/"orin/vendor/runtime"/rel
    for rel in deps["ort"]:
        files[ORT+"/"+rel] = ROOT/"orin/vendor/ort"/rel
    links[ORT+"/lib/libonnxruntime.so"] = "libonnxruntime.so.1"
    links[ORT+"/lib/libonnxruntime.so.1"] = "libonnxruntime.so.1.22.0"
    if key.startswith("am7_"):
        files[AM+"/shim/onnxruntime.py"] = ROOT/"orin/shim/onnxruntime.py"
        links["as2w_r08_fsm_20261230/libfsm_ort.so"] = "../"+ADAPTER
        for rel in lock["hashes"]:
            if rel.startswith("weights/anymotion10/"):
                files[f"{AM}/{BANK}/"+rel.split("/",2)[2]] = ROOT/rel
    for p in (ROOT/"licenses").glob("*"):
        if p.is_file():files[dirname+"/licenses/"+p.name]=p
    return files,links


def package(key):
    verify()
    validate_yaml(key)
    files,links=members(key)
    out=BUILD/"orin"
    out.mkdir(parents=True,exist_ok=True)
    archive=out/f"{key}.tar.gz"
    lines=[]
    with tempfile.NamedTemporaryFile(dir=out,delete=False) as temp:
        with gzip.GzipFile(fileobj=temp,mode="wb",filename="",mtime=0,compresslevel=2) as compressed, \
                tarfile.open(fileobj=compressed,mode="w") as tar:
            for name,path in sorted(files.items()):
                lines.append(sha(path)+"  "+name)
                info=tarfile.TarInfo(name)
                info.size=path.stat().st_size
                info.mode=0o600
                with path.open("rb") as handle:tar.addfile(info,handle)
            for name,target in sorted(links.items()):
                info=tarfile.TarInfo(name)
                info.type=tarfile.SYMTYPE
                info.linkname=target
                tar.addfile(info)
            info=tarfile.TarInfo(key+".sha256")
            data=("\n".join(lines)+"\n").encode()
            info.size=len(data)
            tar.addfile(info,io.BytesIO(data))
    Path(temp.name).replace(archive)
    print("SHA256",sha(archive))
    return archive
