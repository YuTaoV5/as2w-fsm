"""SIM_ONLY 60s constant command plus 3s release, isolated copy of the GUI ground."""
import sys,tempfile,json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import unified_fsm as U

def plain(path, training_xml=None):
    tree=ET.parse(U.WORLD_XML)
    world=tree.find("worldbody")
    if training_xml:
        import hashlib
        src=Path(training_xml)
        if hashlib.sha256(src.read_bytes()).hexdigest()!="9de0bc4d53da4883bcd1f7754346c0bc7984d9c95e0de7ed1c367ab0209c6fad":
            raise ValueError("Expected W3 training world")
        floor=ET.parse(src).find("worldbody/geom[@name='floor']")
        world.find("geom[@name='ground']").set("solref",floor.attrib["solref"])
    for item in list(world):
        if item.tag in ("body","geom") and item.get("name") not in ("base_link","ground"):
            world.remove(item)
    assert world.find("geom[@name='ground']").get("type")=="plane"
    tree.find("compiler").set("meshdir",str(Path(U.WORLD_XML).parent.resolve()))
    tree.write(path,encoding="unicode")

def sweep(training_xml=None):
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)/"ground.xml"
        plain(path, training_xml)
        f=U.UnifiedFSM(lane="flat",world_path=path)
    for name in ("w3l_2000","w3l_3500"):
        for vx in (.35,.45,.60,.70):
            for yaw in range(0,360,60):
                f.reset_lane("flat",yaw_deg=yaw,quiet=True)
                f._enter_walk(name)
                s=f.sim
                rows=[]
                for i in range(3150):
                    tel=f.step((1.2*vx/.7 if i<3000 else 0,0,0))
                    if f.state!="F160WALK": break
                    assert f.last_cmd[2]==0 and (i<3000 or f.last_cmd[0]==0)
                    rows.append([tel["upright"],tel["vx"],max(abs(s.data.ctrl[s.aid[n]]) for n in U.H.WHEELS),*s.get_q()[:12]])
                a=np.array(rows)
                rec=dict(model=name,vx=vx,yaw=yaw,frames=len(rows),end=f.state)
                if len(a)==3150:
                    rec.update(up_min=float(a[:,0].min()),vx_mean=float(a[100:3000,1].mean()),
                               cap_fraction=float((a[:3000,2]>12).mean()),max_pose_change=float(abs(a[100:200,3:].mean(0)-a[2900:3000,3:].mean(0)).max()),
                               released_speed=float(abs(a[-50:,1]).mean()))
                print("TRIAL",json.dumps(rec),flush=True)
if __name__=="__main__":
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument("--training-xml",help="A/B test only: copy W3 ground solref")
    parser.add_argument("--write-world",type=Path,help="Generate an isolated GUI floor instead of running tests")
    args=parser.parse_args()
    if args.write_world:
        with args.write_world.open("x",encoding="utf-8") as out:
            plain(out,args.training_xml)
    else:
        sweep(args.training_xml)
