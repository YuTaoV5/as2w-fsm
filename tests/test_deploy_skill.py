"""Offline tests for the bundled Codex skill. No workstation profile or network required."""
import json
import io
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch, MagicMock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "skills/as2w-orin-wifi-deploy/scripts"))
import r08_snapshot as snapshot
import trace_r08 as trace
import wifi


class SkillTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "site.json"
        self.site = dict(workstation_ip="10.8.0.8", orin_ip="10.8.0.9",
                         robot_source="10.9.0.8", robot_peer="10.9.0.9",
                         interface="WLAN", workstation_ssid="lab24", orin_ssid="lab24",
                         known_hosts_alias="test-device", ed25519_sha256="SHA256:" + "A"*43)
        self.path.write_text(json.dumps(self.site), encoding="utf8")
        self.output = ("ssh=10.8.0.8 3333 10.8.0.9 22\nuser=unitree\narch=aarch64\n"
                       "ssid=lab24\npeer=10.9.0.9 dev eth0 src 10.9.0.8 uid 1000\n"
                       "default via 10.9.0.1 dev eth0\n")
        for name, digest in zip(snapshot.IDENTITY, snapshot.PROFILES["am7_board"][2]):
            self.output += f"pin {snapshot.AM7} {name} {digest}\n"

    def test_r06_compatibility_and_network_scope(self):
        with patch.object(wifi, "SITE", self.path):
            self.assertEqual(wifi.ALIAS, "test-device")
            self.assertEqual(wifi.FP, self.site["ed25519_sha256"])
            with patch.object(wifi.socket, "create_connection") as connect:
                with self.assertRaises(ValueError):
                    wifi.verify(self.site["workstation_ip"], self.site["robot_peer"])
                connect.assert_not_called()
        self.path.write_text(json.dumps(dict(self.site,unexpected="value")))
        with self.assertRaises(ValueError):
            wifi.read_site(self.path)

    def test_offline_and_wrong_remote_key(self):
        pins = MagicMock()
        with patch("sys.stdout",new_callable=io.StringIO), \
                patch.object(wifi.socket,"create_connection") as connect, \
                patch.object(wifi,"trusted_key",return_value=pins), \
                patch.object(sys,"argv",["wifi.py","--site",str(self.path),"--offline"]):
            self.assertEqual(wifi.main(),0)
            connect.assert_not_called()
            with patch("paramiko.Transport") as transport:
                with self.assertRaisesRegex(ValueError,"identity"):
                    wifi.verify(self.site["workstation_ip"],self.site["orin_ip"],self.site)
                transport.return_value.__enter__.return_value.auth_password.assert_not_called()

    def test_wrong_ssid_route_and_mixed_snapshot(self):
        for bad in ("ssid=lab24wrong", "peer=10.9.0.9 dev wlan0 src 10.9.0.8",
                    "default via 10.9.0.1 dev wlan0", "user=other", "arch=x86_64"):
            prefix=bad.split("=")[0] if "=" in bad else "default "
            edited="\n".join(bad if l.startswith(prefix) else l for l in self.output.splitlines())
            with self.subTest(bad=bad),self.assertRaises(ValueError):
                wifi.parse_inventory(self.site,edited)
        pins=snapshot.PROFILES
        mixed=self.output.replace(pins["am7_board"][2][1],pins["am7_hw"][2][1])
        self.assertEqual(wifi.parse_inventory(self.site,mixed)[snapshot.AM7],"unrecognized")

    def test_inventory_cannot_substitute_board_for_revision(self):
        with patch("sys.stdout",new_callable=io.StringIO), \
                patch.object(wifi,"wlan"),patch.object(wifi,"verify"), \
                patch.object(wifi.subprocess,"check_output",return_value=self.output.encode()) as ssh, \
                patch.object(sys,"argv",["wifi.py","--site",str(self.path),"--inventory","--expect","am7_hw"]):
            self.assertEqual(wifi.main(),3)
            command=ssh.call_args.args[0]
            self.assertIn("StrictHostKeyChecking=yes", command)
            self.assertIn("BatchMode=yes",command)
            self.assertIn("sha256sum",command[-1])
            self.assertNotIn("source ./env.sh",command[-1])
            self.assertNotIn("ReleaseMode",command[-1])

    def test_versions(self):
        for profile, (_, scope, expected) in snapshot.PROFILES.items():
            base = ROOT / "config/releases" / profile
            manifest = json.loads((base/"orin_release.json").read_bytes())
            self.assertEqual(manifest["accepted_scopes"], [scope])
            self.assertEqual(expected, (snapshot.digest(base,"orin_release.json"),
                                        manifest["runtime"]["field_session.py"],
                                        snapshot.digest(base,"field_receipt.json")))

    def sample(self, tags, tail=b""):
        version=snapshot.PROFILES["am7_board"][2][0]
        rows=[dict(event="REVISION",runtime_sha256=version),*tags]
        path=self.path.with_name("sample.jsonl")
        path.write_bytes(b"".join(json.dumps(dict(r,ns=i*1000000)).encode()+b"\n"
                                  for i,r in enumerate(rows))+tail)
        return trace.summarize(path)

    def test_motion_then_session_fault(self):
        steps=["AM_PREPARE","AM_TRACK","AM_RETURN","AM_RECOVER","SETTLE","STAND"]
        r=self.sample([dict(event="AM7_SELECT",clip=96),
                       *(dict(event="FSM",state=s) for s in steps),
                       dict(event="AM7_REPRONE_DONE"),dict(event="AM7_RELOAD",clip=96),
                       dict(event="HARD_STOP",why="old state",state="WAIT"),
                       dict(event="TX_CLOSED",fault="old state"),dict(event="ABORT")])
        self.assertTrue(r["clips"][0]["returned_to_stand"])
        self.assertIn("reload_without_observed_refresh",r["warnings"])
        self.assertIn("stop_or_fault_recorded",r["warnings"])
        self.assertFalse(r["motion_authorized"])

    def test_truncated_trace(self):
        r=self.sample([dict(event="AM7_SELECT",clip=103),dict(event="FSM",state="AM_PREPARE"),
                       dict(event="TELEM",state="AM_TRACK")],b'{"broken":\0\0')
        self.assertEqual(r["clips"][0]["clip"],103)
        self.assertFalse(r["clips"][0]["returned_to_stand"])
        self.assertEqual(r["nul_bytes"],2)
        self.assertEqual(r["invalid_count"],1)
        self.assertIn("missing_or_ambiguous_TX_CLOSED",r["warnings"])

    def test_mixed_traces(self):
        with self.assertRaises(ValueError):
            self.sample([dict(event="REVISION")])


if __name__ == "__main__":
    unittest.main(verbosity=2)
