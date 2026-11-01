"""Release staging is local and deployment rejects tampering before SSH."""
import importlib.util,json,tempfile,unittest,hashlib
from pathlib import Path
from unittest.mock import patch
from calibration_runtime import REVISION
from test_calibration_runtime import profile
ROOT=Path(__file__).resolve().parents[1]
def module(name):
 spec=importlib.util.spec_from_file_location(name,ROOT/'tools'/(name+'.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
class ReleaseTests(unittest.TestCase):
 def test_stage_and_manifest_before_connect(self):
  prep=module('prepare_vision_release');dep=module('deploy_dual_camera_calibration')
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);(root/'vision').mkdir();(root/'tmp').mkdir()
   names=('station_motion_bridge.py','station_precision.py','station_ring.py','calibration_runtime.py','vision_protocol.py','camera_bindings.py','cameras-fixed.env','swust-station-motion-test.service')
   for name in names:(root/'vision'/name).write_bytes((ROOT/'vision'/name).read_bytes())
   (root/'tmp/station-motion-token.txt').write_text('test-only-token')
   cal=root/'cal.json';cal.write_text(json.dumps(dict(mount_revision=REVISION,profiles={'station':profile('station')})))
   with patch.object(prep,'ROOT',root):folder=prep.prepare(cal)
   manifest=json.loads((folder/'manifest.json').read_text())
   self.assertEqual(set(manifest),set(names)|{'config.json','dual_camera_parameters.json'})
   for name,digest in manifest.items():self.assertEqual(hashlib.sha256((folder/name).read_bytes()).hexdigest(),digest)
   (folder/'station_motion_bridge.py').write_text('tampered')
   with patch.object(dep,'ROOT',root),patch.object(dep.paramiko,'SSHClient') as ssh:
    with self.assertRaises(ValueError):dep.deploy('unused','unused','unused',restore=True)
    ssh.assert_not_called()
