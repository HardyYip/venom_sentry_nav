"""Compare the simulation default tree with the pinned PB source archive."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile

import yaml

base = Path(__file__).resolve().parent
pin = 'd111b635d326775c6c19aa12500a0bbd6a27a588'
prefix = 'pb2025_sentry_behavior-' + pin
config_path = 'params/sentry_behavior.yaml'
with tarfile.open(sys.argv[1]) as archive:
    config = archive.extractfile(prefix + '/' + config_path).read()
    assert config == (base/config_path).read_bytes()
    tree_id = yaml.safe_load(config)['pb2025_sentry_behavior_client']['ros__parameters']['target_tree']
    xml_path = 'behavior_trees/' + tree_id + '.xml'
    original = archive.extractfile(prefix + '/' + xml_path).read()
candidate = (base/xml_path).read_bytes()
old = b'goal="4.65;-3.5;0"'
new = b'goal="4.8;-3.0;0"'
assert original.count(old) == 1 and original.replace(old, new) == candidate
report = {'pin': pin, 'tree_id': tree_id, 'only_xml_edit': [old.decode(), new.decode()]}
with tempfile.TemporaryDirectory() as temp:
    for label, data, goal in [('upstream', original, '4.65;-3.5;0'), ('candidate', candidate, '4.8;-3.0;0')]:
        xml = Path(temp)/(label+'.xml')
        xml.write_bytes(data)
        response = subprocess.run([base/'sim_tree', xml, tree_id],
                                  input='0 300 1\n4 300 1\n4 300 0\n4 421 1\n5 300 1\n',
                                  text=True, check=True, capture_output=True).stdout.splitlines()
        assert response == ['wait', goal, '0;0;0', 'wait', 'wait']
        report[label] = {'sha256': hashlib.sha256(data).hexdigest(), 'outputs': response}
print(json.dumps(report, indent=2))
