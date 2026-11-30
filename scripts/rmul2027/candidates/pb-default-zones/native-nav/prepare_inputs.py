"""Apply the candidate's qualified navigation and lidar configuration to the CAD world."""
import hashlib
import json
import os
from pathlib import Path
import shutil
from xml.etree import ElementTree as ET

case_path = Path('case.json')
case = json.loads(case_path.read_text())
profile = Path('/tmp/profile/sample')
if profile.exists():
    shutil.copyfile(profile/'nav.yaml', 'nav.yaml')
    world = ET.parse('world.sdf')
    reference = ET.parse(profile/'world.sdf')
    qualified = json.loads((profile/'case.json').read_text())['poses']
    for key, name in [('odin', 'odin_lidar'), ('mid', 'front_mid360_lidar')]:
        parent_path = ".//model[@name='cart']/link[@name='body']"
        body = world.find(parent_path)
        sensor_path = f"sensor[@name='{name}']"
        sensor = reference.find(parent_path+'/'+sensor_path)
        if list(map(float, sensor.findtext('pose').split())) != qualified[key]:
            raise ValueError('Inconsistent sensor transform for '+key)
        body.remove(body.find(sensor_path))
        body.append(sensor)
    world.write('world.sdf', encoding='utf-8', xml_declaration=True)
    case['poses'] = qualified
    case_path.write_text(json.dumps(case)+'\n')
    metadata = dict(sensor_poses=qualified, smoother_input=os.environ['PB_SMOOTHER_INPUT'],
                    nav_sha256=hashlib.sha256(Path('nav.yaml').read_bytes()).hexdigest(),
                    backend_sha256=hashlib.sha256(Path('/tmp/profile/candidate_nav.py').read_bytes()).hexdigest())
    Path('candidate-profile.json').write_text(json.dumps(metadata, indent=2)+'\n')
navigation = {key: case[key] for key in ('start', 'poses', 'chassis_polygon')}
Path('navigation.json').write_text(json.dumps(navigation)+'\n')
