"""Visual test bench for the sea: headless Gazebo with the sea_surface model, a sun, whales at fixed
depths and cameras; saves OUT_PREFIX_down.png and OUT_PREFIX_glare.png (about 5 s per render).
Usage: sea_bench.py OUT_PREFIX [extra_world_sdf_file]
  extra_world_sdf_file: SDF snippet added to the world (e.g. effect models to try out)
  env: SUN (light direction), INTENSITY, SPEC (sun specular rgba), SKY (scene sky element),
       PRE (python file exec'd once the server runs; `node` is a gz transport Node), WAIT, NFRAMES
Runs its own Gazebo (GZ_PARTITION=bench), separate from a running sim.

Cameras: 'down' (30 m up, straight down, sees 4 whales at increasing depth) and 'glare'
(25 m up, 70 deg down like the SIYI, looking towards the sun's azimuth).
"""
import os
import signal
import subprocess
import sys
import time

os.environ['PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION'] = 'python'
sys.path.insert(0, '/home/lachie/px4_ws/src/px4-mpc/px4_mpc')
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

HERE = os.path.dirname(os.path.abspath(sys.argv[1])) or '.'
OUT = sys.argv[1]
EXTRA = open(sys.argv[2]).read() if len(sys.argv) > 2 else ''
SKY = os.environ.get("SKY", "")
INTENSITY = os.environ.get("INTENSITY", "1")
SPEC = os.environ.get("SPEC", "0.271 0.271 0.271 1")
SUN = os.environ.get('SUN', '0.001 0.625 -0.78')
MODELS = '/home/lachie/px4_ws/PX4-Autopilot-AAM/Tools/simulation/gz/models'

# whale meshes (neutral bend), once
wdir = os.path.join(HERE, 'whale')
if not os.path.exists(os.path.join(wdir, 'bend_08.obj')):
    from px4_mpc.whale_mesh import WhaleMesh
    DEFAULT_MODEL = MODELS + '/blue_whale/meshes/blue_whale.glb'
    WhaleMesh(DEFAULT_MODEL, 9.0, 17).write_obj(wdir)

scale = 1.3
whales = ''
for i, (x, z) in enumerate([(-15, -0.65 * scale), (-5, -1.8), (5, -2.8), (15, -4.3)]):
    whales += f'''
    <model name="whale_{i}"><static>true</static><pose>0 {x} {z} 0 0 0</pose>
      <link name="l"><visual name="v"><cast_shadows>false</cast_shadows><geometry><mesh><uri>{wdir}/bend_08.obj</uri>
        <scale>{scale} {scale} {scale}</scale></mesh></geometry></visual></link></model>'''


def camera(name, pose, hfov=1.2):
    return f'''
    <model name="cam_{name}"><static>true</static><pose>{pose}</pose>
      <link name="l"><sensor name="c" type="camera"><always_on>1</always_on><update_rate>5</update_rate>
        <topic>bench/{name}</topic><camera><horizontal_fov>{hfov}</horizontal_fov>
        <image><width>1280</width><height>720</height><format>R8G8B8</format></image>
        <clip><near>0.1</near><far>3000</far></clip></camera></sensor></link></model>'''


world = f'''<?xml version="1.0"?>
<sdf version="1.9"><world name="bench">
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <scene><grid>false</grid><ambient>0.4 0.4 0.4 1</ambient><background>0.62 0.75 0.88 1</background><shadows>true</shadows>{SKY}</scene>
  <include><uri>model://sea_surface</uri></include>
  <light name="sunUTC" type="directional"><pose>0 0 500 0 0 0</pose><cast_shadows>true</cast_shadows>
    <intensity>{INTENSITY}</intensity><direction>{SUN}</direction><diffuse>0.904 0.904 0.904 1</diffuse>
    <specular>{SPEC}</specular></light>
  {whales}
  {camera('down', '0 0 30 0 1.5708 0')}
  {camera('glare', '0 12 25 0 1.2217 -1.5708')}
  {EXTRA}
</world></sdf>'''
wpath = os.path.join(HERE, 'bench.sdf')
open(wpath, 'w').write(world)

env = dict(os.environ, GZ_SIM_RESOURCE_PATH=MODELS, MESA_D3D12_DEFAULT_ADAPTER_NAME='NVIDIA',
           GZ_IP='127.0.0.1', GZ_PARTITION='bench')
os.environ.update(GZ_IP='127.0.0.1', GZ_PARTITION='bench')
log = open(os.path.join(HERE, 'server.log'), 'w')
srv = subprocess.Popen(['gz', 'sim', '-s', '-r', '-v', '2', wpath], env=env, stdout=log, stderr=log,
                       start_new_session=True)
try:
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image as GzImage
    node = Node()
    frames = {}
    for name in ('down', 'glare'):
        node.subscribe(GzImage, f'bench/{name}', lambda m, n=name: frames.__setitem__(n, frames.get(n, 0) and m or m) or counts.__setitem__(n, counts.get(n, 0) + 1))
    counts = {}
    if os.environ.get('PRE'):
        time.sleep(2)
        exec(open(os.environ['PRE']).read())
        time.sleep(1.5)
        frames.clear(); counts.clear()
    t0 = time.time()
    while time.time() - t0 < float(os.environ.get('WAIT', 40)) and min(counts.get('down', 0), counts.get('glare', 0)) < int(os.environ.get('NFRAMES', 6)):
        time.sleep(0.2)
    for name, m in frames.items():
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        Image.fromarray(a).save(f'{OUT}_{name}.png')
    print('frames:', counts, 'in %.1f s' % (time.time() - t0))
finally:
    os.killpg(srv.pid, signal.SIGINT)
    try:
        srv.wait(10)
    except subprocess.TimeoutExpired:
        os.killpg(srv.pid, signal.SIGKILL)
