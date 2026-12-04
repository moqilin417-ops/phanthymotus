"""Serve the live mapping process as a true-colour 3D page in a browser.

The robot has no display and its DDS bus is locked to loopback, so a laptop
cannot subscribe to the map topics. This tool runs *on the robot* (inside the
perception image), rebuilds the coloured map from the card's own graph plus the
camera images, and serves it over plain HTTP. Open http://<robot>:8099 from the
canvas machine.

What it shows is the mapping card's optimized graph: every node's depth frame
is back-projected once, placed with that node's current optimized pose, and
voxel-downsampled. The card's uncoloured preview remains the canvas monitor.

    python3 /work/tools/mapping_web.py --port 8099 [--mount /path/mount.json]

No extra dependencies: Python stdlib HTTP + numpy/cv2/rclpy from the image,
and an inline WebGL renderer (no CDN, works offline).
"""
import argparse
import json
import threading
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

COLOR_TOPIC = '/ubuntu/camera/color'
DEPTH_TOPIC = '/ubuntu/camera/depth'
INFO_TOPIC = '/ubuntu/odometry_input/info'
META_TOPIC = '/ubuntu/odometry_input/camera_meta'
MOUNT_TOPIC = '/ubuntu/camera/rgbd/body_mount'
PREVIEW_TOPIC = '/pointcloud_slam/map'
FRAME_SKEW_NS = 30_000_000
STRIDE_BYTES = 16          # vec3 float32 + rgba uint8, 16-byte aligned


def rigid(pose):
    """4x4 numpy from a row-major nested sequence or an array."""
    return np.asarray(pose, dtype=float).reshape(4, 4)


def place(points, pose):
    return np.asarray(points, np.float32) @ pose[:3, :3].T.astype(np.float32) + pose[:3, 3].astype(np.float32)


def voxel_downsample(points, rgb, voxel, max_points):
    """One colour per voxel, deterministic order; bounded point count."""
    points = np.asarray(points, np.float32)
    rgb = np.asarray(rgb, np.uint32)
    if not len(points):
        return points.reshape(-1, 3), rgb
    keys = np.floor(points / float(voxel)).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    if len(first) > max_points:
        first = first[np.linspace(0, len(first) - 1, max_points, dtype=np.int64)]
    return points[first], rgb[first]


def encode(points, rgb):
    """Binary body for /cloud.bin: 16 bytes per point, xyz float32 + rgba uint8."""
    points = np.asarray(points, np.float32).reshape(-1, 3)
    rgb = np.asarray(rgb, np.uint32).reshape(-1)
    n = len(points)
    body = np.zeros((n, 16), np.uint8)
    body[:, :12] = points.view(np.uint8).reshape(n, 12)
    body[:, 12] = (rgb >> 16) & 255
    body[:, 13] = (rgb >> 8) & 255
    body[:, 14] = rgb & 255
    body[:, 15] = 255
    return body.tobytes()


HTML = """<!doctype html><html><head><meta charset="utf-8">
<title>Bumi 彩色建图</title>
<style>html,body{margin:0;height:100%;background:#101216;overflow:hidden;font:13px system-ui,sans-serif;color:#cfd6e4}
#hud{position:fixed;left:12px;top:10px;line-height:1.6;pointer-events:none;text-shadow:0 1px 2px #000}
#msg{position:fixed;right:12px;bottom:10px;opacity:.75}</style></head><body>
<div id="hud">Bumi 彩色建图<br><span id="st">连接中…</span></div>
<div id="msg">拖动旋转 · 滚轮缩放 · 双击复位</div>
<canvas id="c"></canvas>
<script>
const cv=document.getElementById('c'), gl=cv.getContext('webgl',{antialias:true});
const st=document.getElementById('st');
function resize(){cv.width=innerWidth*devicePixelRatio;cv.height=innerHeight*devicePixelRatio;
 cv.style.width=innerWidth+'px';cv.style.height=innerHeight+'px';gl.viewport(0,0,cv.width,cv.height);}
addEventListener('resize',resize);resize();
const vs=`attribute vec3 p;attribute vec4 c;uniform mat4 mvp;uniform float size;
varying vec4 vc;void main(){gl_Position=mvp*vec4(p,1.0);gl_PointSize=size*devicePixelRatio;vc=c;}`;
const fs=`precision mediump float;varying vec4 vc;void main(){vec2 d=gl_PointCoord-0.5;
if(dot(d,d)>0.25)discard;gl_FragColor=vc;}`;
function sh(t,s){const o=gl.createShader(t);gl.shaderSource(o,s);gl.compileShader(o);
 if(!gl.getShaderParameter(o,gl.COMPILE_STATUS))throw gl.getShaderInfoLog(o);return o;}
const pr=gl.createProgram();gl.attachShader(pr,sh(gl.VERTEX_SHADER,vs));gl.attachShader(pr,sh(gl.FRAGMENT_SHADER,fs));
gl.linkProgram(pr);gl.useProgram(pr);
const ap=gl.getAttribLocation(pr,'p'),ac=gl.getAttribLocation(pr,'c'),um=gl.getUniformLocation(pr,'mvp'),us=gl.getUniformLocation(pr,'size');
const pb=gl.createBuffer(),cb=gl.createBuffer();
let n=0,yaw=0.8,pitch=0.55,dist=18,focus=[0,0,0],drag=null;
cv.addEventListener('pointerdown',e=>{drag={x:e.clientX,y:e.clientY};cv.setPointerCapture(e.pointerId);});
cv.addEventListener('pointerup',()=>drag=null);
cv.addEventListener('pointermove',e=>{if(!drag)return;yaw-=(e.clientX-drag.x)*0.006;
 pitch=Math.max(-1.45,Math.min(1.45,pitch+(e.clientY-drag.y)*0.006));drag={x:e.clientX,y:e.clientY};});
cv.addEventListener('wheel',e=>{dist*=Math.exp(e.deltaY*0.001);dist=Math.max(2,Math.min(120,dist));e.preventDefault();},{passive:false});
cv.addEventListener('dblclick',()=>{yaw=0.8;pitch=0.55;dist=18;});
function mul(a,b){const o=new Float32Array(16);for(let i=0;i<4;i++)for(let j=0;j<4;j++){let s=0;
 for(let k=0;k<4;k++)s+=a[k*4+j]*b[i*4+k];o[i*4+j]=s;}return o;}
function persp(fov,ar,near,far){const f=1/Math.tan(fov/2),o=new Float32Array(16);
 o[0]=f/ar;o[5]=f;o[10]=(far+near)/(near-far);o[11]=-1;o[14]=2*far*near/(near-far);return o;}
function look(e,c,u){const z=norm(sub(e,c)),x=norm(cross(u,z)),y=cross(z,x),o=new Float32Array(16);
 o[0]=x[0];o[1]=y[0];o[2]=z[0];o[4]=x[1];o[5]=y[1];o[6]=z[1];o[8]=x[2];o[9]=y[2];o[10]=z[2];
 o[12]=-dot(x,e);o[13]=-dot(y,e);o[14]=-dot(z,e);o[15]=1;return o;}
function sub(a,b){return [a[0]-b[0],a[1]-b[1],a[2]-b[2]];}
function dot(a,b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
function cross(a,b){return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];}
function norm(a){const l=Math.hypot(a[0],a[1],a[2])||1;return [a[0]/l,a[1]/l,a[2]/l];}
async function fetchCloud(){try{const r=await fetch('/cloud.bin',{cache:'no-store'});
 if(!r.ok)return;const b=await r.arrayBuffer();const count=b.byteLength/16;
 const f=new Float32Array(b,0,count*4),c=new Uint8Array(b,0,count*16);
 const pos=new Float32Array(count*3);for(let i=0;i<count;i++){pos[i*3]=f[i*4];pos[i*3+1]=f[i*4+1];pos[i*3+2]=f[i*4+2];}
 const col=new Uint8Array(count*4);for(let i=0;i<count;i++){col[i*4]=c[i*16+12];col[i*4+1]=c[i*16+13];col[i*4+2]=c[i*16+14];col[i*4+3]=255;}
 gl.bindBuffer(gl.ARRAY_BUFFER,pb);gl.bufferData(gl.ARRAY_BUFFER,pos,gl.STATIC_DRAW);
 gl.bindBuffer(gl.ARRAY_BUFFER,cb);gl.bufferData(gl.ARRAY_BUFFER,col,gl.STATIC_DRAW);
 n=count;
 const s=await (await fetch('/status',{cache:'no-store'})).json();
 st.textContent=`节点 ${s.nodes} · 分段 ${s.segments} · 点 ${s.points} · v${s.version}`;
}catch(e){st.textContent='等待建图数据…';}}
function draw(){const ar=cv.width/cv.height;const eye=[focus[0]+dist*Math.cos(pitch)*Math.sin(yaw),
 focus[1]+dist*Math.sin(pitch),focus[2]+dist*Math.cos(pitch)*Math.cos(yaw)];
 const mvp=mul(persp(1.0,ar,0.1,500),look(eye,focus,[0,1,0]));
 gl.clearColor(0.063,0.071,0.086,1);gl.clear(gl.COLOR_BUFFER_BIT);gl.useProgram(pr);
 gl.uniformMatrix4fv(um,false,mvp);gl.uniform1f(us,2.0);
 gl.bindBuffer(gl.ARRAY_BUFFER,pb);gl.enableVertexAttribArray(ap);gl.vertexAttribPointer(ap,3,gl.FLOAT,false,0,0);
 gl.bindBuffer(gl.ARRAY_BUFFER,cb);gl.enableVertexAttribArray(ac);gl.vertexAttribPointer(ac,4,gl.UNSIGNED_BYTE,true,0,0);
 if(n)gl.drawArrays(gl.POINTS,0,n);
 requestAnimationFrame(draw);}
fetchCloud();setInterval(fetchCloud,2000);draw();
</script></body></html>"""


class WebMap:
    """Colour the card's graph from live frames, served as one binary blob."""

    def __init__(self, *, voxel, max_points, stride, max_range, mount=None, log=print):
        self.voxel, self.max_points = voxel, max_points
        self.stride, self.max_range = stride, max_range
        self.mount = rigid(mount) if mount is not None else None
        self.log = log
        self.lock = threading.RLock()
        self.frames = OrderedDict()      # stamp -> {'color': bytes, 'depth': bytes}
        self.camera = None               # dict(K, shape, scale, rays, mount)
        self.node_clouds = {}            # (segment, id) -> (xyz body, rgb)
        self.pending_nodes = OrderedDict()   # (segment, id) -> stamp, retried once the camera is known
        self.graphs = {}                 # segment -> {id: 4x4}
        self.blob = b''
        self.version = 0
        self.status = dict(nodes=0, segments=0, points=0, version=0)

    # -- camera -----------------------------------------------------------
    def set_camera(self, K, shape, scale, mount=None):
        import numpy as np
        K = np.asarray(K, float).reshape(3, 3)
        h, w = shape
        vs, us = np.mgrid[0:h:self.stride, 0:w:self.stride]
        with self.lock:
            self.camera = dict(K=K, shape=(h, w), scale=float(scale), us=us, vs=vs,
                               rays=np.stack([(us-K[0, 2])/K[0, 0], (vs-K[1, 2])/K[1, 1]], -1),
                               mount=rigid(mount) if mount is not None else (self.mount if self.mount is not None else np.eye(4)))

    def observe_mount(self, msg):
        """Use the live mount unless a calibrated one was given."""
        if self.mount is not None:
            return
        try:
            matrix = json.loads(msg.data).get('matrix')
        except ValueError:
            return
        if isinstance(matrix, list) and len(matrix) == 4:
            self.mount = rigid(matrix)
            with self.lock:
                if self.camera is not None:
                    self.camera['mount'] = self.mount

    def remember(self, kind, stamp, data):
        with self.lock:
            self.frames.setdefault(stamp, {})[kind] = data
            while len(self.frames) > 200:
                self.frames.popitem(last=False)

    # -- building ---------------------------------------------------------
    def add_node(self, segment, node_id, stamp_ns):
        import zlib
        import cv2
        with self.lock:
            camera = self.camera
            if node_id <= 0 or (segment, node_id) in self.node_clouds:
                return
            if camera is None:
                self.pending_nodes[(segment, node_id)] = stamp_ns
                while len(self.pending_nodes) > 1000:
                    self.pending_nodes.popitem(last=False)
                return
            color = self._nearest('color', stamp_ns)
            depth = self._nearest('depth', stamp_ns)
            if color is None or depth is None:
                return
            try:
                raw = zlib.decompress(depth)
                h, w = camera['shape']
                z = np.frombuffer(raw, '<u2').reshape(h, w)[camera['vs'], camera['us']].astype(np.float32)
            except (zlib.error, ValueError):
                return
            image = cv2.imdecode(np.frombuffer(color, np.uint8), cv2.IMREAD_COLOR)
            if image is None or image.shape[:2] != camera['shape']:
                return
            z *= camera['scale']
            ok = (z > .2) & (z < self.max_range)
            if not ok.any():
                return
            rays, depth_values = camera['rays'][ok], z[ok]
            cam = np.column_stack([rays[:, 0]*depth_values, rays[:, 1]*depth_values, depth_values])
            body = cam @ camera['mount'][:3, :3].T + camera['mount'][:3, 3]
            bgr = image[camera['vs'], camera['us']][ok].astype(np.uint32)
            self.node_clouds[(segment, node_id)] = (body.astype(np.float32),
                                                    (bgr[:, 2] << 16) | (bgr[:, 1] << 8) | bgr[:, 0])

    def _nearest(self, kind, stamp_ns):
        best, best_dt = None, FRAME_SKEW_NS
        for stamp, frame in self.frames.items():
            if kind not in frame:
                continue
            dt = abs(stamp - stamp_ns)
            if dt <= best_dt:
                best, best_dt = frame[kind], dt
        return best

    def retry_pending(self):
        with self.lock:
            pending = list(self.pending_nodes.items())
            self.pending_nodes.clear()
        for (segment, node_id), stamp in pending:
            self.add_node(segment, node_id, stamp)

    def set_graph(self, segment, poses):
        with self.lock:
            self.graphs[segment] = poses
        self.rebuild()

    def rebuild(self):
        with self.lock:
            chunks, colors = [], []
            for segment, poses in self.graphs.items():
                for node_id, pose in poses.items():
                    cloud = self.node_clouds.get((segment, node_id))
                    if cloud is None:
                        continue
                    chunks.append(place(cloud[0], pose))
                    colors.append(cloud[1])
            if not chunks:
                return
            points = np.concatenate(chunks)
            rgb = np.concatenate(colors)
            points, rgb = voxel_downsample(points, rgb, self.voxel, self.max_points)
            self.blob = encode(points, rgb)
            self.version += 1
            self.status = dict(nodes=sum(len(p) for p in self.graphs.values()),
                               segments=len(self.graphs), points=int(len(points)),
                               version=self.version)
            self.log(f'[mapping-web] v{self.version}: {len(points)} points, '
                     f'{self.status["nodes"]} graph nodes, {len(self.graphs)} segments')


def build_http(state):
    class Handler(BaseHTTPRequestHandler):
        def _send(self, code, body, content_type):
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/':
                self._send(200, HTML.encode(), 'text/html; charset=utf-8')
            elif self.path == '/cloud.bin':
                with state.lock:
                    self._send(200, state.blob, 'application/octet-stream')
            elif self.path == '/status':
                with state.lock:
                    self._send(200, json.dumps(state.status).encode(), 'application/json')
            else:
                self._send(404, b'not found', 'text/plain')

        def log_message(self, *args):
            pass

    return Handler


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--port', type=int, default=8099)
    parser.add_argument('--voxel', type=float, default=.04)
    parser.add_argument('--max-points', type=int, default=250_000)
    parser.add_argument('--stride', type=int, default=4)
    parser.add_argument('--max-range', type=float, default=6.)
    parser.add_argument('--mount', help='calibrated mount JSON (corrected matrix)')
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage
    from std_msgs.msg import String
    from rtabmap_msgs.msg import Info, MapGraph

    mount = None
    if args.mount:
        mount = json.loads(open(args.mount).read())['corrected']
    state = WebMap(voxel=args.voxel, max_points=args.max_points, stride=args.stride,
                   max_range=args.max_range, mount=mount)
    rclpy.init()
    node = Node('mapping_web')
    scale = {'value': .001}
    seen = {'graph': set(), 'segments': set()}
    node.create_subscription(String, META_TOPIC, lambda m: scale.update(value=_scale(m)), qos_profile_sensor_data)
    node.create_subscription(String, MOUNT_TOPIC, state.observe_mount, qos_profile_sensor_data)

    def on_info(msg, segment):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        state.add_node(segment, int(msg.ref_id), stamp)

    def on_graph(msg, segment):
        poses = {}
        for node_id, pose in zip(msg.poses_id, msg.poses):
            if node_id > 0:
                poses[int(node_id)] = _pose_matrix(pose)
        state.set_graph(segment, poses)

    def discover():
        for name, types in node.get_topic_names_and_types():
            if name.endswith('/mapGraph') and 'rtabmap_msgs/msg/MapGraph' in types and name not in seen['graph']:
                seen['graph'].add(name)
                segment = name.rsplit('/', 1)[0]
                node.create_subscription(MapGraph, name, lambda m, s=segment: on_graph(m, s), qos_profile_sensor_data)
                node.create_subscription(Info, segment + '/info', lambda m, s=segment: on_info(m, s),
                                         qos_profile_sensor_data)
                node.get_logger().info(f'following {name}')

    node.create_subscription(CompressedImage, COLOR_TOPIC, lambda m: state.remember(
        'color', m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, bytes(m.data)), qos_profile_sensor_data)
    node.create_subscription(CompressedImage, DEPTH_TOPIC, lambda m: state.remember(
        'depth', m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, bytes(m.data)), qos_profile_sensor_data)

    pending_info = {}

    def _on_camera_info(msg):
        pending_info['K'] = np.asarray(msg.k, float).reshape(3, 3)
        pending_info['shape'] = (int(msg.height), int(msg.width))

    def camera_ready():
        if 'K' in pending_info:
            state.set_camera(pending_info['K'], pending_info['shape'], scale['value'])
            state.retry_pending()

    node.create_subscription(CameraInfo, INFO_TOPIC, _on_camera_info, qos_profile_sensor_data)

    server = ThreadingHTTPServer(('0.0.0.0', args.port), build_http(state))
    threading.Thread(target=server.serve_forever, name='mapping-web-http', daemon=True).start()
    node.get_logger().info(f'mapping viewer on http://0.0.0.0:{args.port}/')
    node.create_timer(2., discover)
    node.create_timer(1., camera_ready)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def _pose_matrix(pose):
    q, p = pose.orientation, pose.position
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                 [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                 [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    m[:3, 3] = p.x, p.y, p.z
    return m


def _scale(msg):
    try:
        value = json.loads(msg.data).get('depth_scale')
    except ValueError:
        return .001
    return float(value) if isinstance(value, (int, float)) and 0 < value < 1 else .001


if __name__ == '__main__':
    main()
