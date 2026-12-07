#!/usr/bin/env python3
"""宿主机：8781 看实时检测 + 定位坐标与误差对比，浏览器里用 WASD/QE 遥控。"""
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

VR_ID = os.environ.get('HYWK_VIRTUAL_ROBOT', '67qsi')
WS = Path(f'/home/ibiruai/.VirtualRobots/{VR_ID}/workspace')
CMD = WS / 'teleop_cmd.txt'
POSE_TXT = WS / 'hywk-studio-pose.txt'
LOGS_DIR = WS / 'hywk' / 'logs'

_cache_lock = threading.Lock()
_last_gt = None

HTML = """<!doctype html><html><head><meta charset="utf-8">
<title>K1 实时检测 + 定位误差 + 遥控</title>
<style>
*{box-sizing:border-box}
body{background:#111;color:#eee;font-family:system-ui,-apple-system,sans-serif;margin:14px}
.wrap{display:flex;flex-wrap:wrap;gap:16px;align-items:flex-start}
.left{flex:1 1 640px;min-width:340px}
.right{flex:0 1 480px;min-width:340px;background:#1a1c20;border:1px solid #333;border-radius:8px;padding:12px}
img{max-width:100%;border:1px solid #444;border-radius:4px;display:block}
#s{margin:0 0 8px 0;font-size:16px;color:#ddd}
.ctrl{margin-top:8px}
.key{display:inline-block;margin:3px;padding:9px 14px;background:#2b2f36;border:1px solid #555;border-radius:6px;cursor:pointer;user-select:none}
.key:active{background:#06c}
.hdr{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:8px;flex-wrap:wrap}
.hdr h3{margin:0;font-size:16px}
.badge{display:inline-block;padding:2px 7px;border-radius:4px;font-size:12px;font-weight:600}
.live{background:#164e2b;color:#6ee7a0;border:1px solid #2a7f49}
.stale{background:#473815;color:#f5c55a;border:1px solid #7d6221}
.off{background:#3a1c1c;color:#f28b82;border:1px solid #722f2f}
.pass{background:#164e2b;color:#6ee7a0}
.fail{background:#5a1f1f;color:#ff8a80}
canvas{width:100%;height:auto;background:#163d1e;border:1px solid #3c5d43;border-radius:6px;display:block;margin-bottom:10px}
table{width:100%;border-collapse:collapse;font-size:13px;font-variant-numeric:tabular-nums}
th,td{padding:6px 6px;border-bottom:1px solid #2d3138;text-align:left;vertical-align:top}
th{color:#9aa4b2;font-weight:600;width:118px}
.mono{font-family:ui-monospace,SFMono-Regular,Menlo,monospace}
.sub{color:#9aa4b2;font-size:12px}
.err-val{font-weight:700;font-size:14px}
.ok{color:#6ee7a0}.warn{color:#f5c55a}.bad{color:#ff7b72}
.stats-box{margin-top:10px;padding:8px 10px;background:#14161a;border:1px solid #2d3138;border-radius:6px;font-size:12px;line-height:1.6}
.stats-top{display:flex;justify-content:space-between;align-items:center;gap:8px;margin-bottom:4px;flex-wrap:wrap}
button.btn{background:#2b2f36;color:#eee;border:1px solid #555;border-radius:4px;padding:3px 9px;cursor:pointer;font-size:12px}
button.btn:hover{background:#3a404a}
.legend{display:flex;gap:12px;font-size:12px;color:#bbb;margin:-4px 0 8px 0;flex-wrap:wrap}
.dot{display:inline-block;width:9px;height:9px;border-radius:50%;margin-right:4px;vertical-align:middle}
</style></head><body>
<div class="wrap">
  <div class="left">
    <div id="s">等待 live.jpg ...</div>
    <img id="v" src="/live.jpg" width="100%">
    <div class="ctrl">
      <span class="key" data-k="w">W 前</span><span class="key" data-k="s">S 后</span>
      <span class="key" data-k="a">A 左</span><span class="key" data-k="d">D 右</span>
      <span class="key" data-k="q">Q 左转</span><span class="key" data-k="e">E 右转</span>
      <span class="key" data-k=" ">停</span>
    </div>
    <p class="sub">绿框=仿真视觉真值，彩框=模型检测 · 键盘 WASD/QE 控制，松键自动停</p>
  </div>

  <div class="right">
    <div class="hdr">
      <h3>实时定位与误差</h3>
      <div id="loc-status"><span class="badge off">等待数据</span></div>
    </div>
    <canvas id="field" width="450" height="300"></canvas>
    <div class="legend">
      <span><span class="dot" style="background:#34d399"></span>实际位置/球 (GT)</span>
      <span><span class="dot" style="background:#38bdf8"></span>自己估计位置</span>
      <span><span class="dot" style="background:#fb7185"></span>自己估计球</span>
    </div>
    <table>
      <tr><th>自己的坐标</th><td class="mono" id="est-r">-</td></tr>
      <tr><th>实际坐标</th><td class="mono" id="gt-r">-</td></tr>
      <tr><th>自定位误差</th><td class="mono" id="err-r">-</td></tr>
      <tr><th>球的坐标</th><td class="mono" id="est-b">-</td></tr>
      <tr><th>实际球坐标</th><td class="mono" id="gt-b">-</td></tr>
      <tr><th>球定位误差</th><td class="mono" id="err-b">-</td></tr>
    </table>
    <div class="stats-box">
      <div class="stats-top">
        <strong>在线累计误差（去重帧）</strong>
        <label style="cursor:pointer"><input type="checkbox" id="ball-near" checked> 仅统计 &lt; 3m 球</label>
        <button class="btn" id="reset-stats">清零统计</button>
      </div>
      <div class="mono" id="stats-self">自定位: 暂无实时样本</div>
      <div class="mono" id="stats-ball">球定位: 暂无实时样本</div>
    </div>
  </div>
</div>

<script>
const img=document.getElementById('v'), s=document.getElementById('s');
const map={w:[0.25,0,0],s:[-0.25,0,0],a:[0,0.2,0],d:[0,-0.2,0],
           q:[0,0,0.4],e:[0,0,-0.4],' ':[0,0,0]};
function send(k){const v=map[k]||[0,0,0];fetch(`/cmd?vx=${v[0]}&vy=${v[1]}&wz=${v[2]}`);}
document.addEventListener('keydown',e=>{const k=e.key.toLowerCase();if(k in map){e.preventDefault();send(k);}});
document.addEventListener('keyup',e=>{if(e.key in map||e.key.toLowerCase() in map){fetch('/cmd?vx=0&vy=0&wz=0');}});
document.querySelectorAll('.key').forEach(el=>{
  const k=el.dataset.k;
  el.addEventListener('mousedown',()=>send(k));
  el.addEventListener('mouseup',()=>fetch('/cmd?vx=0&vy=0&wz=0'));
  el.addEventListener('mouseleave',()=>fetch('/cmd?vx=0&vy=0&wz=0'));
});

const selfErrs=[], ballErrs=[];
let lastSampleKey=null;
document.getElementById('reset-stats').onclick=()=>{selfErrs.length=0;ballErrs.length=0;lastSampleKey=null;renderStats();};

function fmt(v,d=3){return (v===null||v===undefined||Number.isNaN(v))?'-':Number(v).toFixed(d);}
function fmtYaw(r){if(r===null||r===undefined)return '-';const deg=r*180/Math.PI;return `${r.toFixed(3)} rad (${deg.toFixed(1)}°)`; }
function pct(arr,q){if(!arr.length)return NaN;const a=[...arr].sort((x,y)=>x-y);return a[Math.min(a.length-1,Math.max(0,Math.round((a.length-1)*q)))];}
function summary(arr,limit){
  if(!arr.length)return '暂无实时样本';
  const mean=arr.reduce((a,b)=>a+b,0)/arr.length;
  const p90=pct(arr,0.9), mx=Math.max(...arr);
  const ok=p90<limit;
  return `n=${arr.length}  mean=${mean.toFixed(3)}m  p90=${p90.toFixed(3)}m  max=${mx.toFixed(3)}m  `+
         `<span class="badge ${ok?'pass':'fail'}">${ok?'PASS':'FAIL'} (&lt;${limit}m)</span>`;
}
function renderStats(){
  document.getElementById('stats-self').innerHTML='自定位: '+summary(selfErrs,0.5);
  document.getElementById('stats-ball').innerHTML='球定位: '+summary(ballErrs,0.3);
}

const canvas=document.getElementById('field'), ctx=canvas.getContext('2d');
function toPx(x,y){return [(x+7.5)/15.0*canvas.width,(5.0-y)/10.0*canvas.height];}
function drawRobot(x,y,yaw,color){
  if(x===null||y===null)return;
  const [px,py]=toPx(x,y);
  ctx.save();
  ctx.translate(px,py);
  ctx.beginPath();ctx.arc(0,0,7,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();
  ctx.strokeStyle='#111';ctx.lineWidth=1.5;ctx.stroke();
  if(yaw!==null&&yaw!==undefined){
    const dx=Math.cos(yaw)*16, dy=-Math.sin(yaw)*16;
    ctx.beginPath();ctx.moveTo(0,0);ctx.lineTo(dx,dy);ctx.strokeStyle=color;ctx.lineWidth=2.5;ctx.stroke();
  }
  ctx.restore();
}
function drawBall(x,y,color){
  if(x===null||y===null)return;
  const [px,py]=toPx(x,y);
  ctx.beginPath();ctx.arc(px,py,5,0,Math.PI*2);ctx.fillStyle=color;ctx.fill();
  ctx.strokeStyle='#111';ctx.lineWidth=1.2;ctx.stroke();
}
function drawLineField(x1,y1,x2,y2){
  const [a,b]=toPx(x1,y1), [c,d]=toPx(x2,y2);
  ctx.beginPath();ctx.moveTo(a,b);ctx.lineTo(c,d);ctx.stroke();
}
function drawField(d){
  ctx.clearRect(0,0,canvas.width,canvas.height);
  ctx.strokeStyle='rgba(255,255,255,0.6)';ctx.lineWidth=1.5;
  const [x0,y0]=toPx(-7,4.5),[x1,y1]=toPx(7,-4.5);
  ctx.strokeRect(x0,y0,x1-x0,y1-y0);
  drawLineField(0,-4.5,0,4.5);
  const [cx,cy]=toPx(0,0);
  const cr=1.5/15.0*canvas.width;
  ctx.beginPath();ctx.arc(cx,cy,cr,0,Math.PI*2);ctx.stroke();
  // Penalty areas (approx 14x9 adult field)
  let [px1,py1]=toPx(-7,2.5),[px2,py2]=toPx(-5,-2.5);ctx.strokeRect(px1,py1,px2-px1,py2-py1);
  [px1,py1]=toPx(5,2.5);[px2,py2]=toPx(7,-2.5);ctx.strokeRect(px1,py1,px2-px1,py2-py1);
  if(d.gt_robot&&d.est_robot){
    ctx.save();ctx.setLineDash([4,3]);ctx.strokeStyle='#facc15';ctx.lineWidth=1.5;
    drawLineField(d.gt_robot[0],d.gt_robot[1],d.est_robot[0],d.est_robot[1]);ctx.restore();
  }
  if(d.gt_ball&&d.est_ball){
    ctx.save();ctx.setLineDash([4,3]);ctx.strokeStyle='#fb923c';ctx.lineWidth=1.5;
    drawLineField(d.gt_ball[0],d.gt_ball[1],d.est_ball[0],d.est_ball[1]);ctx.restore();
  }
  if(d.gt_robot)drawRobot(d.gt_robot[0],d.gt_robot[1],d.gt_robot[2],'#34d399');
  if(d.est_robot)drawRobot(d.est_robot[0],d.est_robot[1],d.est_robot[2],'#38bdf8');
  if(d.gt_ball)drawBall(d.gt_ball[0],d.gt_ball[1],'#34d399');
  if(d.est_ball)drawBall(d.est_ball[0],d.est_ball[1],'#fb7185');
}

function errClass(val,limit){
  if(val===null||val===undefined)return '';
  if(val<limit)return 'ok';
  if(val<limit*1.5)return 'warn';
  return 'bad';
}

setInterval(async()=>{
  img.src='/live.jpg?t='+Date.now();
  try{
    const r=await fetch('/live.json?t='+Date.now());
    if(r.ok){
      const j=await r.json();
      if('fps' in j) s.textContent='FPS '+j.fps+'  真值 '+j.gt+' 框  模型 '+JSON.stringify(j.counts);
      else s.textContent='视觉叠加未运行（仅定位监控中）';
    }
  }catch(e){}
  try{
    const r=await fetch('/loc.json?t='+Date.now());
    if(!r.ok)return;
    const d=await r.json();
    const tCls=d.trace_live?'live':(d.trace_file?'stale':'off');
    const gCls=d.gt_live?'live':(d.gt_robot?'stale':'off');
    const tTxt=d.trace_live?`定位 LIVE (f=${d.trace_frame})`:(d.trace_file?`定位 历史 (${d.trace_file})`:'定位 未运行');
    const gTxt=d.gt_live?'真值 LIVE':(d.gt_robot?'真值 历史':'真值 无数据');
    document.getElementById('loc-status').innerHTML=
      `<span class="badge ${tCls}">${tTxt}</span> <span class="badge ${gCls}">${gTxt}</span>`;

    document.getElementById('est-r').innerHTML=d.est_robot
      ?`(${fmt(d.est_robot[0])}, ${fmt(d.est_robot[1])}) m<br><span class="sub">yaw: ${fmtYaw(d.est_robot[2])}</span>`
      :'<span class="sub">无定位数据（需运行 fw_salvador）</span>';
    document.getElementById('gt-r').innerHTML=d.gt_robot
      ?`(${fmt(d.gt_robot[0])}, ${fmt(d.gt_robot[1])}) m<br><span class="sub">yaw: ${fmtYaw(d.gt_robot[2])}</span>`
      :'<span class="sub">无真值数据</span>';
    document.getElementById('err-r').innerHTML=(d.self_err!==null&&d.self_err!==undefined)
      ?`<span class="err-val ${errClass(d.self_err,0.5)}">${d.self_err.toFixed(3)} m</span> `+
       `<span class="sub">(Δx=${d.self_dx>=0?'+':''}${d.self_dx.toFixed(3)}, Δy=${d.self_dy>=0?'+':''}${d.self_dy.toFixed(3)}`+
       (d.self_dyaw_deg!==null?`, Δyaw=${d.self_dyaw_deg>=0?'+':''}${d.self_dyaw_deg.toFixed(1)}°`:'')+')</span>'
      :'-';

    document.getElementById('est-b').innerHTML=d.est_ball
      ?`(${fmt(d.est_ball[0])}, ${fmt(d.est_ball[1])}) m`+
       (d.est_ball_rel?`<br><span class="sub">rel: (${fmt(d.est_ball_rel[0])}, ${fmt(d.est_ball_rel[1])}) m</span>`:'')
      :'<span class="sub">未检测到球</span>';
    document.getElementById('gt-b').innerHTML=d.gt_ball
      ?`(${fmt(d.gt_ball[0])}, ${fmt(d.gt_ball[1])}) m`+
       (d.gt_ball_dist!==null?`<br><span class="sub">距真值人: ${d.gt_ball_dist.toFixed(2)} m</span>`:'')
      :'<span class="sub">无真值球数据</span>';
    document.getElementById('err-b').innerHTML=(d.ball_err!==null&&d.ball_err!==undefined)
      ?`<span class="err-val ${errClass(d.ball_err,0.3)}">${d.ball_err.toFixed(3)} m</span> `+
       `<span class="sub">(Δx=${d.ball_dx>=0?'+':''}${d.ball_dx.toFixed(3)}, Δy=${d.ball_dy>=0?'+':''}${d.ball_dy.toFixed(3)})</span>`
      :'-';

    if(d.trace_live&&d.gt_live){
      const key=`${d.trace_file}:${d.trace_frame}:${d.trace_t_us}`;
      if(key!==lastSampleKey){
        lastSampleKey=key;
        if(d.self_err!==null&&d.est_robot&&(Math.abs(d.est_robot[0])+Math.abs(d.est_robot[1])>1e-4)){
          selfErrs.push(d.self_err);
        }
        const nearOnly=document.getElementById('ball-near').checked;
        if(d.ball_err!==null&&(!nearOnly||(d.gt_ball_dist!==null&&d.gt_ball_dist<3.0))){
          ballErrs.push(d.ball_err);
        }
        renderStats();
      }
    }
    drawField(d);
  }catch(e){}
},200);
</script></body></html>"""


def _norm_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _read_last_json_line(path: Path, key: str):
    if not path.is_file():
        return None
    try:
        size = path.stat().st_size
        if size <= 0:
            return None
        with path.open('rb') as f:
            if size > 8192:
                f.seek(size - 8192)
            chunk = f.read().decode('utf-8', errors='ignore')
    except OSError:
        return None
    for line in reversed(chunk.splitlines()):
        line = line.strip()
        if not line:
            continue
        try:
            obj = json.loads(line.replace(':nan', ':NaN').replace(',nan', ',NaN'))
        except json.JSONDecodeError:
            continue
        if key in obj:
            return obj
    return None


def _read_gt():
    global _last_gt
    now = time.time()
    if POSE_TXT.is_file():
        try:
            st = POSE_TXT.stat()
            txt = POSE_TXT.read_text(encoding='ascii', errors='ignore').strip()
            parts = txt.split()
            if len(parts) >= 5:
                bx, by, rx, ry, yaw = (float(x) for x in parts[:5])
                if all(math.isfinite(v) for v in (bx, by, rx, ry, yaw)):
                    gt = {
                        'gt_robot': [rx, ry, yaw],
                        'gt_ball': [bx, by],
                        'gt_live': (now - st.st_mtime) <= 2.5,
                        'gt_age_ms': round((now - st.st_mtime) * 1000.0, 1),
                    }
                    with _cache_lock:
                        _last_gt = gt
                    return gt
        except (OSError, ValueError):
            pass
    with _cache_lock:
        if _last_gt is not None and POSE_TXT.is_file():
            try:
                st = POSE_TXT.stat()
                cached = dict(_last_gt)
                cached['gt_live'] = (now - st.st_mtime) <= 2.5
                cached['gt_age_ms'] = round((now - st.st_mtime) * 1000.0, 1)
                return cached
            except OSError:
                pass
    if LOGS_DIR.is_dir():
        truths = sorted(
            [p for p in LOGS_DIR.glob('truth*.jsonl') if p.stat().st_size > 0],
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        )
        for p in truths:
            rec = _read_last_json_line(p, 'robot')
            if rec:
                age = now - p.stat().st_mtime
                return {
                    'gt_robot': [rec['robot'][0], rec['robot'][1], None],
                    'gt_ball': rec.get('ball'),
                    'gt_live': age <= 2.5,
                    'gt_age_ms': round(age * 1000.0, 1),
                }
    return {'gt_robot': None, 'gt_ball': None, 'gt_live': False, 'gt_age_ms': None}


def _finite_list(vals):
    if not isinstance(vals, (list, tuple)):
        return None
    out = []
    for v in vals:
        if v is None:
            return None
        fv = float(v)
        if not math.isfinite(fv):
            return None
        out.append(fv)
    return out


def _read_trace():
    if not LOGS_DIR.is_dir():
        return None
    traces = sorted(
        [p for p in LOGS_DIR.glob('*.jsonl')
         if 'trace' in p.name and p.stat().st_size > 0],
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    now = time.time()
    for p in traces:
        rec = _read_last_json_line(p, 'robot')
        if rec:
            age = now - p.stat().st_mtime
            return {
                'est_robot': _finite_list(rec.get('robot')),
                'est_ball': _finite_list(rec.get('ball')),
                'est_ball_rel': _finite_list(rec.get('ball_rel')),
                'trace_frame': rec.get('frame'),
                'trace_t_us': rec.get('t_us'),
                'trace_file': p.name,
                'trace_live': age <= 2.5,
                'trace_age_ms': round(age * 1000.0, 1),
            }
    return None


def build_loc_payload():
    gt = _read_gt()
    tr = _read_trace() or {
        'est_robot': None, 'est_ball': None, 'est_ball_rel': None,
        'trace_frame': None, 'trace_t_us': None, 'trace_file': None,
        'trace_live': False, 'trace_age_ms': None,
    }
    out = {**gt, **tr}
    est_r, gt_r = out['est_robot'], out['gt_robot']
    if est_r and gt_r and len(est_r) >= 2 and len(gt_r) >= 2:
        dx = est_r[0] - gt_r[0]
        dy = est_r[1] - gt_r[1]
        out['self_dx'] = dx
        out['self_dy'] = dy
        out['self_err'] = math.hypot(dx, dy)
        if len(est_r) >= 3 and len(gt_r) >= 3 and gt_r[2] is not None:
            dyaw = _norm_angle(est_r[2] - gt_r[2])
            out['self_dyaw_rad'] = dyaw
            out['self_dyaw_deg'] = math.degrees(dyaw)
        else:
            out['self_dyaw_rad'] = None
            out['self_dyaw_deg'] = None
    else:
        out['self_dx'] = out['self_dy'] = out['self_err'] = None
        out['self_dyaw_rad'] = out['self_dyaw_deg'] = None

    est_b, gt_b = out['est_ball'], out['gt_ball']
    if gt_r and gt_b:
        out['gt_ball_dist'] = math.hypot(gt_b[0] - gt_r[0], gt_b[1] - gt_r[1])
    else:
        out['gt_ball_dist'] = None

    if est_b and gt_b and est_b[0] is not None and est_b[1] is not None:
        bdx = est_b[0] - gt_b[0]
        bdy = est_b[1] - gt_b[1]
        out['ball_dx'] = bdx
        out['ball_dy'] = bdy
        out['ball_err'] = math.hypot(bdx, bdy)
    else:
        out['ball_dx'] = out['ball_dy'] = out['ball_err'] = None
    return out


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send_json(self, obj):
        body = json.dumps(obj, allow_nan=False).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        path = u.path
        if path == '/':
            body = HTML.encode()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path == '/cmd':
            q = parse_qs(u.query)
            vx = q.get('vx', ['0'])[0]
            vy = q.get('vy', ['0'])[0]
            wz = q.get('wz', ['0'])[0]
            CMD.write_text(f'{time.time():.3f} {vx} {vy} {wz}\n')
            self.send_response(200)
            self.send_header('Content-Length', '2')
            self.end_headers()
            self.wfile.write(b'ok')
            return
        if path == '/loc.json':
            self._send_json(build_loc_payload())
            return
        if path == '/live.json':
            f = WS / 'live.json'
            if not f.is_file():
                self._send_json({})
                return
            body = f.read_bytes()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if path == '/live.jpg':
            f = WS / 'live.jpg'
            if not f.is_file():
                self.send_error(404)
                return
            body = f.read_bytes()
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_error(404)


if __name__ == '__main__':
    print('http://127.0.0.1:8781', flush=True)
    ThreadingHTTPServer(('0.0.0.0', 8781), H).serve_forever()
