"""走行のアニメーション（ブラウザーで見る HTML）を作る。

runs/<シナリオ>/ の traj.csv・events.jsonl・serial.log・params.txt を 1 つの HTML に埋め込む。
外部のファイルやネットにはつながないので、HTML 1 個を班員に渡せば同じものが見られる。
"""
import csv
import json

from . import paths

_INT_COLS = ("target", "lead_side", "pf1", "pf2", "pb1", "pb2", "alarm", "judge_score")
_FLOAT_COLS = ("x", "y", "h", "ex", "ey", "eh", "servoF_deg", "servoB_deg")


def _read_params(path):
    out = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            out[k] = v
    return out


def _load(run_dir):
    p = _read_params(run_dir / "params.txt")
    states, cols = [], {c: [] for c in ("t",) + _FLOAT_COLS + _INT_COLS + ("s",)}
    with open(run_dir / "traj.csv", encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            cols["t"].append(int(row["t_ms"]))
            for c in _FLOAT_COLS:
                cols[c].append(round(float(row[c]), 2))
            for c in _INT_COLS:
                cols[c].append(int(row[c]))
            st = row["state"]
            if st not in states:
                states.append(st)
            cols["s"].append(states.index(st))
    events = []
    with open(run_dir / "events.jsonl", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if line:
                ev = json.loads(line)
                if ev["type"] != "state":
                    events.append(ev)
    serial = []
    with open(run_dir / "serial.log", encoding="utf-8", errors="replace") as f:
        for line in f:
            t, _, text = line.rstrip("\n").partition("\t")
            if text.startswith("#") or not serial or serial[-1][1] != text:
                serial.append([int(float(t)), text])
    summary = json.loads((run_dir / "summary.json").read_text(encoding="utf-8"))

    def floats(key):
        return [float(v) for v in p[key].split(",")]

    # 距離センサの並び（設定 sonar.sensors）
    sensors = []
    i = 0
    while f"sonar.sensors.{i}.name" in p:
        sensors.append({
            "name": p[f"sonar.sensors.{i}.name"],
            "forward": float(p[f"sonar.sensors.{i}.forward_cm"]),
            "right": float(p[f"sonar.sensors.{i}.right_cm"]),
            "dir": float(p[f"sonar.sensors.{i}.dir_deg"]),
            "servo": p[f"sonar.sensors.{i}.servo"],
        })
        i += 1

    # フォトセンサの並び（idx 0:PF1 1:PF2 2:PB1 3:PB2）
    photos = []
    i = 0
    while f"photo.sensors.{i}.name" in p:
        photos.append({
            "name": p[f"photo.sensors.{i}.name"],
            "forward": float(p[f"photo.sensors.{i}.forward_cm"]),
            "right": float(p[f"photo.sensors.{i}.right_cm"]),
        })
        i += 1

    return {
        "name": run_dir.name,
        "traj": cols,
        "states": states,
        "events": events,
        "serial": serial,
        "summary": {
            k: summary.get(k)
            for k in ("judge_score", "firmware_score", "termination", "n_completions")
        },
        "geom": {
            "fieldW": float(p["field.w"]),
            "fieldH": float(p["field.h"]),
            "canX": floats("cans.x"),
            "canY": floats("cans.y"),
            "canR": float(p["robot.can_r_cm"]),
            "circleR": float(p["robot.circle_r_cm"]),
            "bodyF": float(p["robot.front_cm"]),
            "bodyR": float(p["robot.rear_cm"]),
            "bodyW": float(p["robot.body_width_cm"]),
            "tireL": float(p["robot.tire_len_cm"]),
            "tireW": float(p["robot.tire_width_cm"]),
            "tireC": float(p["robot.tire_center_cm"]),
            "photos": photos,
            "beam": float(p["sonar.beam_half_deg"]),
            "dirF": float(p["sonar.dir_F"]),
            "dirB": float(p["sonar.dir_B"]),
            "sensors": sensors,
            # 当たり判定に足した箱（無ければ空）
            "boxes": _extra_boxes(p),
        },
    }


def _extra_boxes(p):
    out, i = [], 0
    while f"robot.extra_boxes.{i}.forward_cm" in p:
        out.append({
            "forward": float(p[f"robot.extra_boxes.{i}.forward_cm"]),
            "right": float(p[f"robot.extra_boxes.{i}.right_cm"]),
            "len": float(p[f"robot.extra_boxes.{i}.len_cm"]),
            "wid": float(p[f"robot.extra_boxes.{i}.wid_cm"]),
            "ang": float(p[f"robot.extra_boxes.{i}.ang_deg"]),
        })
        i += 1
    return out


def generate(names=None, out=None):
    """runs/ の実行（names を渡せばそのシナリオだけ）を 1 つの HTML にまとめて書き、そのパスを返す。

    out を省くと runs/viewer.html に書く。
    """
    if names is None:
        run_dirs = sorted(d for d in paths.RUNS.iterdir() if (d / "traj.csv").exists())
    else:
        run_dirs = [paths.RUNS / n for n in names]
    if not run_dirs:
        raise FileNotFoundError("runs/ に実行結果がない。先に python run.py basic を実行する")
    data = [_load(d) for d in run_dirs]
    html = _TEMPLATE.replace("__DATA__", json.dumps(data, ensure_ascii=False, separators=(",", ":")))
    out = out or paths.RUNS / "viewer.html"
    out.write_text(html, encoding="utf-8")
    return out


_TEMPLATE = r"""<!DOCTYPE html>
<html lang="ja">
<head>
<meta charset="utf-8">
<title>F3 探索ロボット シミュレーション再生</title>
<style>
  :root { --bg:#14171c; --panel:#1d2229; --fg:#e6e9ee; --muted:#8b95a3; --accent:#4aa3ff; }
  * { box-sizing:border-box; }
  body { margin:0; background:var(--bg); color:var(--fg); font:14px/1.5 "Yu Gothic UI","Meiryo",sans-serif; }
  header { display:flex; flex-wrap:wrap; gap:12px; align-items:center; padding:10px 16px; background:var(--panel); }
  header h1 { font-size:16px; margin:0 12px 0 0; }
  select, button { background:#2a313b; color:var(--fg); border:1px solid #3a4350; border-radius:6px; padding:5px 10px; font:inherit; cursor:pointer; }
  button:hover, select:hover { border-color:var(--accent); }
  button.on { background:var(--accent); color:#06101c; border-color:var(--accent); }
  main { display:grid; grid-template-columns:minmax(0,1fr) 340px; gap:12px; padding:12px 16px; }
  #stage { background:#0f1216; border-radius:8px; position:relative; }
  canvas { display:block; width:100%; }
  aside { display:flex; flex-direction:column; gap:12px; min-width:0; }
  .card { background:var(--panel); border-radius:8px; padding:10px 12px; }
  .card h2 { font-size:12px; color:var(--muted); margin:0 0 6px; font-weight:normal; }
  .big { font-size:28px; font-weight:bold; font-variant-numeric:tabular-nums; }
  .kv { display:grid; grid-template-columns:auto 1fr; gap:2px 10px; font-variant-numeric:tabular-nums; }
  .kv span:nth-child(odd) { color:var(--muted); }
  #state { font-size:20px; font-weight:bold; }
  #alarm { display:inline-block; padding:1px 8px; border-radius:10px; margin-left:6px; font-size:12px; }
  #log { font:12px/1.45 Consolas,monospace; height:260px; overflow:auto; white-space:pre; color:#c8d0da; }
  #log .ev { color:#ffcf5a; }
  #timeline { padding:0 16px 14px; }
  #bar { position:relative; height:34px; }
  #bar canvas { position:absolute; inset:0; width:100%; height:100%; cursor:pointer; }
  .legend { color:var(--muted); font-size:12px; padding:0 16px 14px; }
  .legend b { display:inline-block; width:10px; height:10px; border-radius:2px; margin:0 3px 0 10px; vertical-align:-1px; }
  @media (max-width:1100px) { main { grid-template-columns:1fr; } }
</style>
</head>
<body>
<header>
  <h1>F3 探索ロボット 再生</h1>
  <label>シナリオ <select id="sel"></select></label>
  <button id="play">▶ 再生</button>
  <button id="back">◀ 1秒</button>
  <button id="fwd">1秒 ▶</button>
  <span>速さ</span>
  <span id="speeds"></span>
  <label><input type="checkbox" id="ghost" checked> 推定位置</label>
  <label><input type="checkbox" id="beamChk" checked> 超音波</label>
  <label><input type="checkbox" id="follow"> 拡大して追う</label>
</header>
<div id="timeline"><div id="bar"><canvas id="barc"></canvas></div></div>
<main>
  <div id="stage"><canvas id="cv"></canvas></div>
  <aside>
    <div class="card">
      <h2>時刻 / 得点（審判）</h2>
      <div><span class="big" id="time">0.0</span> 秒 &nbsp; <span class="big" id="score">0</span> 点</div>
      <div id="result" style="color:var(--muted)"></div>
    </div>
    <div class="card">
      <h2>ファームウェアの状態</h2>
      <div><span id="state">-</span><span id="alarm"></span></div>
      <div class="kv">
        <span>狙う缶</span><span id="target"></span>
        <span>先頭</span><span id="lead"></span>
        <span>真の位置</span><span id="pose"></span>
        <span>推定位置</span><span id="epose"></span>
        <span>ずれ</span><span id="err"></span>
        <span>フォト F1 F2 B1 B2</span><span id="photo"></span>
        <span>サーボ 前 / 後</span><span id="servo"></span>
      </div>
    </div>
    <div class="card">
      <h2>シリアル出力とイベント（いまの時刻まで）</h2>
      <div id="log"></div>
    </div>
  </aside>
</main>
<div class="legend">
  <b style="background:#e8eef6"></b>真の車体 <b style="background:transparent;border:1px dashed #4aa3ff"></b>推定の車体
  <b style="background:#ff5a5a"></b>真の軌跡 <b style="background:#4aa3ff"></b>推定の軌跡
  <b style="background:#ffcf5a"></b>完了成立 <b style="background:#ff4fd8"></b>衝突 <b style="background:#ff8a00"></b>境界踏み
  ／ キー: Space 再生・停止、← → 1秒、[ ] 速さ
</div>
<script>
const RUNS = __DATA__;
const STATE_COLORS = {WAIT:"#59606b",GOTO_TURN:"#7a6cff",GOTO_DRIVE:"#4aa3ff",FACE:"#2bc4c4",REAR_SCAN:"#c77dff",
  FRONT_SCAN:"#3ccf7a",FRONT_CHECK:"#2f9e5b",FRONT_WIDE:"#9be15d",ALIGN:"#e0d24a",APPROACH:"#ff9f43",COMPLETE:"#ffcf5a",
  BACKOFF:"#ff6b81",ESCAPE:"#ff3b3b",RECOVER:"#ff00aa",END:"#333"};
const SPEEDS = [0.5,1,2,4,8,16];
const $ = id => document.getElementById(id);
const cv = $("cv"), ctx = cv.getContext("2d"), barc = $("barc"), bctx = barc.getContext("2d");
let run, n, idx = 0, playing = false, speed = 4, simT = 0, lastWall = 0;

const sel = $("sel");
RUNS.forEach((r,i) => { const o = document.createElement("option"); o.value = i;
  o.textContent = `${r.name}（${r.summary.judge_score}点, ${r.summary.termination}）`; sel.appendChild(o); });
SPEEDS.forEach(s => { const b = document.createElement("button"); b.textContent = s + "×"; b.dataset.s = s;
  b.onclick = () => setSpeed(s); $("speeds").appendChild(b); });

function setSpeed(s){ speed = s; document.querySelectorAll("#speeds button").forEach(b => b.classList.toggle("on", +b.dataset.s === s)); }
function loadRun(i){
  run = RUNS[i]; n = run.traj.t.length; simT = 0; idx = 0;
  run.removedAt = {}; run.events.filter(e => e.type === "collision").forEach(e => run.removedAt[e.can] = e.t_ms);
  drawBar(); render();
}
sel.onchange = () => loadRun(+sel.value);

function indexAt(t){ let lo = 0, hi = n - 1; while (lo < hi){ const m = (lo + hi + 1) >> 1; if (run.traj.t[m] <= t) lo = m; else hi = m - 1; } return lo; }
function tEnd(){ return run.traj.t[n-1]; }

// ---- 描画 ----
let S = 5, OX = 20, OY = 20, view = null;
function resize(){
  const w = $("stage").clientWidth, g = run.geom, h = Math.round(w * (g.fieldH + 20) / (g.fieldW + 20));
  const dpr = window.devicePixelRatio || 1;
  cv.width = w * dpr; cv.height = h * dpr; cv.style.height = h + "px";
  barc.width = barc.clientWidth * dpr; barc.height = barc.clientHeight * dpr;
  drawBar(); render();
}
function fwd(h){ const r = h*Math.PI/180; return [Math.sin(r), -Math.cos(r)]; }
function rgt(h){ const r = h*Math.PI/180; return [Math.cos(r), Math.sin(r)]; }
function P(x,y){ return [OX + x*S, OY + y*S]; }
function robotPath(x,y,h,ctx2){
  const g = run.geom, f = fwd(h), r = rgt(h);
  const pt = (a,b) => P(x + f[0]*a + r[0]*b, y + f[1]*a + r[1]*b);
  const poly = pts => { ctx2.beginPath(); pts.forEach((p,i) => { const q = pt(p[0],p[1]); i ? ctx2.lineTo(q[0],q[1]) : ctx2.moveTo(q[0],q[1]); }); ctx2.closePath(); };
  // 板は前 F・後ろ R まで。タイヤは中心 ±tireC/2 で、幅 tireW（内側は板の下に入る）
  const F = g.bodyF, R = g.bodyR, W = g.bodyW/2, tl = g.tireL/2, tr = g.tireC/2, tw = g.tireW/2;
  return {
    body: () => poly([[F,-W],[F,W],[-R,W],[-R,-W]]),
    tireL: () => poly([[tl,-tr-tw],[tl,-tr+tw],[-tl,-tr+tw],[-tl,-tr-tw]]),
    tireR: () => poly([[tl,tr-tw],[tl,tr+tw],[-tl,tr+tw],[-tl,tr-tw]]),
    pt,
  };
}

function render(){
  if (!run) return;
  const dpr = window.devicePixelRatio || 1, g = run.geom, T = run.traj;
  idx = indexAt(simT);
  const x = T.x[idx], y = T.y[idx], h = T.h[idx];
  ctx.setTransform(dpr,0,0,dpr,0,0);
  const W = cv.width/dpr, H = cv.height/dpr;
  ctx.clearRect(0,0,W,H);
  if ($("follow").checked){ S = W / 100; OX = W/2 - x*S; OY = H/2 - y*S; }
  else { S = W / (g.fieldW + 20); OX = 10*S; OY = 10*S; }

  // フィールド
  let [a,b] = P(0,0);
  ctx.fillStyle = "#f4f1ea"; ctx.fillRect(a,b,g.fieldW*S,g.fieldH*S);
  ctx.strokeStyle = "#111"; ctx.lineWidth = Math.max(3, 1.8*S); ctx.strokeRect(a,b,g.fieldW*S,g.fieldH*S);
  g.canX.forEach((cx,i) => {
    const cy = g.canY[i], [px,py] = P(cx,cy);
    ctx.fillStyle = "#1b1b1b"; ctx.beginPath(); ctx.arc(px,py,g.circleR*S,0,7); ctx.fill();
    const gone = run.removedAt[i+1] !== undefined && run.removedAt[i+1] <= simT;
    if (!gone){ ctx.fillStyle = "#c9ced6"; ctx.strokeStyle = "#7d8590"; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.arc(px,py,g.canR*S,0,7); ctx.fill(); ctx.stroke(); }
    else { ctx.strokeStyle = "#ff4fd8"; ctx.lineWidth = 2; ctx.beginPath();
      ctx.moveTo(px-g.canR*S,py-g.canR*S); ctx.lineTo(px+g.canR*S,py+g.canR*S);
      ctx.moveTo(px+g.canR*S,py-g.canR*S); ctx.lineTo(px-g.canR*S,py+g.canR*S); ctx.stroke(); }
    ctx.fillStyle = (T.target[idx] === i+1) ? "#ff9f43" : "#fff";
    ctx.font = `bold ${Math.max(11, 2.6*S)}px sans-serif`; ctx.textAlign = "center"; ctx.textBaseline = "middle";
    ctx.lineWidth = 3; ctx.strokeStyle = "#000";
    const ly = py + (cy < 45 ? -1 : 1) * (g.circleR + 3.5) * S;
    ctx.strokeText(i+1, px, ly); ctx.fillText(i+1, px, ly);
  });

  // 軌跡
  const trail = (kx,ky,color,dash) => { ctx.strokeStyle = color; ctx.lineWidth = 1.6; ctx.setLineDash(dash); ctx.beginPath();
    for (let i = 0; i <= idx; i += 2){ const [p,q] = P(T[kx][i],T[ky][i]); i ? ctx.lineTo(p,q) : ctx.moveTo(p,q); } ctx.stroke(); ctx.setLineDash([]); };
  if ($("ghost").checked) trail("ex","ey","rgba(74,163,255,.8)",[4,4]);
  trail("x","y","rgba(255,90,90,.85)",[]);

  // イベントの印
  run.events.forEach(e => { if (e.t_ms > simT || e.x === undefined) return; const [p,q] = P(e.x,e.y);
    const c = {judge_complete:"#ffcf5a",collision:"#ff4fd8",boundary:"#ff8a00",out_of_bounds:"#ff0000",no_count:"#ff4fd8"}[e.type];
    if (!c) return; ctx.fillStyle = c; ctx.strokeStyle = "#000"; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.arc(p,q, e.type === "out_of_bounds" ? 7 : 4, 0, 7); ctx.fill(); ctx.stroke(); });

  // 超音波のビーム（設定の距離センサの数だけ描く）
  if ($("beamChk").checked){
    const f = fwd(h), rg = rgt(h), BEAM_COLORS = ["60,207,122","255,159,67","199,125,255","74,163,255"];
    g.sensors.forEach((s, si) => {
      const sx = x + s.forward*f[0] + s.right*rg[0];
      const sy = y + s.forward*f[1] + s.right*rg[1];
      const sv = s.servo === "F" ? T.servoF_deg[idx] : (s.servo === "B" ? T.servoB_deg[idx] : 90);
      const ds = s.servo === "B" ? g.dirB : g.dirF;
      const dirDeg = h + s.dir + (sv - 90) * ds;
      const [p,q] = P(sx,sy), R = 35*S;
      const a0 = (dirDeg - 90 - g.beam) * Math.PI/180, a1 = (dirDeg - 90 + g.beam) * Math.PI/180;
      const active = s.servo !== "B" || Math.abs(sv - 90) > 0.5 || ["REAR_SCAN"].includes(run.states[T.s[idx]]);
      const col = BEAM_COLORS[si % BEAM_COLORS.length];
      ctx.fillStyle = `rgba(${col},${active ? 0.18 : 0.07})`;
      ctx.beginPath(); ctx.moveTo(p,q); ctx.arc(p,q,R,a0,a1); ctx.closePath(); ctx.fill();
      const cdir = (dirDeg - 90) * Math.PI/180;
      ctx.strokeStyle = `rgba(${col},${active ? 0.8 : 0.35})`;
      ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(p,q); ctx.lineTo(p + Math.cos(cdir)*R, q + Math.sin(cdir)*R); ctx.stroke();
    });
  }

  // 推定の車体
  if ($("ghost").checked){ const rg = robotPath(T.ex[idx],T.ey[idx],T.eh[idx],ctx);
    ctx.strokeStyle = "#4aa3ff"; ctx.lineWidth = 1.5; ctx.setLineDash([5,4]); rg.body(); ctx.stroke(); ctx.setLineDash([]); }

  // 真の車体
  const rb = robotPath(x,y,h,ctx);
  const alarm = T.alarm[idx];
  ctx.fillStyle = "#2b2f36"; rb.tireL(); ctx.fill(); rb.tireR(); ctx.fill();
  ctx.fillStyle = alarm ? "#ffe27a" : "#e8eef6"; ctx.strokeStyle = "#20252c"; ctx.lineWidth = 1.5; rb.body(); ctx.fill(); ctx.stroke();
  // 前の端（前の距離センサ側）に印
  const F = g.bodyF, Wd = g.bodyW/2;
  ctx.fillStyle = "#3ccf7a"; ctx.beginPath(); [[F,0],[F-4,-Wd+1],[F-4,Wd-1]].forEach((p,i) => { const q = rb.pt(p[0],p[1]); i ? ctx.lineTo(q[0],q[1]) : ctx.moveTo(q[0],q[1]); }); ctx.closePath(); ctx.fill();
  // 当たり判定に足した箱（距離センサの基板）
  g.boxes.forEach(b => {
    const ca = Math.cos(b.ang*Math.PI/180), sa = Math.sin(b.ang*Math.PI/180);
    const hl = b.len/2, hw = b.wid/2;
    const pts = [[hl,-hw],[hl,hw],[-hl,hw],[-hl,-hw]].map(([lx,ly]) =>
      rb.pt(b.forward + lx*ca - ly*sa, b.right + lx*sa + ly*ca));
    ctx.strokeStyle = "#3ccf7a"; ctx.lineWidth = 1.2; ctx.beginPath();
    pts.forEach((q,i) => i ? ctx.lineTo(q[0],q[1]) : ctx.moveTo(q[0],q[1])); ctx.closePath(); ctx.stroke();
  });
  // フォトセンサ（黒を踏むと赤）。位置は設定 photo.sensors（PF1, PF2, PB1, PB2 の順）
  const PHOTO_COLS = ["pf1","pf2","pb1","pb2"];
  g.photos.forEach((sp, i) => {
    const [p,q] = rb.pt(sp.forward, sp.right); ctx.fillStyle = T[PHOTO_COLS[i]][idx] ? "#ff2d2d" : "#6b7685";
    ctx.beginPath(); ctx.arc(p,q,Math.max(2.5,0.9*S),0,7); ctx.fill(); });

  // パネル
  const st = run.states[T.s[idx]];
  $("time").textContent = (simT/1000).toFixed(1);
  $("score").textContent = T.judge_score[idx];
  $("state").textContent = st; $("state").style.color = STATE_COLORS[st] || "#fff";
  $("alarm").textContent = alarm ? "LED・ブザー ON" : ""; $("alarm").style.background = alarm ? "#ffcf5a" : "transparent"; $("alarm").style.color = "#000";
  $("target").textContent = T.target[idx] + " 番";
  $("lead").textContent = T.lead_side[idx] > 0 ? "前" : "後ろ";
  $("pose").textContent = `${x.toFixed(1)}, ${y.toFixed(1)}, ${h.toFixed(0)}°`;
  $("epose").textContent = `${T.ex[idx].toFixed(1)}, ${T.ey[idx].toFixed(1)}, ${T.eh[idx].toFixed(0)}°`;
  const dh = ((T.eh[idx] - h + 540) % 360) - 180;
  $("err").textContent = `${Math.hypot(T.ex[idx]-x, T.ey[idx]-y).toFixed(1)} cm, ${dh.toFixed(1)}°`;
  $("photo").textContent = [T.pf1[idx],T.pf2[idx],T.pb1[idx],T.pb2[idx]].map(v => v ? "■" : "□").join(" ");
  $("servo").textContent = `${(T.servoF_deg[idx]-90).toFixed(0)}° / ${(T.servoB_deg[idx]-90).toFixed(0)}°`;
  const s = run.summary;
  $("result").textContent = simT >= tEnd() ? `終了: ${s.termination}（審判 ${s.judge_score} 点 / FW ${s.firmware_score} 点）` : "";
  renderLog();
  drawCursor();
}

let lastLogKey = "";
function renderLog(){
  const lines = [];
  run.serial.forEach(([t,txt]) => { if (t <= simT && txt.startsWith("#")) lines.push([t, txt, false]); });
  run.events.forEach(e => { if (e.t_ms <= simT && e.type !== "boundary") lines.push([e.t_ms, `★ ${e.type}` + (e.can ? ` 缶${e.can}` : "") + (e.reason ? ` (${e.reason})` : "") + (e.score !== undefined ? ` +${e.score}` : ""), true]); });
  lines.sort((a,b) => a[0]-b[0]);
  const tail = lines.slice(-60), key = tail.length + ":" + (tail.length ? tail[tail.length-1][0] : 0);
  if (key === lastLogKey) return; lastLogKey = key;
  const log = $("log"); log.innerHTML = "";
  tail.forEach(([t,txt,ev]) => { const d = document.createElement("div"); if (ev) d.className = "ev";
    d.textContent = `${(t/1000).toFixed(2).padStart(7)}  ${txt}`; log.appendChild(d); });
  log.scrollTop = log.scrollHeight;
}

// ---- タイムライン（状態の色帯とイベント） ----
function drawBar(){
  if (!run || !barc.width) return;
  const dpr = window.devicePixelRatio || 1, W = barc.width/dpr, H = barc.height/dpr, T = run.traj, te = tEnd();
  bctx.setTransform(dpr,0,0,dpr,0,0); bctx.clearRect(0,0,W,H);
  for (let i = 0; i < n; i++){ const x0 = T.t[i]/te*W, x1 = (i+1 < n ? T.t[i+1] : te)/te*W;
    bctx.fillStyle = STATE_COLORS[run.states[T.s[i]]] || "#555"; bctx.fillRect(x0, 8, Math.max(1, x1-x0+0.5), H-16); }
  run.events.forEach(e => { const c = {judge_complete:"#fff",collision:"#ff4fd8",boundary:"#ff8a00",out_of_bounds:"#ff0000",no_count:"#ff4fd8"}[e.type];
    if (!c) return; bctx.fillStyle = c; bctx.fillRect(e.t_ms/te*W - 1, 0, 2, 8); });
  barBase = bctx.getImageData(0,0,barc.width,barc.height);
}
let barBase = null;
function drawCursor(){
  if (!barBase) return; bctx.putImageData(barBase,0,0);
  const dpr = window.devicePixelRatio || 1, W = barc.width/dpr, H = barc.height/dpr, x = simT/tEnd()*W;
  bctx.setTransform(dpr,0,0,dpr,0,0); bctx.fillStyle = "#fff"; bctx.fillRect(x-1,0,2,H);
}
function seekFromBar(ev){ const r = barc.getBoundingClientRect(); simT = Math.max(0, Math.min(1, (ev.clientX - r.left)/r.width)) * tEnd(); render(); }
let dragging = false;
barc.addEventListener("mousedown", e => { dragging = true; seekFromBar(e); });
window.addEventListener("mousemove", e => { if (dragging) seekFromBar(e); });
window.addEventListener("mouseup", () => dragging = false);

// ---- 再生 ----
function togglePlay(){ playing = !playing; if (simT >= tEnd()) simT = 0; $("play").textContent = playing ? "❚❚ 停止" : "▶ 再生"; lastWall = performance.now(); if (playing) requestAnimationFrame(tick); }
function tick(now){ if (!playing) return; simT += (now - lastWall) * speed; lastWall = now;
  if (simT >= tEnd()){ simT = tEnd(); playing = false; $("play").textContent = "▶ 再生"; }
  render(); if (playing) requestAnimationFrame(tick); }
$("play").onclick = togglePlay;
$("back").onclick = () => { simT = Math.max(0, simT - 1000); render(); };
$("fwd").onclick = () => { simT = Math.min(tEnd(), simT + 1000); render(); };
["ghost","beamChk","follow"].forEach(id => $(id).onchange = render);
window.addEventListener("keydown", e => {
  if (e.target.tagName === "SELECT") return;
  if (e.code === "Space"){ e.preventDefault(); togglePlay(); }
  else if (e.key === "ArrowLeft") $("back").onclick();
  else if (e.key === "ArrowRight") $("fwd").onclick();
  else if (e.key === "[" || e.key === "]"){ const i = SPEEDS.indexOf(speed) + (e.key === "]" ? 1 : -1); if (SPEEDS[i]) setSpeed(SPEEDS[i]); }
});
window.addEventListener("resize", resize);
setSpeed(4); loadRun(0); resize();
</script>
</body>
</html>
"""
