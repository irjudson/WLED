#pragma once
// The /sign page, served from flash at /sign. Ported from the v1.0 usermod's sign.htm: 200-character
// messages, sign on/off, JSON under "LedControllerV20". Edit the page here; there is no other copy.

static const char LEDV20_SIGN_HTM[] PROGMEM = R"SIGNHTM(<!doctype html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Matrix Sign — LED Controller v2.0</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:sans-serif;background:#1a1a2e;color:#ccc;
     display:flex;justify-content:center;padding:20px;min-height:100vh}
.card{background:#16213e;border-radius:8px;padding:24px;
      width:100%;max-width:460px;align-self:flex-start;margin-top:16px}
h1{color:#7af;font-size:1.1em;margin-bottom:3px}
.sub{color:#555;font-size:.8em;margin-bottom:18px}
.preview{background:#080808;border-radius:4px;padding:8px;
         margin-bottom:16px;text-align:center;overflow-x:auto}
canvas{display:inline-block;image-rendering:pixelated}
label{display:block;font-size:.82em;color:#888;margin:14px 0 4px}
input[type=text]{width:100%;padding:8px 10px;background:#0d0d1a;
                 border:1px solid #333;border-radius:4px;color:#fff;
                 font-size:1em;font-family:monospace}
input[type=text]:focus{outline:none;border-color:#7af}
.on{display:flex;align-items:center;gap:8px;margin-top:14px;font-size:.9em}
.cnt{float:right;color:#555}
select{width:100%;padding:8px 10px;background:#0d0d1a;
       border:1px solid #333;border-radius:4px;color:#ccc;font-size:.95em}
.sr{display:flex;align-items:center;gap:10px}
.sr input[type=range]{flex:1;accent-color:#7af}
.sl{font-size:.72em;color:#555;width:30px;text-align:center}
.sv{width:22px;text-align:right;font-size:.9em;color:#fff}
.btn{display:block;width:100%;margin-top:20px;padding:10px;
     background:#0f3460;border:1px solid #7af;border-radius:4px;
     color:#7af;font-size:1em;cursor:pointer;transition:background .15s}
.btn:hover{background:#1a4a80}
.st{margin-top:12px;min-height:1.5em;font-size:.82em;text-align:center}
.ok{color:#4c4}.er{color:#f44}
.back{display:block;text-align:center;margin-top:16px;
      color:#555;font-size:.8em;text-decoration:none}
.back:hover{color:#7af}
</style>
</head>
<body>
<div class="card">
<h1>Matrix Sign Control</h1>
<p class="sub">LED Controller v2.0, J4 — MAX7219 display</p>

<div class="preview"><canvas id="cv"></canvas></div>

<label class="on"><input type="checkbox" id="on" checked> Sign on</label>

<label>Message <span class="cnt" id="cnt">0/200</span></label>
<input type="text" id="msg" maxlength="200" placeholder="Enter message…" autocomplete="off">

<label>Mode</label>
<select id="mode">
  <option value="0">Scroll</option>
  <option value="1">Static</option>
  <option value="2">Blink</option>
</select>

<label>Speed (ticks per step) &nbsp;<span id="spd-v">3</span></label>
<div class="sr">
  <span class="sl">fast</span>
  <input type="range" id="spd" min="1" max="10" value="3"
         oninput="document.getElementById('spd-v').textContent=this.value;preview()">
  <span class="sl">slow</span>
</div>

<label>Intensity &nbsp;<span id="int-v">8</span></label>
<div class="sr">
  <span class="sl">dim</span>
  <input type="range" id="intens" min="0" max="15" value="8"
         oninput="document.getElementById('int-v').textContent=this.value">
  <span class="sl">bright</span>
</div>

<button class="btn" onclick="send()">Update Sign ↵</button>
<div class="st" id="st"></div>
<a class="back" href="/">← Back to WLED</a>
</div>

<script>
// 5×7 column-encoded font, ASCII 0x20–0x7E, bit0=top. Same as FONT5x7 in sign_engine.cpp (host test checks it).
const F=[
[0,0,0,0,0],[0,0,95,0,0],[0,7,0,7,0],[20,127,20,127,20],[36,42,127,42,18],
[35,19,8,100,98],[54,73,85,34,80],[0,5,3,0,0],[0,28,34,65,0],[0,65,34,28,0],
[20,8,62,8,20],[8,8,62,8,8],[0,80,48,0,0],[8,8,8,8,8],[0,96,96,0,0],
[32,16,8,4,2],[62,81,73,69,62],[0,66,127,64,0],[66,97,81,73,70],
[33,65,69,75,49],[24,20,18,127,16],[39,69,69,69,57],[60,74,73,73,48],
[1,113,9,5,3],[54,73,73,73,54],[6,73,73,41,30],[0,54,54,0,0],
[0,86,54,0,0],[8,20,34,65,0],[20,20,20,20,20],[0,65,34,20,8],
[2,1,81,9,6],[50,73,121,65,62],[126,17,17,17,126],[127,73,73,73,54],
[62,65,65,65,34],[127,65,65,34,28],[127,73,73,73,65],[127,9,9,9,1],
[62,65,73,73,122],[127,8,8,8,127],[0,65,127,65,0],[32,64,65,63,1],
[127,8,20,34,65],[127,64,64,64,64],[127,2,4,2,127],[127,4,8,16,127],
[62,65,65,65,62],[127,9,9,9,6],[62,65,81,33,94],[127,9,25,41,70],
[70,73,73,73,49],[1,1,127,1,1],[63,64,64,64,63],[31,32,64,32,31],
[63,64,56,64,63],[99,20,8,20,99],[7,8,112,8,7],[97,81,73,69,67],
[0,127,65,65,0],[2,4,8,16,32],[0,65,65,127,0],[4,2,1,2,4],
[64,64,64,64,64],[0,1,2,4,0],[32,84,84,84,120],[127,72,68,68,56],
[56,68,68,68,32],[56,68,68,72,127],[56,84,84,84,24],[8,126,9,1,2],
[12,82,82,82,62],[127,8,4,4,120],[0,68,125,64,0],[32,64,68,61,0],
[127,16,40,68,0],[0,65,127,64,0],[124,4,24,4,124],[124,8,4,4,120],
[56,68,68,68,56],[124,20,20,20,8],[8,20,20,24,124],[124,8,4,4,8],
[72,84,84,84,32],[4,63,68,64,64],[60,64,64,64,124],[28,32,64,32,28],
[60,64,48,64,60],[68,40,16,40,68],[12,80,80,80,60],[68,100,84,76,68],
[0,8,54,65,0],[0,0,127,0,0],[0,65,54,8,0],[8,4,8,4,8],
];

const UM = "LedControllerV20";
let chips = 4, raf = null;
let aBuf = new Uint8Array(0), aLen = 0, aPos = 0, aTick = 0, aBTick = 0, aBOn = true;

function buildBuf(msg, n) {
    const dc = n * 8;
    const b  = new Uint8Array(dc + 6 * msg.length);
    let len  = dc;               // blank lead-in
    for (let i = 0; i < msg.length; i++) {
        let c = msg.charCodeAt(i);
        if (c < 32 || c > 126) c = 63;
        const g = F[c - 32];
        for (let k = 0; k < 5; k++) b[len++] = g[k];
        b[len++] = 0;            // 1-pixel inter-char gap
    }
    return [b, len];
}

function draw(buf, len, pos, n, show) {
    const cv = document.getElementById("cv");
    const cx = cv.getContext("2d");
    const DOT=9, CELL=11, SEP=5, PAD=4, cols = n*8;
    cv.width  = cols*CELL + (n-1)*SEP + PAD*2;
    cv.height = 8*CELL + PAD*2;
    cx.fillStyle = "#080808";
    cx.fillRect(0, 0, cv.width, cv.height);
    if (!show || len === 0) return;
    for (let row = 0; row < 8; row++)
        for (let col = 0; col < cols; col++) {
            const chip = (col/8)|0;
            const lit  = (buf[(pos+col)%len] >> row) & 1;
            cx.fillStyle = lit ? "#FFA020" : "#1a1a1a";
            cx.fillRect(PAD+col*CELL+chip*SEP, PAD+row*CELL, DOT, DOT);
        }
}

function preview() {
    const msg   = document.getElementById("msg").value;
    const mode  = +document.getElementById("mode").value;
    const spd   = +document.getElementById("spd").value;
    document.getElementById("cnt").textContent = msg.length + "/200";
    if (raf) cancelAnimationFrame(raf);
    [aBuf, aLen] = buildBuf(msg, chips);
    aPos  = mode !== 0 ? Math.min(chips*8, aLen-1) : 0;
    aTick = aBTick = 0; aBOn = true;
    let last = 0;
    (function loop(ts) {
        if (ts - last >= 50) {   // the firmware ticks every 50 ms
            last = ts;
            if (mode === 0) {
                if (++aTick >= spd) { aTick = 0; aPos = (aPos+1)%aLen; }
            } else if (mode === 2) {
                if (++aBTick >= spd) { aBTick = 0; aBOn = !aBOn; }
            }
            draw(aBuf, aLen, aPos, chips, document.getElementById("on").checked && (mode !== 2 || aBOn));
        }
        raf = requestAnimationFrame(loop);
    })(0);
}

async function load() {
    try {
        const u = ((await (await fetch("/json/state")).json())[UM]) || {};
        if (u.signOn          != null) { document.getElementById("on").checked = !!u.signOn; }
        if (u.matrixMsg       != null) { document.getElementById("msg").value   = u.matrixMsg; }
        if (u.matrixMode      != null) { document.getElementById("mode").value  = u.matrixMode; }
        if (u.matrixSpeed     != null) {
            document.getElementById("spd").value = u.matrixSpeed;
            document.getElementById("spd-v").textContent = u.matrixSpeed;
        }
        if (u.matrixIntensity != null) {
            document.getElementById("intens").value = u.matrixIntensity;
            document.getElementById("int-v").textContent = u.matrixIntensity;
        }
        if (u.matrixChips     != null) chips = u.matrixChips;
    } catch(e) {}
    preview();
}

async function send() {
    const body = {[UM]: {
        signOn:          document.getElementById("on").checked,
        matrixMsg:       document.getElementById("msg").value,
        matrixMode:      +document.getElementById("mode").value,
        matrixSpeed:     +document.getElementById("spd").value,
        matrixIntensity: +document.getElementById("intens").value,
    }};
    const st = document.getElementById("st");
    try {
        const r = await fetch("/json/state", {
            method:"POST", headers:{"Content-Type":"application/json"},
            body: JSON.stringify(body)
        });
        st.innerHTML = r.ok ? '<span class="ok">✓ Updated</span>'
                            : `<span class="er">Error ${r.status}</span>`;
    } catch(e) { st.innerHTML = `<span class="er">${e.message}</span>`; }
    setTimeout(() => st.innerHTML = "", 3000);
}

document.getElementById("msg").addEventListener("input",   preview);
document.getElementById("mode").addEventListener("change", preview);
document.getElementById("on").addEventListener("change", preview);
document.getElementById("msg").addEventListener("keydown", e => { if (e.key==="Enter") send(); });
load();
</script>
</body>
</html>
)SIGNHTM";
