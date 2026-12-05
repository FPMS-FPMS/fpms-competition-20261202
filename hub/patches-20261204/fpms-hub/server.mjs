// FPMS Hub (fpmspc) - the phone/iPad door into Cortex. Rebuilt 2026-12-04 (operator: "FPMS Hub stopped working" ->
// "Rebuild it on this Pi"). The old hub lived on the Acer (~/fpms-hub/server.mjs :8780), which no longer runs FPMS_Net.
//
//   phone --http--> :8780 (PIN cookie) --> Cortex 127.0.0.1:8770   (Host/Origin rewritten: Cortex only takes loopback)
//                                     \--> /hub/px/<192.168.50.x>:<port>/...  rover rosbridge (ws), camera, water status
//
// HTML from Cortex gets a small shim: any ws/http URL aimed at a rover address on FPMS_Net is sent through /hub/px/,
// so the page works from home Wi-Fi too. URLs on the hub's own host are never rewritten (11-22 bug: same-origin POSTs
// rerouted to /hub/px -> 403 on every button). No dependencies; node >= 18.
import http from 'node:http';
import net from 'node:net';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import crypto from 'node:crypto';

const PORT = Number(process.env.FPMS_HUB_PORT || 8780);
const CORTEX = { host: '127.0.0.1', port: 8770 };
const CONF = path.join(os.homedir(), '.config', 'fpms-hub');
const PIN_FILE = path.join(CONF, 'pin');
const SESS_FILE = path.join(CONF, 'sessions.json');
const SESSION_DAYS = 30;
const PX_HOST = /^192\.168\.50\.(\d{1,3})$/;          // FPMS_Net rovers only
const PX_PORTS = new Set([9090, 8095, 8088]);          // rosbridge, R2 camera, R2 water status
const PX_RE = /^\/hub\/px\/([0-9.]+):(\d+)(\/.*)?$/;

// 2026-12-04 operator "make it a iOS downloadable app": home-screen app = an iOS profile with a full-screen Web Clip
// (/hub/app -> /hub/FPMS-Hub.mobileconfig), plus PWA tags so Safari "Add to Home Screen" gives the same app.
const ICONS = {};
for (const n of [180, 512]) {
  try { ICONS[n] = fs.readFileSync(path.join(path.dirname(new URL(import.meta.url).pathname), 'icons', `icon-${n}.png`)); } catch {}
}
const APP_HEAD = '<link rel="manifest" href="/hub/manifest.json"><link rel="apple-touch-icon" href="/hub/icon-180.png">'
  + '<meta name="apple-mobile-web-app-capable" content="yes"><meta name="mobile-web-app-capable" content="yes">'
  + '<meta name="apple-mobile-web-app-title" content="FPMS Hub"><meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">'
  + '<meta name="theme-color" content="#3f7d54">';
const MANIFEST = JSON.stringify({ name: 'FPMS Hub', short_name: 'FPMS Hub', start_url: '/', scope: '/', display: 'standalone',
  background_color: '#1f3a29', theme_color: '#3f7d54',
  icons: [{ src: '/hub/icon-180.png', sizes: '180x180', type: 'image/png' }, { src: '/hub/icon-512.png', sizes: '512x512', type: 'image/png' }] });
function safeHost(h) { return /^[A-Za-z0-9.-]{1,253}(:\d{1,5})?$/.test(String(h || '')) ? String(h) : '192.168.50.1:' + PORT; }
function uuidFrom(text) {
  const h = crypto.createHash('sha1').update(text).digest('hex');
  return `${h.slice(0, 8)}-${h.slice(8, 12)}-5${h.slice(13, 16)}-a${h.slice(17, 20)}-${h.slice(20, 32)}`.toUpperCase();
}
function mobileconfig(host) {
  const url = `http://${host}/`;
  const net = host.startsWith('192.168.50.') ? 'FPMS_Net' : 'this network';
  return `<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>PayloadContent</key>
  <array>
    <dict>
      <key>FullScreen</key><true/>
      <key>Icon</key><data>${(ICONS[180] || Buffer.alloc(0)).toString('base64')}</data>
      <key>IgnoreManifestScope</key><true/>
      <key>IsRemovable</key><true/>
      <key>Label</key><string>FPMS Hub</string>
      <key>PayloadDescription</key><string>Cortex for Rover 1 and Rover 2, full screen, at ${url}</string>
      <key>PayloadDisplayName</key><string>FPMS Hub</string>
      <key>PayloadIdentifier</key><string>local.fpms.hub.webclip.${uuidFrom('clip ' + host)}</string>
      <key>PayloadType</key><string>com.apple.webClip.managed</string>
      <key>PayloadUUID</key><string>${uuidFrom('clip ' + host)}</string>
      <key>PayloadVersion</key><integer>1</integer>
      <key>Precomposed</key><true/>
      <key>URL</key><string>${url}</string>
    </dict>
  </array>
  <key>PayloadDescription</key><string>Adds the FPMS Hub app to the Home Screen. It opens Cortex (${url}) full screen while the iPhone is on ${net}. Nothing else on the iPhone is changed.</string>
  <key>PayloadDisplayName</key><string>FPMS Hub</string>
  <key>PayloadIdentifier</key><string>local.fpms.hub.${uuidFrom('profile ' + host)}</string>
  <key>PayloadOrganization</key><string>FPMS</string>
  <key>PayloadRemovalDisallowed</key><false/>
  <key>PayloadType</key><string>Configuration</string>
  <key>PayloadUUID</key><string>${uuidFrom('profile ' + host)}</string>
  <key>PayloadVersion</key><integer>1</integer>
</dict>
</plist>
`;
}

fs.mkdirSync(CONF, { recursive: true, mode: 0o700 });
if (!fs.existsSync(PIN_FILE)) {
  fs.writeFileSync(PIN_FILE, String(crypto.randomInt(100000, 1000000)) + '\n', { mode: 0o600 });
  console.log('[hub] new PIN written to ' + PIN_FILE);
}
const PIN = fs.readFileSync(PIN_FILE, 'utf8').trim();

let sessions = {};
try { sessions = JSON.parse(fs.readFileSync(SESS_FILE, 'utf8')); } catch { sessions = {}; }
function saveSessions() {
  const now = Date.now();
  for (const [k, v] of Object.entries(sessions)) if (v < now) delete sessions[k];
  fs.writeFileSync(SESS_FILE, JSON.stringify(sessions), { mode: 0o600 });
}
function cookies(req) {
  const out = {};
  for (const part of (req.headers.cookie || '').split(';')) {
    const i = part.indexOf('=');
    if (i > 0) out[part.slice(0, i).trim()] = decodeURIComponent(part.slice(i + 1).trim());
  }
  return out;
}
function authed(req) {
  const t = cookies(req).fpmshub;
  return !!(t && sessions[t] && sessions[t] > Date.now());
}
function sameOriginOk(req) {        // a page elsewhere cannot drive the rovers through a logged-in phone
  const o = req.headers.origin;
  if (!o) return true;
  try { return new URL(o).host === req.headers.host; } catch { return false; }
}

// wrong PINs: 5 per IP, then a 60 s lock
const fails = new Map();
function locked(ip) { const f = fails.get(ip); return f && f.until > Date.now(); }
function failed(ip) {
  const f = fails.get(ip) || { n: 0, until: 0 };
  f.n += 1;
  if (f.n >= 5) { f.until = Date.now() + 60000; f.n = 0; }
  fails.set(ip, f);
}

const PAGE_HEAD = (title) => `<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<title>${title}</title>${APP_HEAD}
<style>
:root{--bg:#0f1a14;--card:#16261d;--line:#2a4535;--ink:#e6f2ea;--dim:#9db8a7;--acc:#5fd08a;--bad:#ff8a7a}
@media (prefers-color-scheme: light){:root{--bg:#eef5f0;--card:#ffffff;--line:#c9dccf;--ink:#13261b;--dim:#4d6b58;--acc:#1f8a4c;--bad:#b3261e}}
*{box-sizing:border-box}body{margin:0;min-height:100vh;display:grid;place-items:center;background:var(--bg);color:var(--ink);
font:16px/1.45 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
form{width:min(340px,90vw);background:var(--card);border:1px solid var(--line);border-radius:14px;padding:26px 22px;display:grid;gap:14px}
h1{margin:0;font-size:22px;letter-spacing:.02em}p{margin:0;color:var(--dim);font-size:14px}
input{font:600 26px/1 ui-monospace,Menlo,monospace;letter-spacing:.3em;text-align:center;padding:12px;border-radius:10px;
border:1px solid var(--line);background:var(--bg);color:var(--ink)}input:focus{outline:2px solid var(--acc);outline-offset:1px}
button{font:600 17px/1 system-ui,sans-serif;padding:13px;border:0;border-radius:10px;background:var(--acc);color:#06130b;cursor:pointer}
button:focus-visible{outline:2px solid var(--ink);outline-offset:2px}.err{color:var(--bad);font-size:14px;min-height:1em}
a{color:var(--acc)}.small{font-size:13px;color:var(--dim);text-align:center}
.card{width:min(420px,92vw);background:var(--card);border:1px solid var(--line);border-radius:14px;padding:26px 22px;display:grid;gap:14px}
.app{display:flex;gap:14px;align-items:center}.app img{width:64px;height:64px;border-radius:15px}
a.btn{display:block;text-align:center;text-decoration:none;font:600 17px/1 system-ui,sans-serif;padding:15px;border-radius:10px;background:var(--acc);color:#06130b}
ol{margin:0;padding-left:20px;display:grid;gap:8px;font-size:15px}
</style></head><body>`;
const LOGIN_HTML = (msg, next) => PAGE_HEAD('FPMS Hub') + `
<form method="post" action="/hub/login">
<h1>FPMS Hub</h1><p>Cortex for Rover 1 and Rover 2. Enter the hub PIN.</p>
<input name="pin" type="password" autocapitalize="none" autocorrect="off" spellcheck="false" autocomplete="current-password" autofocus required aria-label="PIN">
<input type="hidden" name="next" value="${String(next || '/').replace(/[^A-Za-z0-9/_.?=&%-]/g, '')}">
<button type="submit">Open Cortex</button><div class="err" role="alert">${msg || ''}</div>
<p class="small"><a href="/hub/app">Put FPMS Hub on your iPhone</a></p>
</form></body></html>`;
const INSTALL_HTML = (host) => PAGE_HEAD('FPMS Hub for iPhone') + `
<main class="card">
<div class="app"><img src="/hub/icon-180.png" alt=""><div><h1>FPMS Hub</h1><p>Cortex for Rover 1 and Rover 2, as an app.</p></div></div>
<p>Puts FPMS Hub on your Home Screen. It opens Cortex full screen and works while the iPhone is on this network (${host}).</p>
<a class="btn" href="/hub/FPMS-Hub.mobileconfig">Download for iPhone</a>
<ol>
<li>Open this page in <b>Safari</b>, tap <b>Download for iPhone</b>, then <b>Allow</b>.</li>
<li>Open <b>Settings</b>, tap <b>Profile Downloaded</b>, then <b>Install</b>. It says "Not Verified": that is normal for a profile made here.</li>
<li>Open <b>FPMS Hub</b> on your Home Screen and enter the hub PIN once.</li>
</ol>
<p class="small">Without a profile: in Safari tap Share, then Add to Home Screen.</p>
</main></body></html>`;

const SHIM = `<script>/* FPMS Hub: rover URLs on FPMS_Net go through the hub */(function(){
var P=/^192\\.168\\.50\\.\\d{1,3}$/;
function rw(u,ws){var x;try{x=new URL(String(u),location.href)}catch(e){return u}
if(x.host===location.host||!P.test(x.hostname))return u;
var port=x.port||((x.protocol==='https:'||x.protocol==='wss:')?'443':'80');
var pr=ws?(location.protocol==='https:'?'wss:':'ws:'):location.protocol;
return pr+'//'+location.host+'/hub/px/'+x.hostname+':'+port+x.pathname+x.search}
var WS=window.WebSocket;function W(u,p){return p===undefined?new WS(rw(u,1)):new WS(rw(u,1),p)}
W.prototype=WS.prototype;W.CONNECTING=0;W.OPEN=1;W.CLOSING=2;W.CLOSED=3;window.WebSocket=W;
var F=window.fetch;window.fetch=function(i,o){if(typeof i==='string'||i instanceof URL)i=rw(i);return F.call(this,i,o)};
var XO=XMLHttpRequest.prototype.open;XMLHttpRequest.prototype.open=function(m,u){arguments[1]=rw(u);return XO.apply(this,arguments)};
var ES=window.EventSource;if(ES){var E=function(u,o){return new ES(rw(u),o)};E.prototype=ES.prototype;window.EventSource=E}
var D=Object.getOwnPropertyDescriptor(HTMLImageElement.prototype,'src');
Object.defineProperty(HTMLImageElement.prototype,'src',{get:D.get,set:function(v){D.set.call(this,rw(v))},configurable:true});
var SA=Element.prototype.setAttribute;Element.prototype.setAttribute=function(n,v){
if(this instanceof HTMLImageElement&&String(n).toLowerCase()==='src')v=rw(v);return SA.call(this,n,v)};
})();</script>`;

function send(res, code, type, body, extra = {}) {
  res.writeHead(code, { 'content-type': type, 'cache-control': 'no-store', ...extra });
  res.end(body);
}
function readBody(req, limit = 4096) {
  return new Promise((resolve) => {
    let b = '';
    req.on('data', (c) => { b += c; if (b.length > limit) req.destroy(); });
    req.on('end', () => resolve(b));
    req.on('error', () => resolve(''));
  });
}

function target(url) {               // -> {host, port, path, cortex}
  const m = url.match(PX_RE);
  if (!m) return { ...CORTEX, path: url, cortex: true };
  const port = Number(m[2]);
  if (!PX_HOST.test(m[1]) || !PX_PORTS.has(port)) return null;
  return { host: m[1], port, path: m[3] || '/', cortex: false };
}

function outHeaders(req, t) {
  const h = { ...req.headers };
  delete h.cookie; delete h.referer; delete h['accept-encoding'];
  h.host = t.host + ':' + t.port;
  if (t.cortex) { if (h.origin) h.origin = 'http://127.0.0.1:8770'; }
  else delete h.origin;
  return h;
}

function proxy(req, res, t) {
  const preq = http.request({ host: t.host, port: t.port, method: req.method, path: t.path, headers: outHeaders(req, t) }, (pres) => {
    const ct = String(pres.headers['content-type'] || '');
    if (t.cortex && ct.startsWith('text/html')) {
      const chunks = [];
      pres.on('data', (c) => chunks.push(c));
      pres.on('end', () => {
        let html = Buffer.concat(chunks).toString('utf8');
        html = /<head[^>]*>/i.test(html) ? html.replace(/<head[^>]*>/i, (m) => m + APP_HEAD + SHIM) : APP_HEAD + SHIM + html;
        const hdr = { ...pres.headers };
        delete hdr['content-length']; delete hdr['content-encoding'];
        hdr['content-length'] = Buffer.byteLength(html);
        res.writeHead(pres.statusCode, hdr);
        res.end(html);
      });
      return;
    }
    res.writeHead(pres.statusCode, pres.headers);
    pres.pipe(res);
  });
  preq.setTimeout(0);
  preq.on('error', (e) => {
    if (!res.headersSent) send(res, 502, 'application/json', JSON.stringify({ error: 'hub could not reach ' + (t.cortex ? 'Cortex' : t.host + ':' + t.port) + ': ' + e.code }));
    else res.destroy();
  });
  req.pipe(preq);
}

const server = http.createServer(async (req, res) => {
  const ip = req.socket.remoteAddress || '';
  const u = new URL(req.url, 'http://hub');
  if (u.pathname === '/hub/login') {
    if (req.method === 'POST') {
      if (locked(ip)) return send(res, 429, 'text/html; charset=utf-8', LOGIN_HTML('Too many wrong PINs - wait a minute.', '/'));
      const f = new URLSearchParams(await readBody(req));
      const pin = String(f.get('pin') || '');
      const a = Buffer.from(pin.padEnd(32)), b = Buffer.from(PIN.padEnd(32));
      if (pin.length === PIN.length && a.length === b.length && crypto.timingSafeEqual(a, b)) {
        const tok = crypto.randomBytes(24).toString('hex');
        sessions[tok] = Date.now() + SESSION_DAYS * 86400000; saveSessions();
        fails.delete(ip);
        let next = String(f.get('next') || '/'); if (!next.startsWith('/') || next.startsWith('//') || next.startsWith('/hub/')) next = '/';
        console.log('[hub] login ok from ' + ip);
        return send(res, 303, 'text/plain', 'ok', { location: next,
          'set-cookie': `fpmshub=${tok}; Path=/; Max-Age=${SESSION_DAYS * 86400}; HttpOnly; SameSite=Lax` });
      }
      failed(ip); console.log('[hub] wrong PIN from ' + ip);
      return send(res, 401, 'text/html; charset=utf-8', LOGIN_HTML('Wrong PIN.', f.get('next')));
    }
    return send(res, 200, 'text/html; charset=utf-8', LOGIN_HTML('', u.searchParams.get('next')));
  }
  if (u.pathname === '/hub/health') return send(res, 200, 'application/json', '{"ok":true}');
  if (u.pathname === '/hub/app') return send(res, 200, 'text/html; charset=utf-8', INSTALL_HTML(safeHost(req.headers.host)));
  if (u.pathname === '/hub/FPMS-Hub.mobileconfig') {
    console.log('[hub] iPhone profile downloaded from ' + ip + ' for ' + safeHost(req.headers.host));
    return send(res, 200, 'application/x-apple-aspen-config', mobileconfig(safeHost(req.headers.host)),
      { 'content-disposition': 'attachment; filename="FPMS-Hub.mobileconfig"' });
  }
  if (u.pathname === '/hub/manifest.json') return send(res, 200, 'application/manifest+json', MANIFEST);
  const ic = { '/hub/icon-180.png': 180, '/hub/icon-512.png': 512, '/apple-touch-icon.png': 180, '/apple-touch-icon-precomposed.png': 180 }[u.pathname];
  if (ic && ICONS[ic]) return send(res, 200, 'image/png', ICONS[ic], { 'cache-control': 'public, max-age=86400' });
  if (!authed(req)) {
    if (String(req.headers.accept || '').includes('text/html'))
      return send(res, 302, 'text/plain', 'login', { location: '/hub/login?next=' + encodeURIComponent(u.pathname === '/hub/' || u.pathname === '/hub' ? '/' : req.url) });
    return send(res, 401, 'application/json', '{"error":"log in to the FPMS Hub first (open /hub/ in a browser)"}');
  }
  if (!sameOriginOk(req)) return send(res, 403, 'application/json', '{"error":"foreign origin"}');
  if (u.pathname === '/hub' || u.pathname === '/hub/') return send(res, 302, 'text/plain', '/', { location: '/' });
  if (u.pathname === '/hub/logout') {
    delete sessions[cookies(req).fpmshub]; saveSessions();
    return send(res, 302, 'text/plain', 'bye', { location: '/hub/login', 'set-cookie': 'fpmshub=; Path=/; Max-Age=0' });
  }
  const t = target(req.url);
  if (!t) return send(res, 403, 'application/json', '{"error":"the hub only reaches rovers on FPMS_Net (192.168.50.x, ports 9090/8095/8088)"}');
  if (!t.cortex && req.method !== 'GET' && req.method !== 'HEAD') return send(res, 405, 'application/json', '{"error":"GET only to rovers"}');
  proxy(req, res, t);
});

server.on('upgrade', (req, sock, head) => {
  sock.on('error', () => {});
  if (!authed(req) || !sameOriginOk(req)) { sock.end('HTTP/1.1 401 Unauthorized\r\nConnection: close\r\n\r\n'); return; }
  const t = target(req.url);
  if (!t) { sock.end('HTTP/1.1 403 Forbidden\r\nConnection: close\r\n\r\n'); return; }
  const h = outHeaders(req, t);
  const up = net.connect(t.port, t.host, () => {
    let s = `${req.method} ${t.path} HTTP/1.1\r\n`;
    for (const [k, v] of Object.entries(h)) {
      if (k === 'accept-encoding') continue;
      for (const vv of Array.isArray(v) ? v : [v]) s += `${k}: ${vv}\r\n`;
    }
    up.write(s + '\r\n');
    if (head && head.length) up.write(head);
    up.pipe(sock); sock.pipe(up);
  });
  up.setNoDelay(true); sock.setNoDelay(true); sock.setTimeout(0);
  up.on('error', () => sock.destroy());
  sock.on('close', () => up.destroy());
});

server.requestTimeout = 0;
server.headersTimeout = 30000;
server.keepAliveTimeout = 65000;
server.listen(PORT, '0.0.0.0', () => console.log(`[hub] FPMS Hub on :${PORT} -> Cortex ${CORTEX.host}:${CORTEX.port}`));
