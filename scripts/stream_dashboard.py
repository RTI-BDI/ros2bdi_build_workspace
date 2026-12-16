#!/usr/bin/env python3
"""Public, unauthenticated control panel for the local ROS2-BDI demo."""
import json
import os
from pathlib import Path
import subprocess
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parent.parent
RUNTIME = os.environ.get("BDI_RUNTIME", "0") == "1"
NAME = "ros2bdi-runtime" if RUNTIME else "ros2bdi-build-env"
IMAGE = "ros2bdi-runtime:dev" if RUNTIME else "ros2bdi-build-env"
STREAM_PORT = int(os.environ.get("STREAM_PORT", "1235"))
PORT = int(os.environ.get("DASHBOARD_PORT", "1236"))
LOCK = threading.Lock()
COMMAND = (
    "run-headless ros2 launch webots_ros2_simulations blocks_world.launch.py & "
    "sleep 15; ros2 launch ros2_bdi_on_webots gripper_a.launch.py & "
    "sleep 15; ros2 launch ros2_bdi_on_webots carrier_a.launch.py & "
    "sleep 15; ros2 launch ros2_bdi_on_webots carrier_b.launch.py & "
    "sleep 15; exec ros2 launch ros2_bdi_on_webots carrier_c.launch.py"
)


def docker(*args):
    return subprocess.run(["docker", *args], text=True, capture_output=True, timeout=90)


def running():
    result = docker("inspect", "-f", "{{.State.Running}}", NAME)
    return result.returncode == 0 and result.stdout.strip() == "true"


def start():
    if running():
        return "La demo è già attiva."
    if RUNTIME:
        result = docker(
            "run", "-d", "--rm", "--name", NAME, "--shm-size=2g",
            "-p", f"{STREAM_PORT}:{STREAM_PORT}",
            "-e", f"WEBOTS_STREAM_PORT={STREAM_PORT}", IMAGE,
        )
        if result.returncode:
            raise RuntimeError(result.stderr.strip())
        return "Demo avviata; gli agenti partono gradualmente."
    result = docker(
        "run", "-d", "--rm", "--name", NAME, "--shm-size=4g",
        "-v", f"{ROOT / 'ros2bdi_ws'}:/root/ros2bdi_ws",
        "-v", f"{ROOT / 'plansys2_ws'}:/root/plansys2_ws",
        "-p", f"{STREAM_PORT}:{STREAM_PORT}",
        "-e", "USER=root", "-e", "WEBOTS_STREAM=1",
        "-e", f"WEBOTS_STREAM_PORT={STREAM_PORT}",
        IMAGE, "bash", "-c", COMMAND,
    )
    if result.returncode:
        raise RuntimeError(result.stderr.strip())
    return "Demo avviata; gli agenti partono gradualmente."


PAGE = """<!doctype html>
<html lang="it"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>ROS2-BDI — Webots</title>
<style>
*{box-sizing:border-box}
body{margin:0;font:15px system-ui;background:#111827;color:#e5e7eb}
header{padding:12px 20px;display:flex;align-items:center;gap:12px;flex-wrap:wrap}
h1{font-size:19px;margin:0 auto 0 0}button{padding:8px 14px;cursor:pointer}
body{height:100dvh;display:flex;flex-direction:column}
main{display:grid;grid-template-columns:minmax(0,2fr) minmax(0,1fr);grid-template-rows:minmax(0,1fr);flex:1;min-height:0;gap:8px;padding:0 8px 8px}
iframe{width:100%;height:100%;min-height:0;border:0;background:white}
section{min-width:0;min-height:0;display:flex;flex-direction:column}
pre{min-height:0;overflow:auto;flex:1;margin:8px 0 0;background:#030712;padding:10px;white-space:pre-wrap;overflow-wrap:anywhere}
@media(max-width:850px){main{grid-template-columns:minmax(0,1fr);grid-template-rows:minmax(0,3fr) minmax(0,2fr)}}
</style>
<header><h1>ROS2-BDI · Webots</h1><span id="state">Caricamento…</span>
<button onclick="action('start')">Avvia</button><button onclick="action('stop')">Ferma</button>
<button onclick="action('restart')">Riavvia</button></header>
<main><iframe id="viewer" title="Webots viewer"></iframe><section><strong>Log della demo</strong>
<pre id="logs">Caricamento…</pre></section></main>
<script>
const viewer=document.querySelector('#viewer');
viewer.src=location.protocol+'//'+location.hostname+':__STREAM_PORT__/index.html';
let busy=false;
async function update(){
 try { const r=await fetch('/api/status',{cache:'no-store'});const x=await r.json();
 document.querySelector('#state').textContent=x.running?'● Attiva':'○ Ferma';
 const e=document.querySelector('#logs'), follow=e.scrollHeight-e.scrollTop-e.clientHeight<60;
 e.textContent=x.logs || 'Nessun log disponibile.';if(follow)e.scrollTop=e.scrollHeight;
 }catch(e){document.querySelector('#state').textContent='Server non raggiungibile'}
}
async function action(name){
 if(busy)return;
 if(name!=='start'&&!confirm('Confermi: '+name+' demo?'))return;
 busy=true;document.querySelectorAll('button').forEach(b=>b.disabled=true);
 try {const r=await fetch('/api/'+name,{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});
 const x=await r.json();if(!r.ok)alert(x.message);else if(name!=='stop')setTimeout(()=>viewer.src=viewer.src,4000);
 }catch(e){alert('Errore: '+e)}finally{busy=false;document.querySelectorAll('button').forEach(b=>b.disabled=false);update()}
}
update();setInterval(update,3000);
</script></html>""".replace("__STREAM_PORT__", str(STREAM_PORT))


class Handler(BaseHTTPRequestHandler):
    def reply(self, status, content, content_type):
        body = content.encode()
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/":
            self.reply(200, PAGE, "text/html; charset=utf-8")
        elif self.path == "/api/status":
            logs = docker("logs", "--tail", "250", NAME)
            self.reply(200, json.dumps({"running": running(), "logs": (logs.stdout + logs.stderr)[-150000:]}), "application/json")
        else:
            self.reply(404, "Not found", "text/plain")

    def do_POST(self):
        # Reject cross-origin browser requests; this is not authentication.
        origin = self.headers.get("Origin")
        if origin and urlsplit(origin).netloc != self.headers.get("Host"):
            self.reply(403, '{"message":"Origine non consentita"}', "application/json")
            return
        try:
            with LOCK:
                if self.path == "/api/start":
                    message = start()
                elif self.path in ("/api/stop", "/api/restart"):
                    if running():
                        result = docker("stop", NAME)
                        if result.returncode:
                            raise RuntimeError(result.stderr.strip())
                    message = start() if self.path.endswith("restart") else "Demo fermata."
                else:
                    self.reply(404, '{"message":"Non trovato"}', "application/json")
                    return
            self.reply(200, json.dumps({"message": message}), "application/json")
        except (RuntimeError, subprocess.SubprocessError) as error:
            self.reply(500, json.dumps({"message": str(error)}), "application/json")


if __name__ == "__main__":
    print(f"Dashboard pubblica senza autenticazione: http://0.0.0.0:{PORT}/", flush=True)
    ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
