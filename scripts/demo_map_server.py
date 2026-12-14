"""Demo: live 3-D reconstruction of what the head-worn scanner sees, in the PC browser.

The ESP32 (v3 firmware, `map on`) streams world-frame points and the head pose over Bluetooth SPP
(a COM port on Windows). This server reads that port and serves a WebGL viewer at http://localhost:8765.

    python scripts/demo_map_server.py --port COM14            # live, from the ESP32
    python scripts/demo_map_server.py --sim                   # no hardware: simulated walk (Node.js)
    python scripts/demo_map_server.py --replay demo.log       # replay a recorded session
    python scripts/demo_map_server.py --port COM14 --log demo.log

Only the Python standard library and pyserial are needed; the viewer has no external libraries.
Lines handled: M (point), P (pose), B (sim geometry), RESET, CUE, FLOOR, CEILING, MAP, STOPPED, ERROR, ...
"""
import argparse
import http.server
import json
import os
import queue
import subprocess
import sys
import threading
import time
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
VIEWER = os.path.join(HERE, "demo_map_viewer.html")
BACKLOG_POINTS = 60000  # points replayed to a browser that connects late
MAX_COMMAND_BYTES = 31  # ESP32 command buffer reserves one byte for the terminator.


class Hub:
    """Fans lines out to every connected browser and keeps a backlog for late joiners."""

    def __init__(self):
        self.lock = threading.Lock()
        self.clients = []
        self.points = deque(maxlen=BACKLOG_POINTS)
        self.state = deque(maxlen=400)  # B / RESET / status lines
        self.last_pose = None
        self.landmarks, self.pending_landmarks = [], []  # latest complete W/Q set (WEND-terminated)
        self.source = ""
        self.writer = None  # callable(str) that sends a command to the device

    def publish(self, line):
        kind = line.split(",", 1)[0]
        with self.lock:
            if kind == "M":
                self.points.append(line)
            elif kind == "P":
                self.last_pose = line
            elif kind in ("W", "Q"):
                self.pending_landmarks.append(line)
            elif kind == "WEND":
                self.landmarks, self.pending_landmarks = self.pending_landmarks + ["WEND"], []
            elif kind == "RESET":
                self.points.clear()
                self.last_pose = None
                self.landmarks, self.pending_landmarks = [], []
                self.state.clear()
                self.state.append(line)
            else:
                if kind in ("ZERO", "READY", "STOPPED") or line in ("HOME,returning", "MAP,off") or line.startswith("LINK,lost,"):
                    self.last_pose = None
                self.state.append(line)
            clients = list(self.clients)
        for q in clients:
            try:
                q.put_nowait(line)
            except queue.Full:
                pass  # a slow browser drops lines instead of stalling the stream

    def subscribe(self):
        q = queue.Queue(maxsize=20000)
        with self.lock:
            backlog = [f"SOURCE,{self.source}"] + list(self.state) + list(self.points) + list(self.landmarks)
            if self.last_pose:
                backlog.append(self.last_pose)
            self.clients.append(q)
        return q, backlog

    def unsubscribe(self, q):
        with self.lock:
            if q in self.clients:
                self.clients.remove(q)


HUB = Hub()


def serial_source(port, log):
    import serial  # pyserial

    while True:
        try:
            with serial.Serial(port, 115200, timeout=0.2, write_timeout=0.5) as dev:
                HUB.writer = lambda text: dev.write((text + "\n").encode("ascii"))
                HUB.publish(f"LINK,connected,{port}")
                dev.write(b"map on\n")
                pending = b""
                while True:
                    chunk = dev.read(4096)
                    if not chunk:
                        continue
                    lines = (pending + chunk).split(b"\n")
                    pending = lines.pop()
                    for raw in lines:
                        line = raw.decode("ascii", errors="replace").strip()
                        if not line:
                            continue
                        if log:
                            log.write(f"{time.time():.3f} {line}\n")
                        if line.startswith("READY"):
                            dev.write(b"map on\n")  # the ESP32 rebooted
                        HUB.publish(line)
        except Exception as error:  # port missing, Bluetooth dropped: retry
            HUB.writer = None
            HUB.publish(f"LINK,lost,{type(error).__name__}")
            time.sleep(2)


def process_source(command, log):
    while True:
        proc = subprocess.Popen(command, stdout=subprocess.PIPE, text=True, encoding="utf-8", errors="replace",
                                cwd=os.path.dirname(HERE))
        HUB.publish("LINK,connected,simulation")
        try:
            for line in proc.stdout:
                line = line.strip()
                if line:
                    if log:
                        log.write(f"{time.time():.3f} {line}\n")
                    HUB.publish(line)
        except Exception as error:  # keep the demo alive; restart the simulation
            HUB.publish(f"LINK,lost,{type(error).__name__}")
        proc.kill()
        proc.wait()
        time.sleep(1)


def replay_source(path, rate):
    HUB.writer = lambda text: HUB.publish(f"NOTE,replay ignores '{text}'")
    while True:
        HUB.publish("RESET,replay," + os.path.basename(path))
        start_wall, start_log = time.time(), None
        with open(path, encoding="utf-8", errors="replace") as fh:
            for row in fh:
                stamp, _, line = row.rstrip("\n").partition(" ")
                try:
                    t = float(stamp)
                except ValueError:
                    continue
                start_log = t if start_log is None else start_log
                wait = (t - start_log) / rate - (time.time() - start_wall)
                if wait > 0:
                    time.sleep(wait)
                HUB.publish(line)
        time.sleep(2)


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            with open(VIEWER, "rb") as fh:
                body = fh.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            q, backlog = HUB.subscribe()
            try:
                # Batch lines into one SSE message (newline separated) to keep the browser fast.
                self.wfile.write(("data: " + "\ndata: ".join(backlog) + "\n\n").encode())
                while True:
                    batch = [q.get()]
                    deadline = time.time() + 0.03
                    while time.time() < deadline and len(batch) < 2000:
                        try:
                            batch.append(q.get(timeout=max(0.0, deadline - time.time())))
                        except queue.Empty:
                            break
                    self.wfile.write(("data: " + "\ndata: ".join(batch) + "\n\n").encode())
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
            finally:
                HUB.unsubscribe(q)
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != "/cmd":
            self.send_error(404)
            return
        command, error, status = "", "", 200
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if self.headers.get_content_type() != "application/json" or not 0 < length <= 256:
                raise ValueError
            body = json.loads(self.rfile.read(length))
            if not isinstance(body, str):
                raise ValueError
            command = body.strip(" ")
            if not 0 < len(command) <= MAX_COMMAND_BYTES or not all(" " <= c <= "~" for c in command):
                raise ValueError
        except ValueError:
            status, error = 400, "invalid_command"
        else:
            writer = HUB.writer
            if writer is None:
                status, error = 503, "not_connected"
            else:
                try:
                    writer(command)
                except (OSError, ValueError):
                    status, error = 503, "write_failed"
        response = json.dumps({"sent": status == 200, "command": command, "error": error}).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(response)))
        self.end_headers()
        self.wfile.write(response)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="ESP32 Bluetooth (or USB) COM port, e.g. COM14")
    source.add_argument("--sim", nargs="?", const="box_left,loop_walls,stairs_down,slalom,loop_posts",
                        help="simulated walk through these scenarios (needs Node.js)")
    source.add_argument("--replay", help="log written by --log")
    parser.add_argument("--rate", type=float, default=1.0, help="replay speed factor")
    parser.add_argument("--log", help="also save received lines here (for --replay)")
    parser.add_argument("--http", type=int, default=8765, help="viewer port (http://localhost:PORT)")
    args = parser.parse_args()

    log = open(args.log, "a", encoding="utf-8", buffering=1) if args.log else None
    if args.port:
        HUB.source = f"ESP32 {args.port}"
        target, targs = serial_source, (args.port, log)
    elif args.replay:
        HUB.source = f"replay {os.path.basename(args.replay)}"
        target, targs = replay_source, (args.replay, args.rate)
    else:
        HUB.source = f"simulation ({args.sim})"
        node = os.environ.get("NODE", "node")
        target, targs = process_source, ([node, os.path.join(HERE, "demo_sim_stream.js"), args.sim], log)
    threading.Thread(target=target, args=targs, daemon=True).start()

    server = http.server.ThreadingHTTPServer(("127.0.0.1", args.http), Handler)
    server.daemon_threads = True
    print(f"Viewer: http://localhost:{args.http}  (source: {HUB.source}; Ctrl+C to stop)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    sys.exit(main())
