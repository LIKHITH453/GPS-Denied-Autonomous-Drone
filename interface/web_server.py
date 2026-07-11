import threading
import os
import time
import logging
from flask import Flask, jsonify, request, send_from_directory
from flask_socketio import SocketIO, emit

from config import RATE_LIMIT_REQUESTS, RATE_LIMIT_WINDOW

logger = logging.getLogger(__name__)

app = Flask(__name__)
socketio = SocketIO(app, cors_allowed_origins="*", async_mode="threading")

WEB_DIR = os.path.join(os.path.dirname(__file__), "web")
_state = {}
_drone_system = None
_command_log = []
_rate_limit_buckets = {}
_rate_limit_lock = threading.Lock()


def _rate_limit():
    ip = request.remote_addr or "unknown"
    now = time.time()
    with _rate_limit_lock:
        bucket = _rate_limit_buckets.get(ip, [])
        bucket = [t for t in bucket if now - t < RATE_LIMIT_WINDOW]
        if len(bucket) >= RATE_LIMIT_REQUESTS:
            return False
        bucket.append(now)
        _rate_limit_buckets[ip] = bucket
    return True


def _rate_limited(f):
    from functools import wraps

    @wraps(f)
    def wrapper(*args, **kwargs):
        if not _rate_limit():
            return jsonify({"error": "rate limited"}), 429
        return f(*args, **kwargs)

    return wrapper


def _log_command(action, detail="", result="ok"):
    entry = {
        "time": time.strftime("%H:%M:%S"),
        "action": action,
        "detail": detail,
        "result": result,
        "ip": request.remote_addr or "?",
    }
    _command_log.append(entry)
    if len(_command_log) > 200:
        _command_log[:] = _command_log[-200:]
    logger.info("CMD %s %s -> %s from %s", action, detail, result, entry["ip"])


def _validate_number(val, default, lo=None, hi=None):
    try:
        v = float(val)
        if lo is not None and v < lo:
            return default
        if hi is not None and v > hi:
            return default
        return v
    except (TypeError, ValueError):
        return default


def _security_headers(resp):
    resp.headers["X-Content-Type-Options"] = "nosniff"
    resp.headers["X-Frame-Options"] = "DENY"
    resp.headers["X-XSS-Protection"] = "1; mode=block"
    resp.headers["Content-Security-Policy"] = (
        "default-src 'self'; "
        "script-src 'self' https://cdn.socket.io; "
        "style-src 'self' 'unsafe-inline'; "
        "connect-src 'self' ws: wss:; "
        "img-src 'self' data:; "
        "font-src 'self' data:; "
        "base-uri 'self'; "
        "form-action 'self'"
    )
    resp.headers["Referrer-Policy"] = "strict-origin-when-cross-origin"
    return resp


class WebServer:
    def __init__(self, drone_system):
        global _drone_system
        _drone_system = drone_system
        self.state = {
            "position": {"x": 0, "y": 0, "z": 0},
            "target": None,
            "battery": {"voltage": 0, "current": 0, "remaining": 0},
            "gps": None,
            "uwb": None,
            "lidar": [],
            "optical_flow_quality": 0,
            "status": None,
            "connected": False,
            "failsafe_level": "NOMINAL",
        }
        global _state
        _state = self.state
        self._thread = None
        self._running = False

    def push_state(self):
        socketio.emit("state", self.state)

    def get_command_log(self):
        return list(_command_log)

    @staticmethod
    @app.after_request
    def add_headers(resp):
        return _security_headers(resp)

    @staticmethod
    @app.route("/")
    def index():
        return send_from_directory(WEB_DIR, "index.html")

    @staticmethod
    @app.route("/<path:filename>")
    def static_files(filename):
        return send_from_directory(WEB_DIR, filename)

    @staticmethod
    @app.route("/api/status")
    def api_status():
        if _drone_system:
            return jsonify(_drone_system.get_status())
        return jsonify({"error": "no system"})

    @staticmethod
    @app.route("/api/state")
    def api_state():
        return jsonify(_state)

    @staticmethod
    @app.route("/api/log")
    def api_log():
        return jsonify(_command_log)

    @staticmethod
    @app.route("/api/arm", methods=["POST"])
    @_rate_limited
    def api_arm():
        if _drone_system and _drone_system.commander:
            try:
                _drone_system.commander.arm()
                _log_command("ARM")
                return jsonify({"result": "armed"})
            except Exception as e:
                _log_command("ARM", result=str(e))
                return jsonify({"error": str(e)}), 500
        return jsonify({"error": "not ready"}), 503

    @staticmethod
    @app.route("/api/disarm", methods=["POST"])
    @_rate_limited
    def api_disarm():
        if _drone_system and _drone_system.commander:
            try:
                _drone_system.commander.disarm()
                _log_command("DISARM")
                return jsonify({"result": "disarmed"})
            except Exception as e:
                _log_command("DISARM", result=str(e))
                return jsonify({"error": str(e)}), 500
        return jsonify({"error": "not ready"}), 503

    @staticmethod
    @app.route("/api/takeoff", methods=["POST"])
    @_rate_limited
    def api_takeoff():
        data = request.get_json(silent=True) or {}
        alt = _validate_number(data.get("altitude"), 5.0, 1.0, 30.0)
        if _drone_system and _drone_system.commander:
            try:
                _drone_system.commander.takeoff(alt)
                _log_command("TAKEOFF", f"alt={alt:.1f}m")
                return jsonify({"result": "taking off", "altitude": alt})
            except Exception as e:
                _log_command("TAKEOFF", result=str(e))
                return jsonify({"error": str(e)}), 500
        return jsonify({"error": "not ready"}), 503

    @staticmethod
    @app.route("/api/land", methods=["POST"])
    @_rate_limited
    def api_land():
        if _drone_system and _drone_system.commander:
            try:
                _drone_system.commander.land()
                _log_command("LAND")
                return jsonify({"result": "landing"})
            except Exception as e:
                _log_command("LAND", result=str(e))
                return jsonify({"error": str(e)}), 500
        return jsonify({"error": "not ready"}), 503

    @staticmethod
    @app.route("/api/set_mode", methods=["POST"])
    @_rate_limited
    def api_set_mode():
        data = request.get_json(silent=True) or {}
        mode = str(data.get("mode", "GUIDED")).upper()
        valid_modes = {
            "GUIDED",
            "STABILIZE",
            "LAND",
            "LOITER",
            "RTL",
            "ALT_HOLD",
            "POSHOLD",
        }
        if mode not in valid_modes:
            return jsonify({"error": f"invalid mode: {mode}"}), 400
        if _drone_system and _drone_system.commander:
            try:
                _drone_system.commander.set_mode(mode)
                _log_command("SET_MODE", mode)
                return jsonify({"result": f"mode {mode}"})
            except Exception as e:
                _log_command("SET_MODE", mode, result=str(e))
                return jsonify({"error": str(e)}), 500
        return jsonify({"error": "not ready"}), 503

    @staticmethod
    @app.route("/api/waypoints", methods=["GET", "POST"])
    @_rate_limited
    def api_waypoints():
        if request.method == "POST":
            data = request.get_json(silent=True) or {}
            wps = data.get("waypoints", [])
            if not isinstance(wps, list):
                return jsonify({"error": "waypoints must be a list"}), 400
            cleaned = []
            for i, wp in enumerate(wps):
                if not isinstance(wp, dict):
                    continue
                x = _validate_number(wp.get("x"), None, -500, 500)
                y = _validate_number(wp.get("y"), None, -500, 500)
                z = _validate_number(wp.get("z"), 5.0, 0.5, 100)
                yaw = _validate_number(wp.get("yaw"), 0.0, -180, 360)
                if x is not None and y is not None:
                    cleaned.append({"x": x, "y": y, "z": z, "yaw": yaw})
            if _drone_system:
                _drone_system.mission.set_waypoints(cleaned)
                _log_command("SET_WAYPOINTS", f"{len(cleaned)} points")
                return jsonify({"result": f"{len(cleaned)} waypoints set"})
            return jsonify({"error": "not ready"}), 503
        if _drone_system:
            return jsonify({"waypoints": _drone_system.mission.waypoints})
        return jsonify({"error": "not ready"}), 503

    @staticmethod
    @socketio.on("connect")
    def handle_connect():
        emit("status", {"connected": True})

    def start(self, host="0.0.0.0", port=5000, debug=False):
        self._running = True
        self._thread = threading.Thread(
            target=socketio.run,
            args=(app,),
            kwargs={
                "host": host,
                "port": port,
                "debug": debug,
                "allow_unsafe_werkzeug": True,
            },
            daemon=True,
        )
        self._thread.start()
        logger.info("Web server started on %s:%s", host, port)

    def stop(self):
        self._running = False
