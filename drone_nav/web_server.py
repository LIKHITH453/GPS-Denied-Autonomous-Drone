import threading
from flask import Flask, jsonify, request, send_from_directory
from flask_socketio import SocketIO, emit
import os

app = Flask(__name__)
app.config["SECRET_KEY"] = "drone_secret"
socketio = SocketIO(app, cors_allowed_origins="*", async_mode="threading")

WEB_DIR = os.path.join(os.path.dirname(__file__), "web")
_state = {}
_drone_system = None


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
            "status": None,
            "connected": False,
        }
        global _state
        _state = self.state
        self._thread = None
        self._running = False

    def push_state(self):
        socketio.emit("state", self.state)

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
    @app.route("/api/arm", methods=["POST"])
    def api_arm():
        if _drone_system and _drone_system.commander:
            _drone_system.commander.arm()
            return jsonify({"result": "armed"})
        return jsonify({"error": "not ready"}), 503

    @staticmethod
    @app.route("/api/disarm", methods=["POST"])
    def api_disarm():
        if _drone_system and _drone_system.commander:
            _drone_system.commander.disarm()
            return jsonify({"result": "disarmed"})
        return jsonify({"error": "not ready"}), 503

    @staticmethod
    @app.route("/api/takeoff", methods=["POST"])
    def api_takeoff():
        alt = request.json.get("altitude", 5.0) if request.is_json else 5.0
        if _drone_system and _drone_system.commander:
            _drone_system.commander.takeoff(alt)
            return jsonify({"result": "taking off"})
        return jsonify({"error": "not ready"}), 503

    @staticmethod
    @app.route("/api/land", methods=["POST"])
    def api_land():
        if _drone_system and _drone_system.commander:
            _drone_system.commander.land()
            return jsonify({"result": "landing"})
        return jsonify({"error": "not ready"}), 503

    @staticmethod
    @app.route("/api/waypoints", methods=["GET", "POST"])
    def api_waypoints():
        if request.method == "POST":
            data = request.json
            if _drone_system:
                _drone_system.mission.set_waypoints(data["waypoints"])
                return jsonify({"result": "waypoints updated"})
            return jsonify({"error": "not ready"}), 503
        if _drone_system:
            return jsonify({"waypoints": _drone_system.mission.waypoints})
        return jsonify({"error": "not ready"}), 503

    @staticmethod
    @app.route("/api/set_mode", methods=["POST"])
    def api_set_mode():
        mode = request.json.get("mode", "GUIDED")
        if _drone_system and _drone_system.commander:
            _drone_system.commander.set_mode(mode)
            return jsonify({"result": f"mode {mode}"})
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

    def stop(self):
        self._running = False
