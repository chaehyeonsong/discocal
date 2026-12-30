"""Browser based review of the mono and stereo calibration (option `visualize: true`).

Serves one page on a local port: check the detections, leave out bad images, calibrate, see the result.
Only the python standard library is used for the server, so no display or GUI library is required.
"""
import contextlib
import json
import math
import os
import sys
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import yaml

import pydiscocal

DEFAULT_PORT = 8765
THUMBNAIL_WIDTH = 480


class RequestError(Exception):
    """Problem that is shown to the user on the page."""


class Review:
    """Common part of the reviews. Images are identified by their index in self.images."""
    kind = None

    def __init__(self, calibration):
        self.calibration = calibration
        self.images = []        # shown on the page
        self.result_paths = []  # drawn detection of each image
        self.calibrated = False
        self.lock = threading.Lock()  # one calibration or evaluation at a time

    def _add_image(self, detection, **position):
        self.images.append({"id": len(self.images), "name": os.path.basename(detection.image_path),
                            "detected": detection.detected, **position})
        self.result_paths.append(detection.result_path)

    def state(self):
        return {"kind": self.kind, "images": self.images, "evaluation": False}

    def calibrate(self, excluded):
        excluded = {int(i) for i in excluded}
        used = [image for image in self.images if image["detected"] and image["id"] not in excluded]
        with self.lock:
            return self._calibrate(used, excluded)

    def _calibrate(self, used, excluded):
        """Return {"summary": text, "tables": [{"columns": [...], "rows": [[...]]}]}"""
        raise NotImplementedError

    def uncertainty_map(self):
        return None

    def evaluate(self):
        raise RequestError("There is no calibration result to evaluate.")

    def thumbnail(self, index):
        return pydiscocal.thumbnail(self.result_paths[index], THUMBNAIL_WIDTH)


class MonoReview(Review):
    kind = "mono"

    def __init__(self, calibration, config, evaluate):
        super().__init__(calibration)
        for detection in calibration.detections:
            self._add_image(detection)
        self.n_d = config["camera"]["n_d"]
        options = config["options"]
        self.fix_intrinsic = bool(options.get("fix_intrinsic", False))
        # the uncertainty map needs estimated intrinsics
        self.evaluation = bool(options.get("evaluation", False)) and not self.fix_intrinsic
        self.evaluate_params = evaluate
        self.map_path = None
        self.min_images = max(5, 4 + self.n_d)

    def state(self):
        return {**super().state(), "min_images": self.min_images, "evaluation": self.evaluation}

    def _read_params(self):
        return _read_yaml(self.calibration.results_path + "intrinsic_parameters.yaml")

    def _calibrate(self, used, excluded):
        if len(used) < self.min_images:
            raise RequestError(f"At least {self.min_images} images are needed, but only {len(used)} are selected.")
        self.map_path = None
        self.calibration.calibrate(sorted(excluded))
        self.calibrated = True
        saved = f"Files are saved in {self.calibration.results_path}"
        if self.fix_intrinsic:
            return {"summary": f"{len(used)} images used. Intrinsic parameters are fixed; only the poses were estimated. {saved}",
                    "tables": []}
        params = self._read_params()
        rows = [[name, _format(params.get(name), _digits(name)), _format(params.get("s" + name), _digits(name), 2)]
                for name in _param_names(self.n_d)]
        return {"summary": f"{len(used)} images used. Reprojection error: {_format(params.get('reprojection_error'), 4)} px. {saved}",
                "tables": [{"columns": ["Parameter", "Value", "± 2σ"], "rows": rows}]}

    def uncertainty_map(self):
        return self.map_path

    def evaluate(self):
        with self.lock:
            if not (self.evaluation and self.calibrated):
                return super().evaluate()
            print("Start evaluation ...", flush=True)
            result = self.evaluate_params(self._read_params())
            self.map_path = result.pop("path")
            print("End evaluation ...", flush=True)
            return result


class StereoReview(Review):
    kind = "stereo"

    def __init__(self, calibration, config):
        super().__init__(calibration)
        self.detections = calibration.detections  # [camera][scene]
        self.config = config
        for scene in range(len(self.detections[0])):
            for camera in range(len(self.detections)):
                self._add_image(self.detections[camera][scene], camera=camera, scene=scene)

    def state(self):
        folders = [os.path.basename(os.path.normpath(c["img_dir"])) for c in self.config["cameras"]]
        return {**super().state(), "cameras": [f"camera{i} ({folder})" for i, folder in enumerate(folders)]}

    def _calibrate(self, used, excluded):
        n_camera = len(self.detections)
        scenes = [{image["scene"] for image in used if image["camera"] == camera} for camera in range(n_camera)]
        shared = [scenes[0] & scenes[camera] for camera in range(1, n_camera)]
        if not any(shared):
            raise RequestError("At least one scene is needed that is selected for both camera0 and another camera.")
        self.calibration.calibrate([(image["camera"], image["scene"]) for image in self.images if image["id"] in excluded])
        self.calibrated = True

        names = ["r_x", "r_y", "r_z", "t_x", "t_y", "t_z"]
        poses = [[f"camera{i + 1}", str(len(shared[i]))] + ([_format(v, 4) for v in pose] or ["failed"] + ["–"] * 5)
                 for i, pose in enumerate(self.calibration.relative_poses)]
        tables = [{"title": "Relative poses in camera0 coordinates (rotation vector in rad, translation in the unit of distance)",
                   "columns": ["", "Scenes"] + names, "rows": poses}]
        path = self.calibration.results_path
        if self.config["options"].get("full_optimize", False):
            params = [_read_yaml(f"{path}camera{i}_intrinsic.yaml") for i in range(n_camera)]
            rows = [[name] + [_format(p.get(name), _digits(name)) for p in params]
                    for name in _param_names(max(c["n_d"] for c in self.config["cameras"]))]
            tables.append({"title": "Optimized intrinsic parameters",
                           "columns": ["Parameter"] + [f"camera{i}" for i in range(n_camera)], "rows": rows})
        return {"summary": f"{len(set.union(*shared))} scenes used. Files are saved in {os.path.abspath(path)}", "tables": tables}


def _read_yaml(path):
    with open(path, "r") as f:
        return yaml.full_load(f)


def _param_names(n_d):
    return ["fx", "fy", "cx", "cy", "skew"] + [f"d{i + 1}" for i in range(n_d)]


def _digits(param_name):
    return 5 if param_name[0] == "d" else 3


def _format(value, digits, scale=1):
    if not isinstance(value, (int, float)) or not math.isfinite(value):
        return "–"
    return f"{value * scale:.{digits}f}"


def _resource(name):
    # PyInstaller unpacks the data files to sys._MEIPASS
    base = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(base, name), "rb") as f:
        return f.read()


def _make_handler(review):
    page = _resource("review.html")

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, body, content_type, status=200):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _send_json(self, data, status=200):
            self._send(json.dumps(data).encode(), "application/json", status)

        def _send_file(self, path):
            with open(path, "rb") as f:
                self._send(f.read(), "image/png")

        def do_GET(self):
            path = self.path.split("?")[0]
            try:
                if path == "/":
                    return self._send(page, "text/html; charset=utf-8")
                if path == "/api/state":
                    return self._send_json(review.state())
                if path == "/uncertainty.png" and review.uncertainty_map():
                    return self._send_file(review.uncertainty_map())
                # images are addressed by index only, never by a path from the request
                kind, _, index = path[1:].partition("/")
                if kind in ("image", "thumbnail") and index.isdigit() and int(index) < len(review.images):
                    if kind == "image":
                        return self._send_file(review.result_paths[int(index)])
                    return self._send(review.thumbnail(int(index)), "image/jpeg")
                self._send_json({"error": "Not found"}, 404)
            except (BrokenPipeError, ConnectionResetError):
                pass  # the page was closed or reloaded

        def do_POST(self):
            # other web pages cannot send this content type without permission of this server
            if self.headers.get("Content-Type") != "application/json":
                return self._send_json({"error": "Content-Type must be application/json"}, 415)
            body = self.rfile.read(int(self.headers.get("Content-Length") or 0))
            try:
                if self.path == "/api/calibrate":
                    self._send_json(review.calibrate(json.loads(body)["excluded"]))
                elif self.path == "/api/evaluate":
                    self._send_json(review.evaluate())
                elif self.path == "/api/finish":
                    self._send_json({})
                    threading.Thread(target=self.server.shutdown).start()
                else:
                    self._send_json({"error": "Not found"}, 404)
            except (BrokenPipeError, ConnectionResetError):
                pass
            except RequestError as e:
                self._send_json({"error": str(e)}, 400)
            except Exception as e:
                print(f"Error: {e!r}", flush=True)
                self._send_json({"error": f"Failed: {e!r}"}, 500)

    return Handler


def _start_server(host, port, handler):
    if port is not None:
        return ThreadingHTTPServer((host, port), handler)
    try:
        return ThreadingHTTPServer((host, DEFAULT_PORT), handler)
    except OSError:  # default port is in use: take any free one
        return ThreadingHTTPServer((host, 0), handler)


@contextlib.contextmanager
def _system_library_path():
    """PyInstaller points LD_LIBRARY_PATH to the bundled libraries, which must not be used by the browser."""
    bundled = os.environ.get("LD_LIBRARY_PATH")
    original = os.environ.get("LD_LIBRARY_PATH_ORIG")
    if getattr(sys, "frozen", False):
        os.environ.pop("LD_LIBRARY_PATH", None)
        if original is not None:
            os.environ["LD_LIBRARY_PATH"] = original
    try:
        yield
    finally:
        if bundled is not None:
            os.environ["LD_LIBRARY_PATH"] = bundled


def _open_browser(url):
    has_display = os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
    if sys.platform.startswith("linux") and not has_display:
        return  # over ssh or in docker: the user opens the printed address
    with _system_library_path():
        try:
            webbrowser.open(url)
        except Exception:
            pass


def add_arguments(parser):
    parser.add_argument(
        "--port", type=int, default=None,
        help=f"Port of the review page if visualize is true (default: {DEFAULT_PORT}, or a free one if it is in use)"
    )
    parser.add_argument(
        "--host", default="127.0.0.1",
        help="Address the review page listens on. Use 0.0.0.0 to reach it from outside, e.g. from a docker container"
    )


def serve(review, host="127.0.0.1", port=None):
    """Serve the review page until the user presses Finish (or Ctrl+C)."""
    server = _start_server(host, port, _make_handler(review))
    server.daemon_threads = True
    name = "localhost" if host in ("127.0.0.1", "0.0.0.0") else host
    url = f"http://{name}:{server.server_address[1]}/"
    print(f"\nReview the detections in a web browser: {url}")
    print("Press Finish on the page (or Ctrl+C here) to quit.", flush=True)
    _open_browser(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print()
    finally:
        server.server_close()
    if review.calibrated:
        print("Results are saved at: " + review.calibration.results_path)
    else:
        print("Finished without calibration.")
