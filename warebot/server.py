"""
warebot/server.py
=================
A tiny web server built only from the Python standard library.

The browser page is just a *viewer*: every AI algorithm runs here, in Python,
and the server sends back the results (paths, explored states, tours,
schedules) as JSON so the page can draw and animate them.

    GET  /                       the dashboard (web/index.html)
    GET  /api/info               algorithm names and properties
    POST /api/layout             generate a floor plan
    POST /api/search             Module 1 - one path-planning run (+ trace)
    POST /api/search/compare     Module 1 - all six algorithms
    POST /api/order              Module 2 - random customer order
    POST /api/picking            Module 2 - optimise one order
    POST /api/picking/compare    Module 2 - all methods on the same order
    POST /api/schedule/generate  Module 3 - create a shift of orders
    POST /api/schedule/solve     Module 3 - one CSP solver (+ trace)
    POST /api/schedule/compare   Module 3 - all solvers
"""
from __future__ import annotations

import json
import random
import threading
import time
import traceback
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

from . import picking, scheduling, search
from .warehouse import LAYOUT_KINDS, SIZES, Warehouse, generate_layout, random_order

WEB_DIR = (Path(__file__).resolve().parent.parent / "web").resolve()
MAX_TRACE_EVENTS = 150_000
SEARCH_LIMITS = {"IDS": 1_500_000}          # expansions; IDS repeats work, so it gets a bigger budget
CONTENT_TYPES = {".html": "text/html; charset=utf-8", ".js": "application/javascript; charset=utf-8",
                 ".css": "text/css; charset=utf-8", ".woff": "font/woff", ".woff2": "font/woff2",
                 ".svg": "image/svg+xml", ".png": "image/png", ".ico": "image/x-icon",
                 ".json": "application/json", ".txt": "text/plain; charset=utf-8"}


class ApiError(ValueError):
    """A problem with the request that the user can fix (shown in the page)."""


# --------------------------------------------------------------------- helpers
def _int(value, default, low=None, high=None):
    try:
        number = int(value)
    except (TypeError, ValueError):
        number = default
    if low is not None:
        number = max(low, number)
    if high is not None:
        number = min(high, number)
    return number


def _float_or_none(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if number > 0 else None


def _warehouse(data):
    if "layout" not in data:
        raise ApiError("missing floor plan")
    return Warehouse.from_dict(data["layout"])


def _cell(value):
    return (int(value[0]), int(value[1]))


def _encode_trace(trace, cols):
    """Compress the expansion trace: a cell (r, c) becomes the number r*cols + c."""
    encoded = []
    for event in trace[:MAX_TRACE_EVENTS]:
        if event[0] == "reset":
            encoded.append([-1, event[1]])
        else:
            state, added = event
            encoded.append([state[0] * cols + state[1], [a[0] * cols + a[1] for a in added]])
    return encoded, len(trace) > MAX_TRACE_EVENTS


def _round_history(history):
    return [[round(x, 4) if isinstance(x, float) else x for x in row] for row in history]


def _json_safe(value):
    if isinstance(value, float):
        return round(value, 6) if value == value and value not in (float("inf"), float("-inf")) else None
    if isinstance(value, dict):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(v) for v in value]
    return value


# --------------------------------------------------------------------- endpoints
def api_info(_data=None):
    return {
        "layouts": list(LAYOUT_KINDS), "sizes": list(SIZES),
        "search": {"algorithms": list(search.ALGORITHMS), "info": search.ALGORITHM_INFO,
                   "heuristics": list(search.HEURISTICS)},
        "picking": {"algorithms": list(picking.ALGORITHMS), "exact_max_k": picking.EXACT_MAX_K},
        "scheduling": {"solvers": list(scheduling.SOLVERS), "info": scheduling.SOLVER_INFO,
                       "difficulty": list(scheduling.DIFFICULTY)},
    }


def api_layout(data):
    kind = data.get("kind", "warehouse")
    size = data.get("size", "small")
    if kind not in LAYOUT_KINDS or size not in SIZES:
        raise ApiError("unknown floor type or size")
    wh = generate_layout(kind, size, _int(data.get("seed"), 7, 0))
    return {"layout": wh.to_dict(), "pick_cells": len(wh.pick_cells())}


def api_search(data):
    wh = _warehouse(data)
    algorithm = data.get("algorithm", "A*")
    if algorithm not in search.ALGORITHMS:
        raise ApiError(f"unknown algorithm {algorithm}")
    res = search.find_path(wh, _cell(data["start"]), _cell(data["goal"]), algorithm,
                           data.get("heuristic", "manhattan"), record_trace=bool(data.get("trace", True)),
                           max_expansions=SEARCH_LIMITS.get(algorithm, 2_000_000), time_limit=12)
    trace, truncated = _encode_trace(res.trace, wh.cols)
    return {"result": res.summary(), "path": res.path, "trace": trace, "trace_truncated": truncated}


def api_search_compare(data):
    wh = _warehouse(data)
    start, goal = _cell(data["start"]), _cell(data["goal"])
    results = []
    for name in search.ALGORITHMS:
        res = search.find_path(wh, start, goal, name, data.get("heuristic", "manhattan"),
                               max_expansions=SEARCH_LIMITS.get(name, 2_000_000), time_limit=10)
        results.append(dict(res.summary(), path=res.path))
    return {"results": results}


def api_order(data):
    wh = _warehouse(data)
    k = _int(data.get("k"), 8, 1, 40)
    picks = random_order(wh, k, random.Random(_int(data.get("seed"), 1)))
    return {"picks": picks}


def _picking_problem(data):
    wh = _warehouse(data)
    picks = [_cell(p) for p in data.get("picks", [])]
    if not picks:
        raise ApiError("create an order first")
    return picking.PickingProblem(wh, picks)


def _picking_params(raw):
    params = {}
    if _float_or_none(raw.get("iterations")):
        params["iterations"] = int(float(raw["iterations"]))
    if _float_or_none(raw.get("initial_temp")):
        params["initial_temp"] = float(raw["initial_temp"])
    cooling = _float_or_none(raw.get("cooling"))
    if cooling:
        if not 0 < cooling < 1:
            raise ApiError("the cooling rate must be between 0 and 1, for example 0.999")
        params["cooling"] = cooling
    if _float_or_none(raw.get("restarts")):
        params["restarts"] = _int(raw["restarts"], 20, 1, 500)
    return params


def _segments(prob):
    return {f"{i}-{j}": path for (i, j), path in prob._paths.items()}


def _tour_payload(prob, res):
    return {"result": res.summary(), "order": res.order,
            "route": prob.route(res.order) if res.order else [],
            "history": _round_history(res.history), "snapshots": res.snapshots,
            "extra": _json_safe(res.extra)}


def api_picking(data):
    prob = _picking_problem(data)
    algorithm = data.get("algorithm", "Simulated Annealing")
    if algorithm not in picking.ALGORITHMS:
        raise ApiError(f"unknown method {algorithm}")
    limit = picking.EXACT_MAX_K.get(algorithm)
    if limit and prob.k > limit:
        raise ApiError(f"{algorithm} explores up to k x 2^k states - use at most {limit} items "
                       f"(this order has {prob.k}), or pick a local-search method")
    params = _picking_params(data.get("params", {}))
    res = picking.optimise_order(prob, algorithm, seed=_int(data.get("seed"), 1), **params)
    payload = _tour_payload(prob, res)
    payload.update(segments=_segments(prob), points=prob.points,
                   matrix={"planner_calls": prob.planner_calls, "planner_expansions": prob.planner_expansions,
                           "ms": round(prob.matrix_ms, 2)})
    return payload


def api_picking_compare(data):
    prob = _picking_problem(data)
    params = _picking_params(data.get("params", {}))
    seed = _int(data.get("seed"), 1)
    results = []
    for name in picking.ALGORITHMS:
        limit = picking.EXACT_MAX_K.get(name)
        if limit and prob.k > limit:
            results.append({"algorithm": name, "status": f"skipped (k > {limit})", "cost": None,
                            "order": [], "route": []})
            continue
        res = picking.optimise_order(prob, name, seed=seed, **params)
        results.append(dict(res.summary(), order=res.order,
                            route=prob.route(res.order) if res.order else []))
    return {"results": results, "segments": _segments(prob), "points": prob.points}


def api_schedule_generate(data):
    wh = Warehouse.from_dict(data["layout"]) if data.get("layout") else None
    inst = scheduling.generate_instance(
        _int(data.get("n_orders"), 14, 2, 40), _int(data.get("n_robots"), 4, 1, len(scheduling.ROBOT_FLEET)),
        data.get("difficulty", "medium") if data.get("difficulty") in scheduling.DIFFICULTY else "medium",
        _int(data.get("seed"), 3), warehouse=wh)
    return {"instance": inst.to_dict(), "stats": scheduling.ScheduleCSP(inst).stats()}


def _schedule_payload(csp, res):
    assignment = [list(res.assignment[i]) if i in res.assignment else None for i in range(csp.n)]
    violations = csp.violations(res.assignment) if res.solved else []
    return {"result": _json_safe(res.summary()), "assignment": assignment, "violations": violations,
            "valid": res.solved and not violations}


def api_schedule_solve(data):
    inst = scheduling.SchedulingInstance.from_dict(data["instance"])
    csp = scheduling.ScheduleCSP(inst)
    algorithm = data.get("algorithm", "MAC (AC-3)")
    if algorithm not in scheduling.SOLVERS:
        raise ApiError(f"unknown solver {algorithm}")
    res = scheduling.solve(csp, algorithm, seed=_int(data.get("seed"), 1), record_trace=bool(data.get("trace")),
                           max_assignments=300_000, time_limit=10)
    payload = _schedule_payload(csp, res)
    payload["trace"] = res.trace
    payload["trace_truncated"] = len(res.trace) >= scheduling.TRACE_CAP
    return payload


def api_schedule_compare(data):
    inst = scheduling.SchedulingInstance.from_dict(data["instance"])
    results = []
    for name in scheduling.SOLVERS:
        csp = scheduling.ScheduleCSP(inst)
        res = scheduling.solve(csp, name, seed=_int(data.get("seed"), 1), max_assignments=200_000, time_limit=6)
        payload = _schedule_payload(csp, res)
        results.append(dict(payload["result"], valid=payload["valid"], assignment=payload["assignment"]))
    return {"results": results}


ROUTES = {
    "/api/info": api_info, "/api/layout": api_layout,
    "/api/search": api_search, "/api/search/compare": api_search_compare,
    "/api/order": api_order, "/api/picking": api_picking, "/api/picking/compare": api_picking_compare,
    "/api/schedule/generate": api_schedule_generate, "/api/schedule/solve": api_schedule_solve,
    "/api/schedule/compare": api_schedule_compare,
}


# --------------------------------------------------------------------- HTTP plumbing
class Handler(BaseHTTPRequestHandler):
    server_version = "WareBotAI/1.0"

    def _send(self, status, body, content_type):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_json(self, status, payload):
        self._send(status, json.dumps(payload, separators=(",", ":")).encode("utf-8"), "application/json")

    def do_GET(self):
        path = urlparse(self.path).path
        if path == "/api/info":
            return self._send_json(200, api_info())
        if path in ("", "/"):
            path = "/index.html"
        target = (WEB_DIR / path.lstrip("/")).resolve()
        if WEB_DIR not in target.parents or not target.is_file():
            return self._send(404, b"Not found", "text/plain; charset=utf-8")
        self._send(200, target.read_bytes(), CONTENT_TYPES.get(target.suffix, "application/octet-stream"))

    def do_POST(self):
        path = urlparse(self.path).path
        handler = ROUTES.get(path)
        if handler is None:
            return self._send_json(404, {"error": f"no such endpoint {path}"})
        try:
            length = int(self.headers.get("Content-Length") or 0)
            data = json.loads(self.rfile.read(length) or b"{}")
            t0 = time.perf_counter()
            payload = handler(data)
            payload["server_ms"] = round((time.perf_counter() - t0) * 1000, 2)
            self._send_json(200, payload)
        except (ApiError, ValueError, KeyError) as exc:
            self._send_json(400, {"error": str(exc)})
        except Exception as exc:                          # unexpected: show it in the console too
            traceback.print_exc()
            self._send_json(500, {"error": f"{type(exc).__name__}: {exc}"})

    def log_message(self, fmt, *args):                    # keep the console quiet
        pass


def make_server(port=8765, host="127.0.0.1"):
    """Bind to the first free port starting at `port`."""
    last_error = None
    for candidate in range(port, port + 25):
        try:
            server = ThreadingHTTPServer((host, candidate), Handler)
            server.daemon_threads = True
            return server
        except OSError as exc:
            last_error = exc
    raise OSError(f"no free port between {port} and {port + 24}: {last_error}")


def run(port=8765, open_browser=True):
    server = make_server(port)
    url = f"http://127.0.0.1:{server.server_address[1]}/"
    print("\n  WareBot AI is running.")
    print(f"  Open {url} in your browser (Chrome, Edge or Firefox).")
    print("  Press Ctrl+C here to stop the server.\n")
    if open_browser:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n  Stopped.")
    finally:
        server.server_close()
