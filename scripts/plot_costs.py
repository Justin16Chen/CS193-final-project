#!/usr/bin/env python3
"""Plot the planner's cost grid for tuning controller_params.yaml.

Modes
  plot_costs.py              snapshot the latest grid to a PNG and show it
  plot_costs.py --video      live window that follows the planner
  plot_costs.py --reload     push controller_params.yaml to the controller, replan, snapshot

Panels (--plots, default 123456)
  1 total   2 dist_cost   3 away_from_goal_cost   4 diff_from_prev_output_cost
  5 diff_from_preferred_speed_cost   6 scene   7 slices through the chosen cell
  Panels are drawn left to right in the order given: the first three on the top
  row, the next three below them, and a seventh in a tall column on the right.
  Unused rows/columns are dropped.  e.g.  --plots 1267   --plots 1 2 6 7

--size N  draws the window (and the PNG) at N% of the normal size, 50..150.
"""
import argparse
import os
import signal
import sys
import time

import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, FancyArrow

import yaml
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rcl_interfaces.srv import SetParameters
from std_srvs.srv import Trigger
from crowd_interfaces.msg import CostGrid

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_OUT_DIR = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "crowd_sim", "tuning"))
DEFAULT_PARAMS = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "crowd_sim", "config", "controller_params.yaml"))
CONTROLLER = "/controller"
PARAM_PREFIX = "predict_params."
AGENT_RADIUS = 0.2      # matches person_radius in crowd_params.yaml
KART_HALF_LEN = 0.33    # chassis is 0.667 x 0.333

# panel id -> (CostGrid field or special name, title)
PANELS = {
    1: ("total", "total"),
    2: ("dist", "dist_cost"),
    3: ("away_from_goal", "away_from_goal_cost"),
    4: ("diff_from_prev", "diff_from_prev_output_cost"),
    5: ("diff_from_preferred", "diff_from_preferred_speed_cost"),
    6: ("scene", "scene"),
    7: ("slice", "slices through the chosen cell"),
}
DEFAULT_PLOTS = [1, 2, 3, 4, 5, 6]

# layout, in inches at --size 100: grid cells, the tall right column, and the
# text margins (margins stay in inches so labels keep their room at any size)
CELL_W, CELL_H, RIGHT_W = 5.0, 3.7, 5.4
MARGIN_L, MARGIN_R, MARGIN_B, MARGIN_T = 0.75, 0.3, 0.6, 0.95
MIN_W = 10.5
WSPACE, HSPACE = 0.5, 0.45
SAVE_DPI = 110

GRID_QOS = QoSProfile(depth=1,
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


# ----------------------------------------------------------------------------- ROS side

def load_predict_params(yaml_path):
    with open(yaml_path) as f:
        doc = yaml.safe_load(f)
    try:
        section = doc["controller"]["ros__parameters"]["predict_params"]
    except (KeyError, TypeError):
        raise SystemExit(f"{yaml_path}: expected controller.ros__parameters.predict_params")
    return [Parameter(PARAM_PREFIX + k, Parameter.Type.DOUBLE, float(v)) for k, v in section.items()]


# helper function call a request from a client with proper error handling
def call(node, client, request, what, timeout_s):
    if not client.wait_for_service(timeout_sec=timeout_s):
        raise SystemExit(f"{what}: service {client.srv_name} not available")
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_s)
    if not future.done():
        raise SystemExit(f"{what}: no response within {timeout_s:.0f}s")
    return future.result()


# python ros2 node that subscribes to cost_grid
class GridSource:
    def __init__(self):
        self.node = Node("plot_costs")
        self.inbox = []
        self.node.create_subscription(CostGrid, "cost_grid", self.inbox.append, GRID_QOS)

    # drains stale cost grid messages
    def drain(self, seconds):
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.inbox.clear()

    # reads the new controller params from the controller_params.yaml file
    # and calls the SetParameters request that ROS2 provides to update the params
    # of the controller node
    def reload(self, yaml_path, timeout_s):
        """Push predict_params.* to the controller and ask it to replan from its last scan."""
        self.drain(0.5)  # the cached (stale) grid arrives on subscribe; never plot it as the reload result
        params = load_predict_params(yaml_path)
        set_cli = self.node.create_client(SetParameters, CONTROLLER + "/set_parameters")
        req = SetParameters.Request(parameters=[p.to_parameter_msg() for p in params])
        res = call(self.node, set_cli, req, "set_parameters", timeout_s)
        failed = [p.name for p, r in zip(params, res.results) if not r.successful]
        if failed:
            raise SystemExit("controller rejected parameters: " + ", ".join(failed))
        print(f"pushed {len(params)} predict_params to {CONTROLLER}")
        replan_cli = self.node.create_client(Trigger, CONTROLLER + "/replan")
        res = call(self.node, replan_cli, Trigger.Request(), "replan", timeout_s)
        if not res.success:
            raise SystemExit(f"replan failed: {res.message}")
        print(f"replanned: {res.message}")

    # waits for a new cost grid message for up to timeout_s seconds
    # returns None if none arrives
    def wait(self, timeout_s):
        deadline = time.monotonic() + timeout_s
        while not self.inbox and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return self.latest()

    # drain all from the ros2 side into self.inbox and return the most recent
    def poll(self):
        for _ in range(50):
            before = len(self.inbox)
            rclpy.spin_once(self.node, timeout_sec=0.0)
            if len(self.inbox) == before:
                break
        return self.latest()

    # pulls the most recent and clears it
    def latest(self):
        if not self.inbox:
            return None
        msg = self.inbox[-1]
        self.inbox.clear()
        return msg

    def close(self):
        self.node.destroy_node()


# ----------------------------------------------------------------------------- geometry

# used for drawing the arced paths in the scene panel
def arc_points(x, y, yaw, speed, ang_vel, horizon, n=40):
    t = np.linspace(0.0, horizon, n)
    if abs(ang_vel) < 1e-5:
        lx, ly = speed * t, np.zeros_like(t)
    else:
        r = speed / ang_vel
        th = ang_vel * t
        lx, ly = r * np.sin(th), r * (1 - np.cos(th))
    c, s = np.cos(yaw), np.sin(yaw)
    return x + c * lx - s * ly, y + s * lx + c * ly


def sim_time(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def cell_edges(v):
    step = v[1] - v[0] if len(v) > 1 else 1.0
    return np.concatenate([v - step / 2, [v[-1] + step / 2]])


def parse_plots(tokens):
    """'1267', '1 2 6 7' or '1,2,6,7' -> [1, 2, 6, 7]; validates ids, duplicates and count."""
    digits = "".join(tokens).replace(",", "").replace(" ", "")
    if not digits:
        raise argparse.ArgumentTypeError("--plots needs at least one panel id")
    ids = []
    for ch in digits:
        if not ch.isdigit() or int(ch) not in PANELS:
            raise argparse.ArgumentTypeError(f"--plots: '{ch}' is not a panel id (1-7)")
        if int(ch) in ids:
            raise argparse.ArgumentTypeError(f"--plots: panel {ch} given twice")
        ids.append(int(ch))
    return ids


def layout_for(n):
    """(rows, cols, has_right_column) for n panels: the first six fill a row-major
    grid of up to 2x3, a seventh takes a column on the right spanning both rows."""
    if n > 7:
        raise ValueError("at most 7 panels")
    cols = min(n, 3)
    rows = 1 if n <= 3 else 2
    return rows, cols, n == 7


# ----------------------------------------------------------------------------- figure

class CostFigure:
    """Builds the figure once and updates artists in place for each new grid.

    live=False: every update is followed by a normal full draw.
    live=True:  after the first full draw the static parts (axes frames, ticks,
                legends) are cached and each frame restores them and draws only the
                dynamic artists (blitting). Colorbars and the slice axes are drawn
                as whole axes every frame, so color scales and the slice range can
                change without a full redraw; a full draw happens again only when
                the grid shape changes or the window is resized.
    """

    def __init__(self, map_range, plots=DEFAULT_PLOTS, scale=1.0, live=False):
        self.map_range = map_range
        self.plots = list(plots)
        self.scale = scale
        self.live = live
        rows, cols, right = layout_for(len(self.plots))
        self.rows, self.cols, self.right = rows, cols, right
        w_in = MARGIN_L + MARGIN_R + cols * CELL_W + (RIGHT_W if right else 0.0)
        w_in = max(w_in, MIN_W)   # the header needs some width even for one panel
        # the header is two lines when the figure is wide enough, four otherwise
        self.wide_header = w_in >= 16.0
        margin_t = MARGIN_T if self.wide_header else MARGIN_T + 0.45
        if any(self.plots[i] == 7 for i in (0, 1, 2, 6) if i < len(self.plots)):
            margin_t += 0.3       # the slice panel's top axis (speed) sits above its title
        h_in = MARGIN_B + margin_t + rows * CELL_H
        # --size scales the whole picture uniformly: figure and text (the title,
        # label, tick and legend sizes are all relative to font.size)
        matplotlib.rcParams["font.size"] = matplotlib.rcParamsDefault["font.size"] * scale
        self.fig = plt.figure(figsize=(w_in * scale, h_in * scale))
        self.fig.subplots_adjust(left=MARGIN_L / w_in, right=1 - MARGIN_R / w_in,
                                 bottom=MARGIN_B / h_in, top=1 - margin_t / h_in,
                                 wspace=WSPACE, hspace=HSPACE)
        self.shape = None
        self.images, self.stars, self.titles, self.cbars = {}, {}, {}, {}
        self.ax_map = self.ax_slice = None
        self.map_artists = []
        self.background = None
        self.need_full = True
        if live:
            self.fig.canvas.mpl_connect("resize_event", lambda e: self._invalidate())

    def _invalidate(self):
        self.need_full = True

    # -- layout -------------------------------------------------------------
    def _slot_axes(self):
        """One axes per requested panel, in the order given."""
        rows, cols, right = self.rows, self.cols, self.right
        ratios = [1.0] * cols + ([RIGHT_W / CELL_W] if right else [])
        gs = self.fig.add_gridspec(rows, cols + int(right), width_ratios=ratios)
        axes = []
        for i, _ in enumerate(self.plots):
            if i == 6:
                axes.append(self.fig.add_subplot(gs[:, cols]))
            else:
                axes.append(self.fig.add_subplot(gs[i // 3, i % 3]))
        return axes

    def _build(self, msg):
        self.fig.clf()
        self.images, self.stars, self.titles, self.cbars = {}, {}, {}, {}
        self.ax_map = self.ax_slice = None
        self.map_artists = []
        speeds = np.asarray(msg.speeds)
        ang_deg = np.degrees(np.asarray(msg.ang_vels))
        n_s, n_a = len(speeds), len(ang_deg)
        extent = [cell_edges(ang_deg)[0], cell_edges(ang_deg)[-1],
                  cell_edges(speeds)[0], cell_edges(speeds)[-1]]

        for pid, ax in zip(self.plots, self._slot_axes()):
            field, label = PANELS[pid]
            if field == "scene":
                self._build_map(ax)
            elif field == "slice":
                self._build_slice(ax, extent)
            else:
                self._build_heatmap(ax, field, label, n_s, n_a, extent)

        self.suptitle = self.fig.suptitle("", fontsize=11 * self.scale)
        self.suptitle.set_animated(self.live)
        self.shape = (n_s, n_a)
        self.speeds, self.ang_deg = speeds, ang_deg
        self.need_full = True

    def _build_heatmap(self, ax, field, label, n_s, n_a, extent):
        im = ax.imshow(np.zeros((n_s, n_a)), origin="lower", aspect="auto",
                       extent=extent, cmap="viridis", animated=self.live)
        cbar = self.fig.colorbar(im, ax=ax, shrink=0.85)
        cbar.ax.set_animated(self.live)   # redrawn whole each frame so its ticks can follow the data
        (star,) = ax.plot([], [], marker="*", color="red", markersize=14 * self.scale,
                          markeredgecolor="white", linestyle="none", animated=self.live)
        ax.set_xlabel("angular velocity [deg/s]")
        ax.set_ylabel("speed [m/s]")
        self.images[field] = im
        self.stars[field] = star
        self.cbars[field] = cbar
        self.titles[field] = ax.set_title(label)
        self.titles[field].set_animated(self.live)

    def _build_slice(self, ax, extent):
        # the whole axes (and its twin) is redrawn each frame in live mode, so the
        # lines inside stay non-animated: Axes.draw skips animated children
        self.ax_slice = ax
        (self.slice_w,) = ax.plot([], [])
        ax.set_xlabel("angular velocity [deg/s]")
        ax.set_ylabel("total cost")
        ax.set_xlim(extent[0], extent[1])
        self.ax_slice2 = ax.twiny()
        (self.slice_v,) = self.ax_slice2.plot([], [], color="tab:orange")
        self.ax_slice2.set_xlabel("speed [m/s]")
        self.ax_slice2.set_xlim(extent[2], extent[3])
        ax.set_title(PANELS[7][1])
        self.slice_legend = ax.legend([self.slice_w, self.slice_v], ["", ""], loc="upper right")
        ax.set_animated(self.live)
        self.ax_slice2.set_animated(self.live)

    def _build_map(self, ax):
        # top-down map, kart-centred so its limits never change
        R = self.map_range
        self.ax_map = ax
        ax.set_aspect("equal")
        ax.grid(True, alpha=0.3)
        ax.set_xlim(-R, R)
        ax.set_ylim(-R, R)
        ax.set_xlabel("x relative to kart [m]  (world axes)")
        ax.set_ylabel("y relative to kart [m]")
        handles = [
            Line2D([], [], color="tab:green", lw=2.5, label="chosen path (horizon)"),
            Line2D([], [], color="grey", lw=1.5, ls=":", label="previous command"),
            Line2D([], [], color="tab:red", ls="--", lw=1, label="agent predicted path"),
            Line2D([], [], color="darkred", lw=1.5, label="agent velocity (1 s)"),
            Line2D([], [], marker="X", color="tab:purple", ls="none", ms=10, label="goal"),
        ]
        ax.legend(handles=handles, loc="upper left", fontsize=8 * self.scale)
        self.map_title = ax.set_title("scene")
        self.map_title.set_animated(self.live)
        self.map_artists = []

    # -- per-message update -------------------------------------------------
    def update(self, msg):
        n_s, n_a = len(msg.speeds), len(msg.ang_vels)
        if self.shape != (n_s, n_a):
            self._build(msg)
        speeds, ang_deg = self.speeds, self.ang_deg
        bs, ba = msg.best_speed_idx, msg.best_ang_vel_idx

        for field, im in self.images.items():
            g = np.asarray(getattr(msg, field), dtype=float).reshape(n_s, n_a)
            im.set_data(g)
            lo, hi = float(g.min()), float(g.max())
            if hi - lo < 1e-12:
                im.set_clim(lo - 0.1, hi + 0.1)   # flat panel: keep a sane color scale
            else:
                im.set_clim(lo, hi)
            self.stars[field].set_data([ang_deg[ba]], [speeds[bs]])
            self.titles[field].set_text(f"{PANELS_BY_FIELD[field]}  (min {lo:.3g}, max {hi:.3g})")

        if self.ax_slice is not None:
            total = np.asarray(msg.total, dtype=float).reshape(n_s, n_a)
            row, col = total[bs, :], total[:, ba]
            self.slice_w.set_data(ang_deg, row)
            self.slice_v.set_data(speeds, col)
            lo, hi = float(min(row.min(), col.min())), float(max(row.max(), col.max()))
            span = max(hi - lo, 1e-6)
            self.ax_slice.set_ylim(lo - 0.05 * span, hi + 0.05 * span)
            texts = self.slice_legend.get_texts()
            texts[0].set_text(f"total @ speed={speeds[bs]:.2f}")
            texts[1].set_text(f"total @ ang_vel={ang_deg[ba]:.1f} deg/s")

        if self.ax_map is not None:
            self._draw_map(msg)

        parts = [
            f"sim t = {sim_time(msg):.3f} s   |   robot ({msg.robot_x:.2f}, {msg.robot_y:.2f}) "
            f"yaw {np.degrees(msg.robot_yaw):.1f} deg   |   goal ({msg.goal_x:.2f}, {msg.goal_y:.2f})",
            f"{msg.num_agents} agents   |   chosen: speed {speeds[bs]:.2f} m/s, "
            f"ang vel {ang_deg[ba]:.1f} deg/s   |   prev: {msg.prev_speed:.2f} m/s, "
            f"{np.degrees(msg.prev_ang_vel):.1f} deg/s",
            f"weights: dist {msg.dist_cost_weight:g}   away_from_goal {msg.away_from_goal_weight:g}   "
            f"diff_from_prev {msg.diff_from_prev_weight:g}   diff_from_preferred {msg.diff_from_preferred_weight:g}",
            f"ahead {msg.ahead_time:g} s   ignore_dist {msg.ignore_dist_threshold:g} m",
        ]
        sep = "   |   " if self.wide_header else "\n"
        self.suptitle.set_text(sep.join(parts[:2]) + "\n" + sep.join(parts[2:]))

    def _draw_map(self, msg):
        ax = self.ax_map
        for a in self.map_artists:
            a.remove()
        self.map_artists = []

        def add(artist):
            artist.set_animated(self.live)
            self.map_artists.append(artist)
            return artist

        def line(x, y, **kw):
            (ln,) = ax.plot(x, y, **kw)
            return add(ln)

        def arrow(x0, y0, dx, dy, color, lw, head):
            # a plain polygon arrow: much cheaper to build than FancyArrowPatch
            return add(ax.add_patch(FancyArrow(x0, y0, dx, dy, width=0.02 * lw, head_width=head,
                                               head_length=1.3 * head, length_includes_head=True,
                                               color=color, lw=0)))

        rx, ry, yaw = msg.robot_x, msg.robot_y, msg.robot_yaw
        T = msg.ahead_time
        speeds = np.asarray(msg.speeds)
        ang = np.asarray(msg.ang_vels)
        v_best, w_best = speeds[msg.best_speed_idx], ang[msg.best_ang_vel_idx]

        # agents (kart-relative coordinates): body, 1 s velocity arrow, predicted path over the horizon
        ax_, ay_ = np.asarray(msg.agent_x) - rx, np.asarray(msg.agent_y) - ry
        vx, vy = np.asarray(msg.agent_vx), np.asarray(msg.agent_vy)
        for i in range(len(ax_)):
            px, py = ax_[i], ay_[i]
            add(ax.add_patch(Circle((px, py), AGENT_RADIUS, color="tab:red", alpha=0.6)))
            line([px, px + vx[i] * T], [py, py + vy[i] * T], color="tab:red", linestyle="--", linewidth=1)
            line([px + vx[i] * T], [py + vy[i] * T], marker="o", markersize=4, color="tab:red",
                 alpha=0.5, linestyle="none")
            speed = float(np.hypot(vx[i], vy[i]))
            if speed > 1e-3:
                arrow(px, py, vx[i], vy[i], "darkred", 1.5, 0.15)
                add(ax.text(px + 0.25, py + 0.25, f"{speed:.1f} m/s", fontsize=8 * self.scale, color="darkred"))

        # previous command path (grey) and chosen path (green) over the horizon
        if msg.prev_speed > 1e-3:
            x, y = arc_points(0.0, 0.0, yaw, msg.prev_speed, msg.prev_ang_vel, T)
            line(x, y, color="grey", linewidth=1.5, linestyle=":")
        x, y = arc_points(0.0, 0.0, yaw, v_best, w_best, T)
        line(x, y, color="tab:green", linewidth=2.5)
        line([x[-1]], [y[-1]], marker="o", color="tab:green", markersize=5, linestyle="none")

        # kart body and heading
        c, s = np.cos(yaw), np.sin(yaw)
        add(ax.add_patch(Circle((0, 0), KART_HALF_LEN, color="tab:blue", alpha=0.35)))
        arrow(0, 0, 0.8 * c, 0.8 * s, "tab:blue", 2, 0.2)

        # goal: marker if inside the view; the dashed bearing line always points at it
        gx, gy = msg.goal_x - rx, msg.goal_y - ry
        R = self.map_range
        line([0, gx], [0, gy], color="tab:purple", lw=0.8, linestyle="--", alpha=0.6)
        if abs(gx) <= R and abs(gy) <= R:
            line([gx], [gy], marker="X", markersize=12, color="tab:purple", linestyle="none")
        gd = float(np.hypot(gx, gy))
        bearing = np.degrees((np.arctan2(gy, gx) - yaw + np.pi) % (2 * np.pi) - np.pi)
        self.map_title.set_text(f"scene   |   goal {gd:.1f} m away, {bearing:+.0f} deg from heading")

    # -- drawing ------------------------------------------------------------
    def _dynamic_artists(self):
        """Everything redrawn on top of the cached background each live frame, in z order."""
        yield from self.images.values()
        yield from self.stars.values()
        yield from self.titles.values()
        for cbar in self.cbars.values():
            yield cbar.ax
        if self.ax_slice is not None:
            yield self.ax_slice
            yield self.ax_slice2
        yield from self.map_artists
        if self.ax_map is not None:
            yield self.map_title
        yield self.suptitle

    def render(self):
        """Put the current state on screen. Live mode blits unless a full draw is due."""
        canvas = self.fig.canvas
        if not self.live or self.need_full or self.background is None:
            canvas.draw()
            if self.live:
                self.background = canvas.copy_from_bbox(self.fig.bbox)
                self.need_full = False
                # a full draw skips animated artists; paint them on top now
                for a in self._dynamic_artists():
                    self.fig.draw_artist(a)
                canvas.blit(self.fig.bbox)
            canvas.flush_events()
            return
        canvas.restore_region(self.background)
        for a in self._dynamic_artists():
            self.fig.draw_artist(a)
        canvas.blit(self.fig.bbox)
        canvas.flush_events()

    # -- output -------------------------------------------------------------
    def save(self, path):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        # animated artists are skipped by a normal draw; savefig needs them visible
        for a in self._dynamic_artists():
            a.set_animated(False)
        self.fig.savefig(path, dpi=SAVE_DPI)
        for a in self._dynamic_artists():
            a.set_animated(self.live)
        self.need_full = True
        return path


PANELS_BY_FIELD = {field: label for field, label in PANELS.values()}


def default_out_path(msg, reload_mode):
    # several --reload or snapshot saves can happen at the same paused sim time
    suffix = time.strftime("_%H%M%S") if reload_mode else ""
    return os.path.join(DEFAULT_OUT_DIR, f"cost_grid_{sim_time(msg):09.3f}s{suffix}.png")


# ----------------------------------------------------------------------------- modes

def run_once(src, args):
    msg = src.wait(args.timeout)
    if msg is None:
        print(f"no CostGrid received on /cost_grid within {args.timeout:.0f}s. "
              "Is the controller running, and has it processed at least one lidar scan?", file=sys.stderr)
        return 1
    figure = CostFigure(args.map_range, args.plots, args.size / 100.0)
    figure.update(msg)
    out_path = args.output or default_out_path(msg, bool(args.reload))
    print(figure.save(out_path))
    if not args.no_show:
        figure.fig.canvas.manager.set_window_title(os.path.basename(out_path))
        plt.show()
    plt.close(figure.fig)
    return 0


def run_video(src, args):
    figure = CostFigure(args.map_range, args.plots, args.size / 100.0, live=True)
    figure.fig.canvas.manager.set_window_title("cost grid (live)  -  press 's' to save a snapshot")
    state = {"msg": None, "frames": 0, "t0": time.monotonic(),
             "ticks": 0, "t_update": 0.0, "t_render": 0.0, "full_draws": 0}

    # Ctrl-C / SIGTERM: the GUI event loop would otherwise swallow the signal and
    # keep running; closing the figure makes plt.show() return and we exit cleanly.
    def on_signal(signum, frame):
        plt.close(figure.fig)
        raise KeyboardInterrupt
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, on_signal)

    first = src.wait(args.timeout)
    if first is not None:
        figure.update(first)
        state["msg"] = first
    else:
        print("waiting for the first grid...", file=sys.stderr)

    def on_timer():
        if not rclpy.ok():
            return
        state["ticks"] += 1
        msg = src.poll()
        if msg is not None:
            t0 = time.monotonic()
            figure.update(msg)
            t1 = time.monotonic()
            full = figure.need_full or figure.background is None
            figure.render()
            t2 = time.monotonic()
            state["msg"] = msg
            state["frames"] += 1
            state["t_update"] += t1 - t0
            state["t_render"] += t2 - t1
            state["full_draws"] += int(full)

    def on_key(event):
        if event.key == "s" and state["msg"] is not None:
            path = args.output or default_out_path(state["msg"], True)
            print("saved", figure.save(path))

    timer = figure.fig.canvas.new_timer(interval=int(1000 / args.fps))
    timer.add_callback(on_timer)
    timer.start()
    figure.fig.canvas.mpl_connect("key_press_event", on_key)

    try:
        plt.show()   # until the window is closed
    except KeyboardInterrupt:
        pass
    finally:
        timer.stop()
        timer.remove_callback(on_timer)
        plt.close("all")
    dt = time.monotonic() - state["t0"]
    n = max(state["frames"], 1)
    print(f"{state['frames']} frames in {dt:.1f} s ({state['frames'] / max(dt, 1e-6):.1f} fps); "
          f"timer ticks {state['ticks']}, full draws {state['full_draws']}, "
          f"mean update {1000 * state['t_update'] / n:.0f} ms, mean render {1000 * state['t_render'] / n:.0f} ms")
    return 0


def size_percent(text):
    try:
        v = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError("--size must be an integer percentage")
    if not 50 <= v <= 150:
        raise argparse.ArgumentTypeError("--size must be between 50 and 150")
    return v


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--video", action="store_true", help="live window that follows the planner")
    ap.add_argument("--fps", type=float, default=15.0, help="max redraw rate in --video mode (default 15)")
    ap.add_argument("--plots", nargs="+", metavar="IDS", default=None,
                    help="panels to draw, left to right, as digits 1-7 (default 123456; see above)")
    ap.add_argument("--size", type=size_percent, default=100, metavar="PCT",
                    help="window and PNG size as a percentage of normal, 50-150 (default 100)")
    ap.add_argument("--map-range", type=float, default=6.0, metavar="M",
                    help="half-width of the scene panel around the kart in metres (default 6)")
    ap.add_argument("--output", "-o", help="PNG path (default: crowd_sim/tuning/cost_grid_<simtime>.png)")
    ap.add_argument("--timeout", type=float, default=5.0, help="seconds to wait for a grid (default 5)")
    ap.add_argument("--no-show", action="store_true", help="only save the PNG, do not open a window")
    ap.add_argument("--reload", nargs="?", const=DEFAULT_PARAMS, metavar="YAML",
                    help="push predict_params from controller_params.yaml (or YAML) to the running "
                         "controller, replan from its last scan, then plot")
    args = ap.parse_args()
    try:
        args.plots = parse_plots(args.plots) if args.plots else list(DEFAULT_PLOTS)
    except argparse.ArgumentTypeError as e:
        ap.error(str(e))

    if args.no_show and not args.video:
        matplotlib.use("Agg")   # headless; must be set before the first figure is created

    rclpy.init()
    src = GridSource()
    try:
        if args.reload:
            src.reload(args.reload, args.timeout)
        if args.video:
            return run_video(src, args)
        return run_once(src, args)
    except KeyboardInterrupt:
        return 130
    finally:
        src.close()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
