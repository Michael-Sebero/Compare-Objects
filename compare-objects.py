#!/usr/bin/env python3

import math
import re
import sys

try:
    import tkinter as tk
    from tkinter import ttk
except ImportError:
    print("Compare Objects needs tkinter, which isn't installed for this Python.")
    print()
    print("On Linux, tkinter is usually a separate system package:")
    print("    sudo pacman -S tk                  (Arch)")
    print("    sudo apt install python3-tk        (Debian / Ubuntu)")
    print("    sudo dnf install python3-tkinter   (Fedora)")
    print("On macOS/Windows, installing Python from python.org includes it --")
    print("if you installed Python a different way, try that instead.")
    sys.exit(1)


def vec3(x, y, z):
    return (float(x), float(y), float(z))


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def length(a):
    return math.sqrt(dot(a, a))


def normalize(a):
    l = length(a)
    if l < 1e-9:
        return (0.0, 0.0, 0.0)
    return scale(a, 1.0 / l)


class OrbitCamera:
    """
    Orbit camera: looks at `target` from a point on a sphere of radius
    `distance`, at azimuth `theta` and elevation `phi` (both radians).
    World "up" is +Z (matches the app's z=height convention).
    """

    def __init__(self, target, theta, phi, distance, fov_deg):
        self.target = target
        self.theta = theta
        self.phi = phi
        self.distance = distance
        self.fov = math.radians(fov_deg)

    @property
    def eye(self):
        cp, sp = math.cos(self.phi), math.sin(self.phi)
        ct, st = math.cos(self.theta), math.sin(self.theta)
        return (
            self.target[0] + self.distance * cp * ct,
            self.target[1] + self.distance * cp * st,
            self.target[2] + self.distance * sp,
        )

    @property
    def basis(self):
        """Right-handed camera basis: forward points from eye to target."""
        eye = self.eye
        forward = normalize(sub(self.target, eye))
        world_up = (0.0, 0.0, 1.0)
        right = cross(forward, world_up)
        if length(right) < 1e-6:
            # Looking almost straight up/down; world-up is ambiguous, pick
            # a stable fallback so basis vectors don't degenerate.
            right = (1.0, 0.0, 0.0)
        right = normalize(right)
        up = normalize(cross(right, forward))
        return eye, forward, right, up


class View:
    """An OrbitCamera frozen for one viewport size and one frame."""

    def __init__(self, camera, w, h):
        self.eye, self.forward, self.right, self.up = camera.basis
        self.cx, self.cy = w / 2, h / 2
        self.f = (h / 2) / math.tan(camera.fov / 2)
        self.near = camera.distance * 0.01

    def _to_camera(self, p):
        rel = sub(p, self.eye)
        return (dot(rel, self.right), dot(rel, self.up), dot(rel, self.forward))

    def _to_screen(self, c):
        k = self.f / c[2]
        return (self.cx + c[0] * k, self.cy - c[1] * k)

    def project(self, p):
        """World point -> (screen_x, screen_y), or None if behind the near plane."""
        c = self._to_camera(p)
        return self._to_screen(c) if c[2] >= self.near else None

    def project_shape(self, points):
        """Project a segment or convex polygon, cutting off any part behind the near plane."""
        cam = [self._to_camera(p) for p in points]
        out = []
        for i, a in enumerate(cam):
            b = cam[(i + 1) % len(cam)]
            a_in, b_in = a[2] >= self.near, b[2] >= self.near
            if a_in:
                out.append(self._to_screen(a))
            if a_in != b_in:
                t = (self.near - a[2]) / (b[2] - a[2])
                out.append(self._to_screen((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, self.near)))
        return out

    def ray_dir(self, sx, sy):
        """Normalized world direction from the eye through a screen point."""
        across = add(scale(self.right, sx - self.cx), scale(self.up, self.cy - sy))
        return normalize(add(across, scale(self.forward, self.f)))


def ray_ground_intersect(origin, direction, z):
    """Point where a ray meets the horizontal plane at height z, or None."""
    if abs(direction[2]) < 1e-9:
        return None
    t = (z - origin[2]) / direction[2]
    return add(origin, scale(direction, t)) if t >= 0 else None


def ray_box_distance(origin, direction, box):
    """Distance along a ray to the box's surface; None on a miss or from inside it."""
    t_in, t_out = -math.inf, math.inf
    for o, d, lo, hi in zip(origin, direction, *box):
        if abs(d) < 1e-12:
            if not lo <= o <= hi:
                return None
            continue
        t0, t1 = (lo - o) / d, (hi - o) / d
        t_in, t_out = max(t_in, min(t0, t1)), min(t_out, max(t0, t1))
    return t_in if 0 <= t_in <= t_out else None


# A box is ((xmin, ymin, zmin), (xmax, ymax, zmax)).


def cuboid_faces(box):
    """The box's six faces as (outward normal, [4 corners])."""
    (x0, y0, z0), (x1, y1, z1) = box
    return [
        ((0, 0, 1), [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]),
        ((0, 0, -1), [(x0, y0, z0), (x0, y1, z0), (x1, y1, z0), (x1, y0, z0)]),
        ((0, -1, 0), [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)]),
        ((0, 1, 0), [(x0, y1, z0), (x0, y1, z1), (x1, y1, z1), (x1, y1, z0)]),
        ((-1, 0, 0), [(x0, y0, z0), (x0, y0, z1), (x0, y1, z1), (x0, y1, z0)]),
        ((1, 0, 0), [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)]),
    ]


def all_corners(box):
    (x0, y0, z0), (x1, y1, z1) = box
    return [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]


def can_cover(front, back, eye):
    """True if box `front` can hide any part of box `back` as seen from `eye`."""
    separated = False
    least_overlap, on_front_side = -math.inf, True
    for e, flo, fhi, blo, bhi in zip(eye, *front, *back):
        below, above = blo - fhi, flo - bhi
        gap = max(below, above)
        if gap >= 0:
            # A plane fits between the boxes; `front` only covers from its own side of it.
            separated = True
            if (e >= fhi) if below >= above else (e <= flo):
                return False
        elif gap > least_overlap:
            least_overlap = gap
            on_front_side = e < (fhi + blo) / 2 if below >= above else e > (flo + bhi) / 2
    return separated or on_front_side


def paint_order(blocks, view):
    """
    Blocks back to front. Sorting by center distance alone draws a small
    object through a long one beside it, so use which box can cover which
    and fall back to distance only for ties and cycles.
    """
    boxes = {b.id: b.bounds() for b in blocks}
    remaining = sorted(blocks, key=lambda b: -dot(sub(b.center(), view.eye), view.forward))
    covers = {
        b.id: {o.id for o in blocks if o is not b and can_cover(boxes[b.id], boxes[o.id], view.eye)}
        for b in blocks
    }
    order = []
    while remaining:
        b = next((r for r in remaining if not covers[r.id]), remaining[0])
        remaining.remove(b)
        order.append(b)
        for waiting in covers.values():
            waiting.discard(b.id)
    return order


UNIT_TO_M = {
    "mm": 0.001, "millimeter": 0.001, "millimeters": 0.001,
    "cm": 0.01, "centimeter": 0.01, "centimeters": 0.01,
    "m": 1.0, "meter": 1.0, "meters": 1.0, "metre": 1.0, "metres": 1.0,
    "in": 0.0254, "inch": 0.0254, "inches": 0.0254, '"': 0.0254,
    "ft": 0.3048, "foot": 0.3048, "feet": 0.3048, "'": 0.3048,
    "yd": 0.9144, "yard": 0.9144, "yards": 0.9144,
}

MIN_SIZE, MAX_LENGTH = 1e-5, 1e9

_NUM = r"(?:\d+\.?\d*|\.\d+)"
_FT_IN_RE = re.compile(
    rf"^(?P<sign>[-+]?)(?P<ft>{_NUM})\s*(?:'|ft|feet|foot)\s*"
    rf"(?P<in>{_NUM})\s*(?:\"|in|inch|inches)?$"
)
_NUM_UNIT_RE = re.compile(rf"^([-+]?{_NUM}(?:e[-+]?\d+)?)\s*([a-z\"']*)$")
_QUOTES = str.maketrans({"\u2019": "'", "\u2032": "'", "\u201d": '"', "\u2033": '"'})

PALETTE = [
    "#4C72B0", "#DD8452", "#55A868", "#C44E52", "#8172B2",
    "#937860", "#DA8BC3", "#8C8C8C", "#CCB974", "#64B5CD",
]


def to_meters(value, unit="m"):
    """
    Convert a length to meters.
    - If `value` is a number, it's interpreted in `unit`.
    - If `value` is a string, it may carry its own unit
      ("6ft", "1.8m", "5'10\""); otherwise `unit` is the default.
    """
    s = str(value).strip().lower().translate(_QUOTES)
    m = _FT_IN_RE.match(s)
    if m:
        meters = float(m.group("ft")) * UNIT_TO_M["ft"] + float(m.group("in")) * UNIT_TO_M["in"]
        if m.group("sign") == "-":
            meters = -meters
    else:
        m = _NUM_UNIT_RE.match(s)
        if not m:
            raise ValueError(f"Could not parse length: {value!r}")
        u = m.group(2) or unit.strip().lower()
        if u not in UNIT_TO_M:
            raise ValueError(f"Unknown unit {u!r} in {value!r}")
        meters = float(m.group(1)) * UNIT_TO_M[u]
    if abs(meters) > MAX_LENGTH:
        raise ValueError(f"Length out of range: {value!r}")
    return meters


def to_size(value, unit="m"):
    """Like to_meters, but rejects sizes too small to be an object."""
    meters = to_meters(value, unit)
    if meters < MIN_SIZE:
        raise ValueError(f"Size must be at least {MIN_SIZE * 1000:g} mm: {value!r}")
    return meters


def format_length(m, unit_mode="m"):
    if unit_mode == "m":
        if m >= 1:
            return f"{m:.2f} m"
        return f"{m * 100:.1f} cm" if m >= 0.01 else f"{m * 1000:.3g} mm"
    inches = m / UNIT_TO_M["in"]
    if inches < 1:
        return f'{inches:.3g}"'
    # Round before splitting, or 5'11.97" comes out as 5'12.0".
    ft, tenths = divmod(round(inches * 10), 120)
    return f"{ft}'{tenths / 10:.1f}\"" if ft else f'{tenths / 10:.1f}"'


class Block:
    """
    A rectangular object with a real-world size (w=x, d=y, h=z, all in
    meters) and a position (x, y, z = the block's bottom-center point,
    so z=0 means resting on the ground).
    """

    _next_id = 1

    def __init__(self, name, w, d, h, color=PALETTE[0]):
        self.id = Block._next_id
        Block._next_id += 1
        self.name = name
        self.w = w
        self.d = d
        self.h = h
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.color = color

    def bounds(self):
        return (
            (self.x - self.w / 2, self.y - self.d / 2, self.z),
            (self.x + self.w / 2, self.y + self.d / 2, self.z + self.h),
        )

    def center(self):
        return (self.x, self.y, self.z + self.h / 2)

    def dims_label(self, unit_mode="m"):
        return (f"{format_length(self.w, unit_mode)} × "
                f"{format_length(self.d, unit_mode)} × "
                f"{format_length(self.h, unit_mode)}")


def pick_color(blocks):
    """The palette color used least so far, earliest first."""
    used = [b.color for b in blocks]
    return min(PALETTE, key=used.count)


def layout_gap(blocks):
    # Use each block's larger of width/depth so a "deep" object (e.g. a
    # bicycle's wheel-to-wheel length) still gets a generous gap even
    # though depth isn't the axis it's laid out along -- otherwise a deep
    # object can visually swallow a small neighbor from an angled camera.
    footprint = sum(max(b.w, b.d) for b in blocks) / len(blocks)
    height = sum(b.h for b in blocks) / len(blocks)
    return max(footprint * 0.2, height * 0.05)


def arrange_side_by_side(blocks):
    """Place blocks in a row along X, centered on Y=0, resting on Z=0."""
    if not blocks:
        return
    gap = layout_gap(blocks)
    cursor = -(sum(b.w for b in blocks) + gap * (len(blocks) - 1)) / 2
    for b in blocks:
        b.x, b.y, b.z = cursor + b.w / 2, 0.0, 0.0
        cursor += b.w + gap


def place_new_block_next_to_others(new_block, others):
    new_block.x = new_block.y = new_block.z = 0.0
    if others:
        max_x = max(b.bounds()[1][0] for b in others)
        new_block.x = max_x + layout_gap([*others, new_block]) + new_block.w / 2


BG = "#161a22"
BG_PANEL = "#1c212b"
BG_ELEVATED = "#242b38"
BG_ELEVATED_HOVER = "#2c3444"
LINE = "#323b4d"
LINE_SOFT = "#2a3140"
TEXT = "#eef1f7"
TEXT_DIM = "#98a1b5"
TEXT_FAINT = "#626d84"
ACCENT = "#e6a23c"
ACCENT_STRONG = "#f5b74f"
ACCENT_INK = "#241a05"
DANGER = "#d1654f"
DANGER_STRONG = "#e57c65"
FONT_UI = ("Segoe UI", 10)
FONT_UI_SM = ("Segoe UI", 9)
FONT_UI_BOLD = ("Segoe UI", 11, "bold")
FONT_LABEL_HEAD = ("Segoe UI", 9, "bold")
FONT_MONO = ("Consolas", 9)
FONT_MONO_SM = ("Consolas", 8)

MIN_PHI, MAX_PHI = 0.06, math.pi / 2 - 0.03
MAX_DRAG = 6  # farthest a drag may reach, in camera distances
LIGHT_DIR = normalize(vec3(0.45, -0.55, 0.72))
CONTROL_MASK = 0x4
# key -> (steps toward screen-right, steps away from the viewer)
NUDGE_KEYS = {
    "right": (1, 0), "d": (1, 0), "left": (-1, 0), "a": (-1, 0),
    "up": (0, 1), "w": (0, 1), "down": (0, -1), "s": (0, -1),
}


def shade_color(hex_color, factor):
    hex_color = hex_color.lstrip("#")
    r, g, b = int(hex_color[0:2], 16), int(hex_color[2:4], 16), int(hex_color[4:6], 16)

    def c(v):
        return max(0, min(255, round(v * factor)))

    return f"#{c(r):02x}{c(g):02x}{c(b):02x}"


def nice_step(rng):
    target_lines = 9
    raw = rng / target_lines if rng else 1
    mag = 10 ** math.floor(math.log10(raw)) if raw > 0 else 1
    norm = raw / mag
    if norm < 1.5:
        step = 1
    elif norm < 3.5:
        step = 2
    elif norm < 7.5:
        step = 5
    else:
        step = 10
    return step * mag


class ScrollableFrame(tk.Frame):
    """A vertically-scrollable container (Tk has no built-in equivalent)."""

    def __init__(self, container, **kwargs):
        super().__init__(container, bg=BG_PANEL, **kwargs)
        self._canvas = tk.Canvas(self, bg=BG_PANEL, highlightthickness=0, width=1, height=1)
        scrollbar = tk.Scrollbar(self, orient="vertical", command=self._canvas.yview, width=10,
                                 bg=LINE, activebackground=TEXT_FAINT, troughcolor=BG_PANEL,
                                 relief="flat", bd=0, highlightthickness=0, elementborderwidth=0)
        self.body = tk.Frame(self._canvas, bg=BG_PANEL)

        self.body.bind("<Configure>", lambda e: self._canvas.configure(scrollregion=self._canvas.bbox("all")))
        self._window = self._canvas.create_window((0, 0), window=self.body, anchor="nw")
        self._canvas.bind("<Configure>", lambda e: self._canvas.itemconfig(self._window, width=e.width))
        self._canvas.configure(yscrollcommand=scrollbar.set)

        # Scrollbar first: whatever is packed last is squeezed out when space is short.
        scrollbar.pack(side="right", fill="y")
        self._canvas.pack(side="left", fill="both", expand=True)

        self.bind_all("<MouseWheel>", lambda e: self._on_wheel(e, -1 if e.delta > 0 else 1))
        self.bind_all("<Button-4>", lambda e: self._on_wheel(e, -1))
        self.bind_all("<Button-5>", lambda e: self._on_wheel(e, 1))

    def _on_wheel(self, event, direction):
        if str(event.widget).startswith(str(self)) and self._canvas.yview() != (0.0, 1.0):
            self._canvas.yview_scroll(direction, "units")


class App:
    def __init__(self, root, blocks):
        self.root = root
        self.blocks = blocks
        self.selected_id = blocks[0].id if blocks else None
        self.unit_mode = "m"
        self.camera = OrbitCamera(vec3(0, 0, 0), -1.0, 0.45, 10, 42)
        self.drag_state = None
        self._suppress_pos_trace = False

        self._build_ui()
        self.fit_camera_to_scene()
        self.canvas.bind("<Configure>", self.on_resize)
        self.refresh_panel()

    def _build_ui(self):
        self.root.configure(bg=BG)
        outer = tk.Frame(self.root, bg=BG)
        outer.pack(fill="both", expand=True)

        # 3D viewport
        canvas_wrap = tk.Frame(outer, bg=BG)
        canvas_wrap.pack(side="left", fill="both", expand=True)
        self.canvas = tk.Canvas(canvas_wrap, bg=BG, highlightthickness=0, cursor="arrow")
        self.canvas.pack(fill="both", expand=True)

        hint = ("drag (or middle-drag) empty space to orbit  ·  drag a block to move it  ·  shift+drag to raise/lower\n"
                "arrow keys / WASD to nudge  ·  Q / E to raise/lower  ·  scroll to zoom\n"
                "Del to remove  ·  U to switch units  ·  R to reset layout")
        self.hint_label = tk.Label(canvas_wrap, text=hint, bg=BG, fg=TEXT_FAINT, font=FONT_MONO_SM,
                                   justify="left")
        self.hint_label.place(x=14, rely=1.0, y=-10, anchor="sw")

        self.canvas.bind("<ButtonPress-1>", self.on_press)
        self.canvas.bind("<B1-Motion>", self.on_drag)
        self.canvas.bind("<ButtonRelease-1>", self.on_release)
        self.canvas.bind("<ButtonPress-2>", self.on_middle_press)   # middle-click: orbit, anywhere
        self.canvas.bind("<B2-Motion>", self.on_drag)
        self.canvas.bind("<ButtonRelease-2>", self.on_release)
        self.canvas.bind("<Motion>", self.on_hover)
        self.canvas.bind("<MouseWheel>", self.on_wheel)       # Windows / macOS
        self.canvas.bind("<Button-4>", lambda e: self.zoom_step(1))   # Linux scroll up
        self.canvas.bind("<Button-5>", lambda e: self.zoom_step(-1))  # Linux scroll down

        self.root.bind("<Key>", self.on_key)

        # side panel
        panel_outer = tk.Frame(outer, bg=BG_PANEL, width=340)
        panel_outer.pack(side="right", fill="y")
        panel_outer.pack_propagate(False)

        # Outside the scroller, so a long object list can't push the form out of reach.
        footer = tk.Frame(panel_outer, bg=BG_PANEL)
        footer.pack(side="bottom", fill="x")
        scroller = ScrollableFrame(panel_outer)
        scroller.pack(fill="both", expand=True)
        p = scroller.body

        tk.Label(p, text="Compare Objects", bg=BG_PANEL, fg=TEXT, font=FONT_UI_BOLD).pack(
            anchor="w", padx=16, pady=(16, 12)
        )

        tk.Label(p, text="OBJECTS", bg=BG_PANEL, fg=TEXT_FAINT, font=FONT_LABEL_HEAD).pack(
            anchor="w", padx=16
        )
        self.list_frame = tk.Frame(p, bg=BG_PANEL)
        self.list_frame.pack(fill="x", padx=12, pady=(6, 14))

        self.detail_frame = tk.Frame(p, bg=BG_PANEL)
        self.detail_frame.pack(fill="x", padx=16, pady=(0, 14))

        tk.Frame(footer, bg=LINE_SOFT, height=1).pack(fill="x", pady=(0, 12))
        tk.Label(footer, text="ADD OBJECT", bg=BG_PANEL, fg=TEXT_FAINT, font=FONT_LABEL_HEAD).pack(
            anchor="w", padx=16
        )
        self._build_add_form(footer)

        btn_row = tk.Frame(footer, bg=BG_PANEL)
        btn_row.pack(fill="x", padx=16, pady=(14, 20))
        self._make_button(btn_row, "Reset layout", self.reset_layout).pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.units_btn = self._make_button(btn_row, "Units: m", self.toggle_units)
        self.units_btn.pack(side="left", fill="x", expand=True, padx=(4, 0))

    def _make_button(self, parent, text, command, accent=False):
        bg = ACCENT if accent else BG_ELEVATED
        fg = ACCENT_INK if accent else TEXT
        b = tk.Button(
            parent, text=text, command=command, bg=bg, fg=fg,
            activebackground=ACCENT_STRONG if accent else BG_ELEVATED_HOVER,
            activeforeground=fg, font=FONT_UI_SM, relief="flat", bd=0,
            highlightthickness=1, highlightbackground=BG_PANEL, highlightcolor=ACCENT_STRONG,
            padx=10, pady=7, cursor="hand2",
        )
        return b

    def _make_entry(self, parent, var, **kwargs):
        return tk.Entry(parent, textvariable=var, bg=BG, fg=TEXT, insertbackground=TEXT, relief="flat",
                        font=FONT_MONO, highlightthickness=1, highlightbackground=LINE,
                        highlightcolor=ACCENT, **kwargs)

    def _build_add_form(self, parent):
        form = tk.Frame(parent, bg=BG_PANEL)
        form.pack(fill="x", padx=16, pady=(6, 0))

        self.add_name_var = tk.StringVar()
        tk.Label(form, text="Name", bg=BG_PANEL, fg=TEXT_FAINT, font=FONT_MONO_SM).pack(anchor="w")
        self._add_name_entry = self._make_entry(form, self.add_name_var)
        self._add_name_entry.pack(fill="x", pady=(0, 6))

        dims = tk.Frame(form, bg=BG_PANEL)
        dims.pack(fill="x", pady=(0, 6))
        self.add_x_var, self.add_y_var, self.add_z_var = tk.StringVar(), tk.StringVar(), tk.StringVar()
        self._add_dims = []
        for col, (label, var) in enumerate((("X width", self.add_x_var), ("Y depth", self.add_y_var), ("Z height", self.add_z_var))):
            cell = tk.Frame(dims, bg=BG_PANEL)
            cell.grid(row=0, column=col, sticky="ew", padx=(0 if col == 0 else 4, 0))
            dims.grid_columnconfigure(col, weight=1)
            tk.Label(cell, text=label, bg=BG_PANEL, fg=TEXT_FAINT, font=FONT_MONO_SM).pack(anchor="w")
            ent = self._make_entry(cell, var, width=8)
            ent.pack(fill="x")
            self._add_dims.append((var, ent))

        style = ttk.Style(self.root)
        style.configure("TCombobox", foreground=TEXT, background=BG_ELEVATED, arrowcolor=TEXT_DIM, padding=3)
        style.map("TCombobox", fieldbackground=[("readonly", BG)], background=[("active", BG_ELEVATED_HOVER)],
                  selectbackground=[("readonly", BG)], selectforeground=[("readonly", TEXT)])
        for option, value in (("background", BG), ("foreground", TEXT),
                              ("selectBackground", ACCENT), ("selectForeground", ACCENT_INK)):
            self.root.option_add(f"*TCombobox*Listbox.{option}", value)

        self.add_unit_var = tk.StringVar(value="m")
        unit_combo = ttk.Combobox(
            form, textvariable=self.add_unit_var, state="readonly",
            values=["m", "cm", "mm", "ft", "in", "yd"], font=FONT_MONO,
        )
        unit_combo.pack(fill="x", pady=(0, 8))

        for widget in (self._add_name_entry, unit_combo, *(ent for _, ent in self._add_dims)):
            widget.bind("<Return>", lambda e: self.add_block_from_form())
            widget.bind("<KP_Enter>", lambda e: self.add_block_from_form())
        self._make_button(form, "Add object", self.add_block_from_form, accent=True).pack(fill="x")

    def scene_bounds(self):
        if not self.blocks:
            return (-1.0, -1.0, 0.0), (1.0, 1.0, 1.0)
        lows, highs = zip(*(b.bounds() for b in self.blocks))
        return tuple(map(min, zip(*lows))), tuple(map(max, zip(*highs)))

    def scene_diag(self):
        lo, hi = self.scene_bounds()
        return length(sub(hi, lo))

    def fit_camera_to_scene(self):
        self.camera.target = scale(add(*self.scene_bounds()), 0.5)
        self.camera.distance = self.scene_diag() * 0.837 / math.tan(self.camera.fov / 2)

    def is_fully_visible(self, block):
        w, h = self.canvas_size()
        points = [self.view().project(c) for c in all_corners(block.bounds())]
        return all(p and 0 <= p[0] <= w and 0 <= p[1] <= h for p in points)

    def nudge_step(self):
        return max(max(b.w, b.d, b.h) for b in self.blocks) * 0.02

    def find_block(self, block_id):
        return next((b for b in self.blocks if b.id == block_id), None)

    def canvas_size(self):
        w, h = self.canvas.winfo_width(), self.canvas.winfo_height()
        return (w if w > 1 else 800, h if h > 1 else 600)

    def view(self):
        return View(self.camera, *self.canvas_size())

    def on_resize(self, event):
        self.hint_label.config(wraplength=max(event.width - 28, 1))
        self.render()

    def draw_outlined_text(self, x, y, text, fill, font):
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            self.canvas.create_text(x + dx, y + dy, text=text, fill="#0c0e14", font=font)
        self.canvas.create_text(x, y, text=text, fill=fill, font=font)

    def draw_ground_grid(self, view):
        (x0, y0, _), (x1, y1, _) = self.scene_bounds()
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        pad = max(x1 - x0, y1 - y0) * 0.9 + self.scene_diag() * 0.5
        step = nice_step(pad * 2)

        def line(a, b):
            pts = view.project_shape((a, b))
            if pts:
                self.canvas.create_line(*pts, fill="#2c2a1e", width=1)

        for i in range(math.floor((cx - pad) / step), math.floor((cx + pad) / step) + 1):
            line((i * step, cy - pad, 0), (i * step, cy + pad, 0))
        for i in range(math.floor((cy - pad) / step), math.floor((cy + pad) / step) + 1):
            line((cx - pad, i * step, 0), (cx + pad, i * step, 0))

    def draw_block_faces(self, b, view):
        is_sel = self.selected_id == b.id
        for normal, corners in cuboid_faces(b.bounds()):
            if dot(normal, sub(view.eye, corners[0])) <= 0:
                continue
            pts = view.project_shape(corners)
            if not pts:
                continue
            brightness = max(0.4, min(1.15, dot(normal, LIGHT_DIR) * 0.75 + 0.55))
            self.canvas.create_polygon(
                *pts, fill=shade_color(b.color, brightness),
                outline=ACCENT_STRONG if is_sel else "#0a0c12", width=2.5 if is_sel else 1,
            )

    def draw_label(self, b, number, view):
        scr = view.project((b.x, b.y, b.z + b.h))
        if not scr:
            return
        is_sel = self.selected_id == b.id
        self.draw_outlined_text(scr[0], scr[1] - 20, f"{number}. {b.name}",
                                 ACCENT_STRONG if is_sel else TEXT, FONT_LABEL_HEAD)
        self.draw_outlined_text(scr[0], scr[1] - 7, b.dims_label(self.unit_mode), "#b7bfcf", FONT_MONO_SM)

    def render(self):
        self.canvas.delete("all")
        if not self.blocks:
            w, h = self.canvas_size()
            self.canvas.create_text(w / 2, h / 2, text="Nothing to compare yet — add an object to get started.",
                                     fill=TEXT_FAINT, font=FONT_UI)
            return
        view = self.view()
        self.draw_ground_grid(view)
        ordered = paint_order(self.blocks, view)
        for b in ordered:
            self.draw_block_faces(b, view)
        numbers = {b.id: i for i, b in enumerate(self.blocks, 1)}
        for b in sorted(ordered, key=lambda b: b.id == self.selected_id):
            self.draw_label(b, numbers[b.id], view)

    def hit_test_blocks(self, mx, my):
        """The nearest block under a screen point, or None."""
        view = self.view()
        direction = view.ray_dir(mx, my)
        hits = [(ray_box_distance(view.eye, direction, b.bounds()), b) for b in self.blocks]
        return min((h for h in hits if h[0] is not None), key=lambda h: h[0], default=(None, None))[1]

    def on_press(self, event):
        self.canvas.focus_set()
        hit = self.hit_test_blocks(event.x, event.y)
        shift = bool(event.state & 0x1)
        if hit:
            self.select_block(hit.id)
            if shift:
                self.drag_state = {"mode": "height", "block_id": hit.id, "last_y": event.y}
            else:
                # Drag the block's base, not the grabbed point: a ray through the top
                # of a tall block can meet the ground far behind it, or never.
                base = self.view().project((hit.x, hit.y, hit.z)) or (event.x, event.y)
                self.drag_state = {"mode": "move", "block_id": hit.id,
                                   "offset": (base[0] - event.x, base[1] - event.y)}
            self.canvas.config(cursor="fleur")
        else:
            self.drag_state = {"mode": "orbit", "last_x": event.x, "last_y": event.y}
            self.canvas.config(cursor="exchange")

    def on_middle_press(self, event):
        # Middle-click always orbits, regardless of what's under the
        # cursor -- a dedicated "camera button" like most 3D tools use,
        # so you never have to worry about accidentally grabbing a block
        # just to look around.
        self.canvas.focus_set()
        self.drag_state = {"mode": "orbit", "last_x": event.x, "last_y": event.y}
        self.canvas.config(cursor="exchange")

    def on_drag(self, event):
        if not self.drag_state:
            return
        mode = self.drag_state["mode"]
        if mode == "orbit":
            dx, dy = event.x - self.drag_state["last_x"], event.y - self.drag_state["last_y"]
            self.camera.theta -= dx * 0.007
            self.camera.phi = min(MAX_PHI, max(MIN_PHI, self.camera.phi + dy * 0.007))
            self.drag_state["last_x"], self.drag_state["last_y"] = event.x, event.y
            self.render()
        elif mode == "move":
            b = self.find_block(self.drag_state["block_id"])
            if not b:
                return
            view = self.view()
            ox, oy = self.drag_state["offset"]
            hp = ray_ground_intersect(view.eye, view.ray_dir(event.x + ox, event.y + oy), b.z)
            # Near the horizon a pixel covers a huge distance, so stop short of it.
            if hp and length(sub(hp, view.eye)) <= self.camera.distance * MAX_DRAG:
                b.x, b.y = hp[0], hp[1]
                self.render()
                self.update_detail_fields_live()
        elif mode == "height":
            b = self.find_block(self.drag_state["block_id"])
            if not b:
                return
            # Incremental screen-delta control (not ray/plane intersection):
            # a plane derived from the camera's own basis becomes nearly
            # edge-on at some viewing angles, which makes ray-plane
            # intersection wildly oversensitive there. A fixed pixels-to-
            # meters scale, keyed off camera distance so it still feels
            # consistent at any zoom level, has no such blowup.
            dy = event.y - self.drag_state["last_y"]
            b.z = max(0.0, b.z - dy * self.camera.distance * 0.0015)
            self.drag_state["last_y"] = event.y
            self.render()
            self.update_detail_fields_live()

    def on_release(self, _event):
        if self.drag_state:
            self.drag_state = None
            self.canvas.config(cursor="arrow")
            self.refresh_panel()

    def on_hover(self, event):
        if self.drag_state:
            return
        hit = self.hit_test_blocks(event.x, event.y)
        self.canvas.config(cursor="hand2" if hit else "arrow")

    def zoom_by(self, factor):
        diag = self.scene_diag()
        self.camera.distance = min(diag * 25, max(diag * 0.02, self.camera.distance * factor))
        self.render()

    def zoom_step(self, direction):
        self.zoom_by(math.exp(-direction * 0.12))

    def on_wheel(self, event):
        self.zoom_by(math.exp(-event.delta * 0.001))

    def screen_axes(self):
        """The world X/Y directions closest to screen-right and away from the viewer."""
        fx, fy = -math.cos(self.camera.theta), -math.sin(self.camera.theta)
        away = (math.copysign(1, fx), 0) if abs(fx) > abs(fy) else (0, math.copysign(1, fy))
        return (away[1], -away[0]), away

    def on_key(self, event):
        focused = self.root.focus_get()
        if isinstance(focused, (tk.Entry, ttk.Entry, ttk.Combobox)) or event.state & CONTROL_MASK:
            return
        key = event.keysym.lower()
        if key == "u":
            self.toggle_units()
            return
        if key == "r":
            self.reset_layout()
            return
        b = self.find_block(self.selected_id)
        if not b:
            return
        if key in ("delete", "backspace"):
            self.delete_block(b.id)
            return
        step = self.nudge_step()
        right, away = self.screen_axes()
        if key in NUDGE_KEYS:
            across, along = NUDGE_KEYS[key]
            b.x += (right[0] * across + away[0] * along) * step
            b.y += (right[1] * across + away[1] * along) * step
        elif key == "q":
            b.z += step
        elif key == "e":
            b.z = max(0.0, b.z - step)
        else:
            return
        self.render()
        self.update_detail_fields_live()

    def select_block(self, block_id):
        self.selected_id = block_id
        self.refresh_panel()
        self.render()

    def delete_block(self, block_id):
        idx = next((i for i, b in enumerate(self.blocks) if b.id == block_id), None)
        if idx is None:
            return
        self.blocks.pop(idx)
        if self.selected_id == block_id:
            self.selected_id = self.blocks[min(idx, len(self.blocks) - 1)].id if self.blocks else None
        self.refresh_panel()
        self.render()

    def add_block_from_form(self):
        unit = self.add_unit_var.get()
        sizes, bad = [], []
        for var, entry in self._add_dims:
            try:
                sizes.append(to_size(var.get(), unit))
            except ValueError:
                bad.append(entry)
        if bad:
            self._flash_error(bad)
            return
        name = self.add_name_var.get().strip() or f"Object {len(self.blocks) + 1}"
        blk = Block(name, *sizes, color=pick_color(self.blocks))
        place_new_block_next_to_others(blk, self.blocks)
        self.blocks.append(blk)
        if len(self.blocks) == 1 or not self.is_fully_visible(blk):
            self.fit_camera_to_scene()

        for var in (self.add_name_var, self.add_x_var, self.add_y_var, self.add_z_var):
            var.set("")
        self._add_name_entry.focus_set()
        self.select_block(blk.id)

    def _flash_error(self, entries):
        entries[0].focus_set()
        for entry in entries:
            entry.config(highlightbackground=DANGER, highlightcolor=DANGER)
            self.root.after(700, lambda e=entry: e.config(highlightbackground=LINE, highlightcolor=ACCENT))

    def reset_layout(self):
        arrange_side_by_side(self.blocks)
        self.fit_camera_to_scene()
        self.refresh_panel()
        self.render()

    def toggle_units(self):
        self.unit_mode = "ft" if self.unit_mode == "m" else "m"
        self.units_btn.config(text="Units: " + ("m" if self.unit_mode == "m" else "ft\u00b7in"))
        self.refresh_panel()
        self.render()

    def refresh_panel(self):
        self._refresh_list()
        self._refresh_detail()

    def _refresh_list(self):
        for child in self.list_frame.winfo_children():
            child.destroy()
        if not self.blocks:
            tk.Label(self.list_frame, text="Nothing to compare yet.", bg=BG_PANEL, fg=TEXT_FAINT,
                     font=FONT_UI_SM).pack(pady=8)
            return
        for i, b in enumerate(self.blocks):
            selected = b.id == self.selected_id
            row = tk.Frame(self.list_frame, bg=BG_ELEVATED_HOVER if selected else BG_ELEVATED,
                            highlightthickness=1,
                            highlightbackground=ACCENT if selected else BG_ELEVATED, cursor="hand2")
            row.pack(fill="x", pady=3)

            swatch = tk.Frame(row, bg=b.color, width=11, height=11)
            swatch.pack(side="left", padx=(8, 8), pady=8)

            # Before the text, so a long name can't squeeze it out of the row.
            del_btn = tk.Label(row, text="\u00d7", bg=row["bg"], fg=TEXT_FAINT, font=("Segoe UI", 13), cursor="hand2")
            del_btn.pack(side="right", padx=(6, 10))

            text_col = tk.Frame(row, bg=row["bg"])
            text_col.pack(side="left", fill="x", expand=True, pady=6)
            name_lbl = tk.Label(text_col, text=f"{i + 1}. {b.name}", bg=row["bg"], fg=TEXT,
                                 font=FONT_UI_SM, anchor="w")
            name_lbl.pack(fill="x")
            dims_lbl = tk.Label(text_col, text=b.dims_label(self.unit_mode), bg=row["bg"], fg=TEXT_DIM,
                                 font=FONT_MONO_SM, anchor="w")
            dims_lbl.pack(fill="x")

            for widget in (row, swatch, text_col, name_lbl, dims_lbl):
                widget.bind("<Button-1>", lambda e, bid=b.id: self._on_row_click(bid))
            del_btn.bind("<Button-1>", lambda e, bid=b.id: self.delete_block(bid))
            del_btn.bind("<Enter>", lambda e, w=del_btn: w.config(fg=DANGER_STRONG))
            del_btn.bind("<Leave>", lambda e, w=del_btn: w.config(fg=TEXT_FAINT))

    def _on_row_click(self, block_id):
        self.canvas.focus_set()  # so the keyboard shortcuts act on the new selection
        self.select_block(block_id)

    def _refresh_detail(self):
        for child in self.detail_frame.winfo_children():
            child.destroy()
        self.pos_vars = {}
        b = self.find_block(self.selected_id)
        if not b:
            return

        tk.Label(self.detail_frame, text="SELECTED OBJECT", bg=BG_PANEL, fg=TEXT_FAINT,
                 font=FONT_LABEL_HEAD).pack(anchor="w", pady=(0, 6))
        card = tk.Frame(self.detail_frame, bg=BG_ELEVATED, highlightthickness=1, highlightbackground=LINE_SOFT)
        card.pack(fill="x")
        inner = tk.Frame(card, bg=BG_ELEVATED)
        inner.pack(fill="x", padx=12, pady=12)

        tk.Label(inner, text=b.name, bg=BG_ELEVATED, fg=TEXT, font=FONT_UI_SM, anchor="w").pack(fill="x")
        tk.Label(inner, text=b.dims_label(self.unit_mode), bg=BG_ELEVATED, fg=TEXT_DIM, font=FONT_MONO_SM,
                 anchor="w").pack(fill="x", pady=(0, 8))

        for axis in ("X", "Y", "Z"):
            row = tk.Frame(inner, bg=BG_ELEVATED)
            row.pack(fill="x", pady=2)
            tk.Label(row, text=axis, bg=BG_ELEVATED, fg=TEXT_FAINT, font=FONT_MONO, width=2).pack(side="left")
            var = tk.StringVar(value=f"{getattr(b, axis.lower()):.4f}")
            ent = self._make_entry(row, var)
            ent.pack(side="left", fill="x", expand=True)
            ent.bind("<Return>", lambda e: self.canvas.focus_set())
            ent.bind("<KP_Enter>", lambda e: self.canvas.focus_set())
            ent.bind("<FocusOut>", lambda e: self.update_detail_fields_live())
            self.pos_vars[axis] = var
            var.trace_add("write", lambda *_a, axis=axis, var=var: self._on_pos_var_change(axis, var))
        tk.Label(inner, text="position in meters, from center", bg=BG_ELEVATED, fg=TEXT_FAINT,
                 font=FONT_MONO_SM).pack(anchor="w", pady=(6, 0))

    def _on_pos_var_change(self, axis, var):
        if self._suppress_pos_trace:
            return
        b = self.find_block(self.selected_id)
        if not b:
            return
        try:
            v = to_meters(var.get())
        except ValueError:
            return
        if axis == "Z":
            v = max(0.0, v)
        setattr(b, axis.lower(), v)
        self.render()

    def update_detail_fields_live(self):
        b = self.find_block(self.selected_id)
        if not b:
            return
        # Suppress the write-trace while programmatically refreshing the
        # display during a drag -- otherwise setting the box to its
        # rounded-for-display text (e.g. "-0.003") re-parses and writes
        # that rounded value back over the drag's full-precision result,
        # on every axis, even the ones this drag never touched.
        self._suppress_pos_trace = True
        for axis, var in self.pos_vars.items():
            var.set(f"{getattr(b, axis.lower()):.4f}")
        self._suppress_pos_trace = False


def run(blocks):
    root = tk.Tk()
    root.title("Compare Objects")
    root.geometry("1280x860")
    root.minsize(820, 560)
    App(root, blocks)
    root.mainloop()


def Obj(name, x, y, z, unit="m"):
    return (name, x, y, z, unit)


# Objects to pre-load every time the script runs. The window can add more.
# Keep them within a couple orders of magnitude of each other: a coin
# beside a skyscraper works, but the coin will be a barely-visible sliver.
#
# Obj("Door", 0.81, 0.05, 2.03, "m"),
# Obj("Refrigerator", 0.90, 0.70, 1.80, "m"),
OBJECTS = []


def main():
    blocks = []
    for name, x, y, z, unit in OBJECTS:
        blocks.append(Block(name, to_size(x, unit), to_size(y, unit), to_size(z, unit), pick_color(blocks)))
    arrange_side_by_side(blocks)
    run(blocks)


if __name__ == "__main__":
    main()
