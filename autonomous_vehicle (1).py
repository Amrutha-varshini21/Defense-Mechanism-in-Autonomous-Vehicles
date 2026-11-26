"""
=============================================================================
  AUTONOMOUS VEHICLE — GPS SPOOFING CYBERSECURITY DEMO
  Webots R2025a | Python Controller | vehicle.Driver API
  Final Year Project | Cybersecurity Branch
=============================================================================

  FULL AUTOMATIC DEMO FLOW  (press G once — everything else is automatic)
  -------------------------------------------------------------------------
  PHASE 0  NORMAL        Vehicle follows yellow line autonomously
  PHASE 1  INJECTED      G pressed — fake GPS +500 m injected, car moves
  PHASE 2  ANALYSING     Sensor fusion compares GPS vs odometry (~0.5 s)
  PHASE 3  DETECTED      Spoof confirmed — smooth emergency braking
  PHASE 4  HALTED        Car stops — holds position for 5 s (observable)
  PHASE 5  RECOVERY      GPS restored — car resumes at lower speed
  PHASE 6  NORMAL        Full cruise speed restored — press G to repeat

  KEYBOARD CONTROLS
  -----------------
    A          Toggle AUTONOMOUS / MANUAL driving mode
    G          Inject GPS spoofing attack  (only works in NORMAL state)
    UP / DOWN  Speed +5 / -5 km/h
    LEFT/RIGHT Manual steering (MANUAL mode only)

  SCENE TREE REQUIREMENTS
  -----------------------
    GPS      node  name = "gps"
    Camera   node  name = "camera"   (forward-facing, min 64 px wide)
    Keyboard node  (add to robot children)

=============================================================================
"""

from vehicle import Driver
import math
import time

# =============================================================================
#  PARAMETERS
# =============================================================================

TIMESTEP                        = 50      # ms per controller step

DEFAULT_SPEED_KPH               = 20.0
MIN_SPEED_KPH                   = 5.0
MAX_SPEED_KPH                   = 60.0
SPEED_STEP_KPH                  = 5.0
RECOVERY_SPEED_KPH              = 10.0

PID_KP                          = 0.008
PID_KI                          = 0.0001
PID_KD                          = 0.005
MAX_STEERING_ANGLE              = 0.5
INTEGRAL_CLAMP                  = 300.0

MANUAL_STEER_STEP               = 0.05
MANUAL_STEER_MAX                = 0.5

GPS_SPOOF_OFFSET_X              = 500.0

POSITION_DIVERGENCE_THRESHOLD_M = 10.0
KINEMATIC_RATIO_THRESHOLD       = 3.5
MAX_PLAUSIBLE_GPS_SPEED_MS      = 25.0
EVIDENCE_WINDOW_STEPS           = 3

# How many frames to let the DR baseline seed before enabling detection.
# At 50 ms/step this is 0.5 s — long enough for the driver to see the
# attack injected in the console before detection fires.
INJECT_GRACE_STEPS              = 10

# How many seconds the vehicle holds its stop so the operator can read
# the console before auto-recovery begins.
STOPPED_HOLD_S                  = 5.0

BRAKE_DECEL_RATE                = 0.06   # speed *= (1-rate) per step
DASHBOARD_INTERVAL_S            = 1.0

# =============================================================================
#  STATES & MODES
# =============================================================================

STATE_NORMAL       = "NORMAL"
STATE_INJECTED     = "INJECTED"
STATE_UNDER_ATTACK = "UNDER_ATTACK"
STATE_STOPPED      = "STOPPED"
STATE_RECOVERY     = "RECOVERY"

MODE_AUTONOMOUS    = "AUTONOMOUS"
MODE_MANUAL        = "MANUAL"

KEY_UP    = 315
KEY_DOWN  = 317
KEY_LEFT  = 314
KEY_RIGHT = 316

# =============================================================================
#  HELPERS
# =============================================================================

def kph_to_ms(v):    return v / 3.6
def clamp(v, lo, hi): return max(lo, min(hi, v))
def _line(c="─"):    return c * 64

def banner(title, c="═"):
    w   = 64
    pad = max(0, (w - len(title) - 4) // 2)
    print(_line(c))
    print(f"{c}{c}{' ' * pad} {title} {' ' * pad}{c}{c}")
    print(_line(c))

def log(tag, msg):
    ts = time.strftime("%H:%M:%S")
    print(f"  {ts}  [{tag:<6}]  {msg}")

def gps_based_steering(real_pos, spoofed_pos):
    dx = spoofed_pos[0] - real_pos[0]
    # ONLY use lateral error (not full angle)
    return clamp(dx * 0.002, -MAX_STEERING_ANGLE, MAX_STEERING_ANGLE)# =============================================================================
#  PID CONTROLLER
# =============================================================================

class PIDController:
    def __init__(self, kp, ki, kd):
        self.kp, self.ki, self.kd = kp, ki, kd
        self._integral = 0.0
        self._prev_err = 0.0

    def reset(self):
        self._integral = 0.0
        self._prev_err = 0.0

    def compute(self, error, dt):
        self._integral = clamp(
            self._integral + error * dt, -INTEGRAL_CLAMP, INTEGRAL_CLAMP)
        deriv = (error - self._prev_err) / dt if dt > 0 else 0.0
        out   = self.kp * error + self.ki * self._integral + self.kd * deriv
        self._prev_err = error
        return clamp(out, -MAX_STEERING_ANGLE, MAX_STEERING_ANGLE)

# =============================================================================
#  YELLOW LINE DETECTOR
# =============================================================================

class YellowLineDetector:
    """
    Scans a configurable zone of the camera frame for yellow/white line pixels.

    SCAN ZONE: bottom SCAN_FRAC of the image (default 50% — wider than before
    so it catches the line even if camera is angled higher than ideal).

    YELLOW detection: R > 140  AND  G > 100  AND  B < 100
    WHITE  detection: R > 180  AND  G > 180  AND  B > 180  (road markings)
    Both are detected so the system works on yellow centre-lines AND
    white edge/lane markings.

    Diagnostic mode: every DIAG_INTERVAL steps, prints the brightest pixel
    values found in the scan zone so you can tune thresholds.

    Returns (lateral_error_px, confidence, centroid_x_px, scan_row_start)
    """

    # Widen scan zone to bottom 50% so a high-mounted camera still sees road
    SCAN_FRAC      = 0.50

    # Yellow pixel thresholds — relaxed to catch dim/shadowed markings
    Y_R_MIN = 175
    Y_G_MIN = 150
    Y_B_MAX = 110

    # White line thresholds (dashed white lane markings)
    W_MIN   = 180     # all channels above this = white

    DIAG_INTERVAL = 100   # print pixel diagnostics every N steps

    def __init__(self, cam):
        self.cam      = cam
        self._step    = 0
        self._max_r   = 0
        self._max_g   = 0
        self._max_b   = 0

    def detect(self):
        self._step += 1
        w   = self.cam.getWidth()
        h   = self.cam.getHeight()
        img = self.cam.getImage()
        if img is None or len(img) == 0:
            return 0.0, 0.0, w // 2, int(h * self.SCAN_FRAC)

        scan_start = int(h * self.SCAN_FRAC)
        count      = 0
        wx         = 0.0
        max_r = max_g = max_b = 0   # track brightest pixel for diagnostics

        for row in range(scan_start, h):
            for col in range(w):
                i = (row * w + col) * 4
                b = img[i]
                g = img[i + 1]
                r = img[i + 2]

                # Track brightest seen pixel for diagnostics
                if r > max_r: max_r = r
                if g > max_g: max_g = g
                if b > max_b: max_b = b

                # Yellow line detection
                is_yellow = (r > self.Y_R_MIN and
                             g > self.Y_G_MIN and
                             b < self.Y_B_MAX)

                # White line/marking detection
                is_white  = (r > self.W_MIN and
                             g > self.W_MIN and
                             b > self.W_MIN)

                if is_yellow or is_white:
                    count += 1
                    wx    += col

        # Periodic diagnostic — prints brightest pixel values seen
        # so the user can verify the camera sees the road and tune thresholds
        if self._step % self.DIAG_INTERVAL == 0:
            print(f"  [CAMDBG] Scan zone rows {scan_start}–{h-1} of {h}  |  "
                  f"Brightest pixel in zone: R={max_r} G={max_g} B={max_b}  |  "
                  f"Yellow pixels found: {count}")

        if count == 0:
            return 0.0, 0.0, w // 2, scan_start

        centroid_x = wx / count
        error      = centroid_x - w / 2.0
        conf       = count / ((h - scan_start) * w)
        return error, conf, centroid_x, scan_start

# =============================================================================
#  GPS SPOOF DETECTOR — 3-channel dead-reckoning fusion
# =============================================================================

class GPSSpoofDetector:
    """
    NORMAL  (gps_trusted=True):
        DR position is re-anchored to GPS every frame.
        Divergence stays ~0 m → zero false positives regardless of curves.

    INJECTED (gps_trusted=False):
        DR runs on wheel odometry only (frozen heading from last good GPS).
        Real vehicle moves → DR tracks real position.
        Fake GPS stays ~500 m away → divergence fires in 3 frames.
    """

    def __init__(self): self.reset()

    def reset(self):
        self.prev_gps   = None
        self.dr_pos     = None
        self.dr_hdg     = (1.0, 0.0)   # unit vector (x, z)
        self.div_hits   = 0
        self.kin_hits   = 0
        self.tmp_hits   = 0
        self.last_div   = 0.0

    def update(self, gps, spd_ms, dt, trusted=True):
        """Returns (detected: bool, metrics: dict)"""

        if self.prev_gps is None or dt <= 0:
            self.prev_gps = gps
            self.dr_pos   = gps
            return False, {}

        dx       = gps[0] - self.prev_gps[0]
        dz       = gps[1] - self.prev_gps[1]
        gps_disp = math.sqrt(dx*dx + dz*dz)
        odo_disp = spd_ms * dt

        if trusted:
            # Re-anchor DR to real GPS — no drift ever accumulates
            if gps_disp > 0.05:
                self.dr_hdg = (dx / gps_disp, dz / gps_disp)
            self.dr_pos = gps
        else:
            # Pure odometry: DR stays near real vehicle, GPS drifts away
            self.dr_pos = (
                self.dr_pos[0] + odo_disp * self.dr_hdg[0],
                self.dr_pos[1] + odo_disp * self.dr_hdg[1],
            )

        # Channel 1 — Absolute position divergence (PRIMARY)
        div = math.sqrt((gps[0]-self.dr_pos[0])**2 + (gps[1]-self.dr_pos[1])**2)
        self.last_div = div
        self.div_hits = (self.div_hits + 1 if div > POSITION_DIVERGENCE_THRESHOLD_M
                         else max(0, self.div_hits - 1))

        # Channel 2 — Kinematic ratio
        if odo_disp > 0.05:
            self.kin_hits = (self.kin_hits + 1
                             if gps_disp / odo_disp > KINEMATIC_RATIO_THRESHOLD
                             else max(0, self.kin_hits - 1))
        else:
            self.kin_hits = (self.kin_hits + 1 if gps_disp > 1.0
                             else max(0, self.kin_hits - 1))

        # Channel 3 — Temporal jump
        impl_spd = gps_disp / dt
        self.tmp_hits = (self.tmp_hits + 1
                         if impl_spd > MAX_PLAUSIBLE_GPS_SPEED_MS
                         else max(0, self.tmp_hits - 1))

        detected = (
            self.div_hits >= EVIDENCE_WINDOW_STEPS or
            (self.kin_hits >= EVIDENCE_WINDOW_STEPS and
             self.tmp_hits >= EVIDENCE_WINDOW_STEPS)
        )

        m = dict(div=div, gps_disp=gps_disp, odo_disp=odo_disp,
                 impl_spd=impl_spd, D=self.div_hits,
                 K=self.kin_hits, T=self.tmp_hits)

        self.prev_gps = gps
        return detected, m

# =============================================================================
#  DASHBOARD
# =============================================================================

def dashboard(state, mode, spd, real_pos, obs_pos, spoof_on,
              det, steer, lerr, lconf, metrics, grace, cd):

    labels = {
        STATE_NORMAL:       ("OK  ", "GPS NOMINAL  — All sensors consistent"),
        STATE_INJECTED:     ("ATCK", "GPS SPOOFING ACTIVE — Sensor fusion analysing"),
        STATE_UNDER_ATTACK: ("STOP", "SPOOF CONFIRMED — Emergency braking"),
        STATE_STOPPED:      ("HALT", f"VEHICLE HALTED — Auto-resuming in {cd:.1f} s"),
        STATE_RECOVERY:     ("RCV ", "GPS RESTORED — Resuming autonomous driving"),
    }
    tag, label = labels.get(state, ("?", "?"))

    print()
    print(_line("═"))
    print(f"  AUTONOMOUS VEHICLE  |  GPS CYBERSECURITY DEMO")
    print(_line("═"))
    print(f"  [{tag}] {label}")
    print(f"  STATE : {state:<20}  MODE : {mode}")
    print(_line("─"))

    d = math.degrees(steer)
    dirn = "LEFT " if steer < -0.01 else "RIGHT" if steer > 0.01 else "STRT "
    print(f"  VEHICLE KINEMATICS")
    print(f"    Speed     : {spd:6.1f} km/h")
    print(f"    Steering  : {d:+6.1f} deg  [{dirn}]")
    print(_line("─"))

    print(f"  GPS SENSOR FUSION")
    print(f"    Real  GPS : X = {real_pos[0]:9.2f} m    Z = {real_pos[1]:7.2f} m")
    if spoof_on:
        print(f"    FAKE  GPS : X = {obs_pos[0]:9.2f} m    Z = {obs_pos[1]:7.2f} m  ← SPOOFED (+{GPS_SPOOF_OFFSET_X:.0f} m)")
    else:
        print(f"    Obs   GPS : X = {obs_pos[0]:9.2f} m    Z = {obs_pos[1]:7.2f} m")

    dv = det.last_div
    dvs = f"{dv:8.2f} m" if math.isfinite(dv) else "   (init) "
    print(f"    DR diverg : {dvs}   threshold = {POSITION_DIVERGENCE_THRESHOLD_M} m")

    if metrics:
        print(f"    Channels  : D={metrics['D']}  K={metrics['K']}  T={metrics['T']}"
              f"   (need {EVIDENCE_WINDOW_STEPS} hits to trigger)")
        print(f"    Implied spd: {metrics['impl_spd']:.1f} m/s"
              f"   threshold = {MAX_PLAUSIBLE_GPS_SPEED_MS} m/s")

    if grace > 0:
        print(f"    [SEEDING] DR baseline — detection starts in {grace} frames"
              f" ({grace * TIMESTEP / 1000:.1f} s)")
    print(_line("─"))

    conf_pct = lconf * 100.0
    lk = "[OK]  Line locked  " if lconf >= 0.005 else "[--]  Not detected "
    print(f"  LANE FOLLOWER  (Camera + PID)")
    print(f"    Error : {lerr:+7.1f} px    Confidence : {conf_pct:.1f}%    {lk}")
    print(_line("─"))
    print("  KEYS:  A=Auto/Manual   G=Inject Attack   UP/DN=Speed   L/R=Steer(manual)")
    print(_line("═"))

# =============================================================================
#  CAMERA DISPLAY OVERLAY
#  Renders on the Webots Display device (name="display") attached to the robot.
#
#  WHAT IS DRAWN EACH FRAME:
#    1. Raw camera image as background
#    2. Detected yellow pixels re-painted bright GREEN (shows what the algo sees)
#    3. Cyan dashed line = scan zone boundary (bottom 30% of image)
#    4. White dashed vertical = image centre reference
#    5. Coloured horizontal bar = steering error magnitude (green/yellow/red)
#    6. Red crosshair = centroid of detected yellow pixels (where car aims for)
#    7. HUD text panel = state / mode / speed / confidence
#
#  HOW TO ADD THE DISPLAY NODE IN WEBOTS:
#    Select vehicle robot → children → Add New → Display
#    Set name  = "display"
#    Set width  = same as your Camera width  (e.g. 128)
#    Set height = same as your Camera height (e.g. 64)
#    Optionally attach it visually to the robot body via translation.
# =============================================================================

def _draw_camera_overlay(disp, cam, lerr, lconf, centroid_x,
                          scan_start_px, state, mode, speed, steer):
    """
    Draw annotated camera preview onto the Webots Display node.
    Uses only drawPixel/drawLine/drawText — no imageNew() — so it works
    on all Webots versions (R2023a through R2025a).
    """

    img = cam.getImage()
    if img is None or len(img) == 0:
        return

    w = cam.getWidth()
    h = cam.getHeight()

    # ------------------------------------------------------------------
    # 1. Draw the raw camera image as background.
    #    We use horizontal drawLine segments per colour run (RLE-style)
    #    which is far faster than one setColor+drawPixel per pixel.
    #    getImage() BGRA bytes → convert to 0xRRGGBB for setColor().
    # ------------------------------------------------------------------
    for row in range(h):
        run_start = 0
        run_col   = -1
        for col in range(w):
            i   = (row * w + col) * 4
            b   = img[i]
            g   = img[i + 1]
            r   = img[i + 2]
            rgb = (r << 16) | (g << 8) | b
            if rgb != run_col:
                # Flush previous run
                if run_col >= 0 and col > run_start:
                    disp.setColor(run_col)
                    disp.setOpacity(1.0)
                    disp.drawLine(run_start, row, col - 1, row)
                run_col   = rgb
                run_start = col
        # Flush last run in row
        if run_col >= 0:
            disp.setColor(run_col)
            disp.setOpacity(1.0)
            disp.drawLine(run_start, row, w - 1, row)

    # ------------------------------------------------------------------
    # 2. Re-paint detected yellow/white pixels bright green.
    #    Thresholds match YellowLineDetector exactly so display = detection truth.
    # ------------------------------------------------------------------
    Y_R_MIN, Y_G_MIN, Y_B_MAX = 140, 100, 110
    W_MIN = 180
    disp.setColor(0x00FF44)
    disp.setOpacity(1.0)
    for row in range(scan_start_px, h):
        for col in range(w):
            i = (row * w + col) * 4
            b, g, r = img[i], img[i + 1], img[i + 2]
            is_yellow = (r > Y_R_MIN and g > Y_G_MIN and b < Y_B_MAX)
            is_white  = (r > W_MIN   and g > W_MIN   and b > W_MIN)
            if is_yellow or is_white:
                disp.drawPixel(col, row)

    # ------------------------------------------------------------------
    # 3. Cyan dashed horizontal line = top of scan zone
    # ------------------------------------------------------------------
    disp.setColor(0x00FFFF)
    disp.setOpacity(1.0)
    for col in range(w):
        if (col // 4) % 2 == 0:
            disp.drawPixel(col, scan_start_px)
            if scan_start_px + 1 < h:
                disp.drawPixel(col, scan_start_px + 1)

    # ------------------------------------------------------------------
    # 4. White dashed vertical = image centre reference
    # ------------------------------------------------------------------
    cx = w // 2
    disp.setColor(0xFFFFFF)
    disp.setOpacity(1.0)
    for row in range(scan_start_px, h):
        if (row // 3) % 2 == 0:
            disp.drawPixel(cx, row)

    mid_y = (scan_start_px + h) // 2

    # ------------------------------------------------------------------
    # 5 & 6. Steering error bar + centroid crosshair
    # ------------------------------------------------------------------
    if lconf > 0.005:
        cx_int  = int(centroid_x)
        abs_err = abs(lerr)

        # Error bar colour: green < 10px, yellow < 30px, red >= 30px
        if abs_err < 10:
            bar_col = 0x00FF00
        elif abs_err < 30:
            bar_col = 0xFFCC00
        else:
            bar_col = 0xFF3300

        # Horizontal error bar from image centre to centroid
        disp.setColor(bar_col)
        disp.setOpacity(1.0)
        x0, x1 = sorted([cx, cx_int])
        for px in range(x0, x1 + 1):
            disp.drawPixel(px, mid_y)
            disp.drawPixel(px, mid_y + 1)   # 2px thick for visibility

        # Red crosshair at centroid position
        disp.setColor(0xFF0000)
        cs = 5
        disp.drawLine(cx_int - cs, mid_y,     cx_int + cs, mid_y)
        disp.drawLine(cx_int,      mid_y - cs, cx_int,     mid_y + cs)

    else:
        # No line — red X at image centre to signal loss
        disp.setColor(0xFF2222)
        disp.setOpacity(1.0)
        xs = 6
        disp.drawLine(cx - xs, mid_y - xs, cx + xs, mid_y + xs)
        disp.drawLine(cx + xs, mid_y - xs, cx - xs, mid_y + xs)

    # ------------------------------------------------------------------
    # 7. HUD panel — dark background bar + status text
    # ------------------------------------------------------------------
    STATE_COLORS = {
        STATE_NORMAL:       0x00FF88,
        STATE_INJECTED:     0xFFAA00,
        STATE_UNDER_ATTACK: 0xFF2200,
        STATE_STOPPED:      0xFF4400,
        STATE_RECOVERY:     0x44BBFF,
    }
    hud_col = STATE_COLORS.get(state, 0xFFFFFF)

    # Dark bar behind text (semi-opaque black)
    disp.setColor(0x111111)
    disp.setOpacity(1.0)
    for row in range(0, 19):
        disp.drawLine(0, row, w - 1, row)

    # HUD text — line 1: state | mode | speed
    state_tag = {
        STATE_NORMAL:       "NORMAL ",
        STATE_INJECTED:     "SPOOFED",
        STATE_UNDER_ATTACK: "BRAKING",
        STATE_STOPPED:      "STOPPED",
        STATE_RECOVERY:     "RECOVER",
    }.get(state, state[:7])

    mode_tag = "AUTO" if mode == MODE_AUTONOMOUS else "MAN "
    disp.setColor(hud_col)
    disp.setOpacity(1.0)
    disp.setFont("Arial", 7, True)
    disp.drawText(f"{state_tag} | {mode_tag} | {speed:.0f} km/h", 2, 2)

    # HUD text — line 2: line detection status
    if lconf > 0.005:
        disp.setColor(0x00FF88)
        disp.drawText(f"LINE {lconf*100:.0f}%  ERR {lerr:+.0f}px", 2, 11)
    else:
        disp.setColor(0xFF4444)
        disp.drawText("LINE NOT DETECTED", 2, 11)


# =============================================================================
#  MAIN
# =============================================================================

def main():
    
    driver   = Driver()
    basic_ts = int(driver.getBasicTimeStep())
    timestep = max(basic_ts, TIMESTEP)
    dt_s     = timestep / 1000.0    
    spoof_influence = 0.0

    # ── Devices ───────────────────────────────────────────────────────────
    gps = driver.getDevice("gps")
    if gps is None:
        print("[FATAL] GPS not found — add GPS node (name='gps') to robot")
        return
    gps.enable(timestep)

    cam    = driver.getDevice("camera")
    cam_ok = cam is not None
    if cam_ok:
        cam.enable(timestep)
    else:
        print("[WARN] Camera not found — line-following disabled")

    # ── Display — camera preview overlay ──────────────────────────────────
    # Add a Display node (name="display") to the robot children in Webots.
    # Set its width/height to match the camera (e.g. 128x64).
    # It will show: raw camera image + yellow pixels highlighted +
    #               centroid crosshair + scan zone line + HUD text.
    disp    = driver.getDevice("display")
    disp_ok = disp is not None
    if not disp_ok:
        print("[INFO] Display device not found — camera overlay disabled")
        print("       Add Display node (name='display') to robot children")
        print("       Set width/height to match your camera resolution")

    kb = driver.getKeyboard()
    if kb is None:
        print("[FATAL] Keyboard not found — add Keyboard node to robot")
        return
    kb.enable(timestep)

    # ── Sub-systems ───────────────────────────────────────────────────────
    det  = GPSSpoofDetector()
    pid  = PIDController(PID_KP, PID_KI, PID_KD)
    ld   = YellowLineDetector(cam) if cam_ok else None

    # ── Runtime state ─────────────────────────────────────────────────────
    state        = STATE_NORMAL
    mode         = MODE_AUTONOMOUS
    speed        = DEFAULT_SPEED_KPH
    tgt_speed    = DEFAULT_SPEED_KPH
    steer        = 0.0
    spoof_on     = False

    lerr         = 0.0
    lconf        = 0.0
    last_steer   = 0.0
    lost_steps   = 0
    LOST_HOLD    = 40          # frames to hold steering when line lost
    centroid_x   = 0.0        # pixel X of detected yellow centroid (for display)
    scan_start_px = 0         # pixel row where scan zone begins (for display)

    # Display refresh — update overlay every N steps to manage CPU load.
    # Pixel-by-pixel drawing is heavier than imageNew; keep this at 4+
    # for smooth simulation. Reduce to 2 only if your camera is tiny (≤64px).
    DISPLAY_EVERY = 4          # update display every 4 steps (~5 fps at 50ms)

    cam_ready    = False
    WARMUP       = 10          # frames before camera trusted

    grace        = 0           # countdown: frames until detection enabled
    stop_t       = None        # wall-clock time vehicle reached full stop
    metrics      = {}          # last detection metrics

    step         = 0
    last_db      = 0.0
    last_key_t   = {}

    # One-shot print flags — reset each attack cycle so banners re-appear
    pf = dict(ph1=False, ph2=False, ph3=False, ph4=False, ph5=False, ph6=False)

    def debounce(k, gap=0.3):
        t = time.time()
        if t - last_key_t.get(k, 0.0) > gap:
            last_key_t[k] = t
            return True
        return False

    # ── Startup banner ────────────────────────────────────────────────────
    print()
    banner("AUTONOMOUS VEHICLE — GPS CYBERSECURITY DEMO")
    log("INIT", f"Timestep : {timestep} ms")
    log("INIT", f"Camera   : {'ENABLED' if cam_ok else 'NOT FOUND'}")
    log("INIT", f"Speed    : {speed:.0f} km/h    Mode : {mode}")
    print(_line("─"))
    print("  CONTROLS")
    print("    A          Toggle Autonomous / Manual")
    print("    G          Inject GPS spoofing attack")
    print("    UP / DOWN  Speed +5 / -5 km/h")
    print("    LEFT/RIGHT Steer (Manual mode only)")
    print(_line("═"))
    print()

    # ── Main loop ─────────────────────────────────────────────────────────
    while driver.step() != -1:
        # update spoof influence
        if state == STATE_INJECTED:
            spoof_influence = min(1.0, spoof_influence + 0.05)
        else:
            spoof_influence = 0.0
        step += 1
        now   = time.time()

        # Camera warm-up
        if not cam_ready:
            if step >= WARMUP:
                cam_ready = True
                print()
                banner("PHASE 0 — NORMAL AUTONOMOUS OPERATION", "═")
                log("SYS  ", "Camera ready. Lane-following active.")
                log("GPS  ", "Sensor fusion online. DR anchored to real GPS.")
                log("INFO ", f"Cruise speed : {speed:.0f} km/h")
                log("INFO ", "Press G to inject a GPS spoofing attack.")
                print()
            else:
                driver.setCruisingSpeed(speed)
                driver.setSteeringAngle(0.0)
                continue

        # ==================================================================
        #  1. KEYBOARD
        # ==================================================================
        key = kb.getKey()

        if key in (ord('A'), ord('a')) and debounce(ord('A')):
            mode = MODE_MANUAL if mode == MODE_AUTONOMOUS else MODE_AUTONOMOUS
            pid.reset()
            print()
            log("MODE ", f">>> {'MANUAL — use arrow keys' if mode == MODE_MANUAL else 'AUTONOMOUS — following yellow line'} <<<")

        elif key in (ord('G'), ord('g')) and debounce(ord('G'), gap=1.5):
            if state == STATE_NORMAL:
                # Only allow injection from NORMAL state
                rv = gps.getValues()
                rx = rv[0]

                spoof_on  = True
                state     = STATE_INJECTED
                grace     = INJECT_GRACE_STEPS
                metrics   = {}
                pf        = dict(ph1=False, ph2=False, ph3=False,
                                 ph4=False, ph5=False, ph6=False)
                det.reset()

                if not pf['ph1']:
                    pf['ph1'] = True
                    print()
                    banner("PHASE 1 — GPS SPOOFING ATTACK INJECTED", "!")
                    log("ATTACK", "Rogue GPS transmitter activated")
                    log("ATTACK", f"Real vehicle position  : X = {rx:.2f} m")
                    log("ATTACK", f"Injected X offset      : +{GPS_SPOOF_OFFSET_X:.0f} m")
                    log("ATTACK", f"Fake GPS position      : X = {rx + GPS_SPOOF_OFFSET_X:.2f} m")
                    log("ATTACK", f"Vehicle does NOT know it is being deceived")
                    print()
                    banner("PHASE 2 — SENSOR FUSION ANALYSING", "─")
                    log("FUSION", f"Dead-reckoning seeding for {INJECT_GRACE_STEPS} frames "
                                  f"({INJECT_GRACE_STEPS * timestep / 1000:.1f} s)...")
                    log("FUSION", "Comparing GPS trajectory vs wheel odometry...")
                    log("FUSION", f"Divergence threshold   : {POSITION_DIVERGENCE_THRESHOLD_M} m")
                    log("FUSION", f"Evidence needed        : {EVIDENCE_WINDOW_STEPS} consecutive hits")
                    print()

        elif key == KEY_UP and debounce(KEY_UP, 0.15):
            if state not in (STATE_UNDER_ATTACK, STATE_STOPPED):
                tgt_speed = clamp(tgt_speed + SPEED_STEP_KPH, MIN_SPEED_KPH, MAX_SPEED_KPH)
                speed     = tgt_speed
                log("SPEED", f"Increased  →  {speed:.0f} km/h")

        elif key == KEY_DOWN and debounce(KEY_DOWN, 0.15):
            if state not in (STATE_UNDER_ATTACK, STATE_STOPPED):
                tgt_speed = clamp(tgt_speed - SPEED_STEP_KPH, MIN_SPEED_KPH, MAX_SPEED_KPH)
                speed     = tgt_speed
                log("SPEED", f"Reduced    →  {speed:.0f} km/h")

        elif key == KEY_LEFT and mode == MODE_MANUAL:
            steer = clamp(steer - MANUAL_STEER_STEP, -MANUAL_STEER_MAX, MANUAL_STEER_MAX)

        # Manual resume after stop
        elif key in (ord('R'), ord('r')) and debounce(ord('R')):
        
            if state == STATE_STOPPED:
                print()
                log("RESUME", "Manual recovery triggered by user (R key)")
        
                state = STATE_NORMAL
                mode  = MODE_AUTONOMOUS
                speed = RECOVERY_SPEED_KPH
        
                pid.reset()
                last_steer = 0.0
                lost_steps = 0
        
        elif key == KEY_RIGHT and mode == MODE_MANUAL:
            steer = clamp(steer + MANUAL_STEER_STEP, -MANUAL_STEER_MAX, MANUAL_STEER_MAX)

        # ==================================================================
        #  2. GPS READ + SPOOF INJECTION
        # ==================================================================
        rv        = gps.getValues()
        real_pos  = (rv[0], rv[2])
        obs_pos   = (real_pos[0] + GPS_SPOOF_OFFSET_X, real_pos[1]) if spoof_on else real_pos

        # ==================================================================
        #  3. WHEEL ODOMETRY
        # ==================================================================
        cs = driver.getCurrentSpeed()
        if cs is None: cs = 0.0
        spd_ms = kph_to_ms(abs(cs))

        # ==================================================================
        #  4. SPOOFING DETECTION
        # ==================================================================
        if state in (STATE_NORMAL, STATE_INJECTED):

            trusted = not spoof_on

            if grace > 0:
                # Seeding phase: update DR with spoofed position but suppress verdict
                grace -= 1
                det.update(obs_pos, spd_ms, dt_s, trusted=False)

                if grace == 0:
                    log("FUSION", "DR baseline ready — detection now active")
                    log("FUSION", "Monitoring for divergence between GPS and odometry...")

            else:
                detected, metrics = det.update(obs_pos, spd_ms, dt_s, trusted=trusted)

                if detected and not pf['ph3']:
                    pf['ph3'] = True
                    m = metrics
                    print()
                    banner("PHASE 3 — GPS SPOOF CONFIRMED", "!")
                    log("DETECT", "*** GPS SPOOFING ATTACK DETECTED ***")
                    log("DETECT", f"DR divergence      : {m['div']:.2f} m  "
                                  f"(threshold = {POSITION_DIVERGENCE_THRESHOLD_M} m)")
                    log("DETECT", f"GPS displacement   : {m['gps_disp']:.3f} m  "
                                  f"vs  Odometry : {m['odo_disp']:.3f} m")
                    log("DETECT", f"Implied GPS speed  : {m['impl_spd']:.1f} m/s  "
                                  f"(physical max = {MAX_PLAUSIBLE_GPS_SPEED_MS} m/s)")
                    log("DETECT", f"Evidence hits      : D={m['D']}  K={m['K']}  T={m['T']}")
                    log("ACTION", "Initiating SMOOTH EMERGENCY BRAKING...")
                    log("ACTION", f"Will stop safely then auto-resume in {STOPPED_HOLD_S:.0f} s")
                    print()
                    state = STATE_UNDER_ATTACK
                    steer = 0.0

        # ==================================================================
        #  5. CAMERA — YELLOW LINE DETECTION + DISPLAY OVERLAY
        # ==================================================================
        if cam_ok and mode == MODE_AUTONOMOUS and cam_ready \
                and state not in (STATE_UNDER_ATTACK, STATE_STOPPED):
            lerr, lconf, centroid_x, scan_start_px = ld.detect()
            if lconf > 0.005:
                last_steer = pid.compute(lerr, dt_s)
                lost_steps = 0
            else:
                lost_steps += 1
        elif mode == MODE_MANUAL:
            lerr, lconf = 0.0, 0.0
            lost_steps  = 0
        elif state in (STATE_UNDER_ATTACK, STATE_STOPPED):
            # Still run detection for display even when braking/stopped
            if cam_ok and cam_ready:
                lerr, lconf, centroid_x, scan_start_px = ld.detect()

        # ── Draw camera overlay on Display device ─────────────────────────
        if disp_ok and cam_ok and cam_ready and step % DISPLAY_EVERY == 0:
            _draw_camera_overlay(
                disp, cam, lerr, lconf, centroid_x, scan_start_px,
                state, mode, speed, steer
            )

        # ==================================================================
        #  6. STATE MACHINE — DRIVE COMMANDS
        # ==================================================================

        def auto_steer():
            nonlocal steer, last_steer
            if lconf > 0.005:
                steer = last_steer
            elif lost_steps < LOST_HOLD:
                steer = last_steer           # hold while line temporarily lost
            else:
                last_steer *= 0.97           # gentle decay after long loss
                steer       = last_steer

        # ── NORMAL / INJECTED (vehicle driving) ───────────────────────────
        if state == STATE_NORMAL:
            if mode == MODE_AUTONOMOUS:
                auto_steer()
        
            driver.setCruisingSpeed(speed)
            driver.setSteeringAngle(steer)
        
        elif state == STATE_INJECTED:
            if mode == MODE_AUTONOMOUS:
        
                gps_steer = gps_based_steering(real_pos, obs_pos)
        
                steer = (1 - spoof_influence) * last_steer + spoof_influence * gps_steer
        
            else:
                if key not in (KEY_LEFT, KEY_RIGHT):
                    steer *= 0.80
        
            driver.setCruisingSpeed(speed)
            driver.setSteeringAngle(steer)

        # ── UNDER ATTACK (smooth braking) ─────────────────────────────────
        elif state == STATE_UNDER_ATTACK:
            speed *= (1.0 - BRAKE_DECEL_RATE)
            driver.setCruisingSpeed(speed)
            driver.setSteeringAngle(0.0)

            # Print live braking updates every 0.5 s
            if step % max(1, int(0.5 / dt_s)) == 0 and speed > 0.5:
                log("BRAKE", f"Decelerating...  Speed : {speed:.1f} km/h")

            if speed < 0.4:
                speed    = 0.0
                state    = STATE_STOPPED
                stop_t   = now
                spoof_on = False
                det.reset()

                if not pf['ph4']:
                    pf['ph4'] = True
                    print()
                    banner("PHASE 4 — VEHICLE SAFELY HALTED", "=")
                    log("SECURE", "Vehicle stopped. All wheels locked.")
                    log("SECURE", "GPS attack signal has been terminated.")
                    log("SECURE", f"Real GPS position restored : X = {real_pos[0]:.2f} m")
                    log("SECURE", f"Holding for {STOPPED_HOLD_S:.0f} seconds — observe the console...")
                    print()

        # ── STOPPED (observable hold with countdown) ───────────────────────
        elif state == STATE_STOPPED:
            driver.setCruisingSpeed(0.0)
            driver.setSteeringAngle(0.0)

            elapsed   = now - stop_t if stop_t else 0.0
            remaining = max(0.0, STOPPED_HOLD_S - elapsed)

            # Print countdown every second
            if step % max(1, int(1.0 / dt_s)) == 0:
                log("WAIT ", f"GPS verified clean.  Auto-resume in {remaining:.0f} s  "
                             f"| Real pos : X={real_pos[0]:.2f} m  Z={real_pos[1]:.2f} m")

            elif state == STATE_STOPPED:
                driver.setCruisingSpeed(0.0)
                driver.setSteeringAngle(0.0)
            
                if step % max(1, int(1.0 / dt_s)) == 0:
                    log("WAIT ", "Vehicle stopped. Press 'R' to resume.")
            
        # ── RECOVERY (ramp back to cruise) ────────────────────────────────
        elif state == STATE_RECOVERY:
            speed = min(speed + 0.15, tgt_speed)
            if mode == MODE_AUTONOMOUS:
                auto_steer()
            elif key not in (KEY_LEFT, KEY_RIGHT):
                steer *= 0.80
            driver.setCruisingSpeed(speed)
            driver.setSteeringAngle(steer)

            if speed >= tgt_speed - 0.2 and not pf['ph6']:
                pf['ph6']  = True
                state      = STATE_NORMAL
                tgt_speed  = DEFAULT_SPEED_KPH
                speed      = RECOVERY_SPEED_KPH

                print()
                banner("PHASE 6 — SYSTEM NOMINAL", "=")
                log("NORM ", "Full autonomy restored.")
                log("NORM ", f"Cruise speed : {speed:.0f} km/h")
                log("NORM ", "GPS sensor fusion re-anchored to real GPS.")
                log("NORM ", "Press G to run the attack demonstration again.")
                print()

        # ==================================================================
        #  7. DASHBOARD  (once per second)
        # ==================================================================
        if now - last_db >= DASHBOARD_INTERVAL_S:
            last_db = now
            cd = 0.0
            if state == STATE_STOPPED and stop_t:
                cd = max(0.0, STOPPED_HOLD_S - (now - stop_t))
            dashboard(state, mode, speed, real_pos, obs_pos, spoof_on,
                      det, steer, lerr, lconf, metrics, grace, cd)

# =============================================================================
if __name__ == "__main__":
    main()
