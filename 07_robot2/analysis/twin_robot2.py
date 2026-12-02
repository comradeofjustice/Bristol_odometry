"""Robot-2 extension of the team's Python twin (twin.py is used unchanged).

Adds the two things robot-2 measurements showed the twin was missing:
  1. Stiction (two-threshold deadband): a stopped wheel starts only when |PWM| reaches
     its START threshold (robot 2 on the floor: L fwd 39, L back 33, R fwd 27, R back 39),
     a moving wheel keeps turning down to the STOP threshold (~15, = twin.py deadband).
     Values: individual deadband experiment (deadband_untethered_floor.csv, stopthreshold_lifted.csv).
  2. Physical wheel separation of robot 2 (B_phys), identified from the checkpoint headings.
and the controller variants that ran on robot 2:
  kick=False : original Path_Reproduction controller (robot 1 firmware)
  kick=True  : Path_Reproduction_Robot2_Kick (stalled commanded wheel raised to start+3 after 150 ms)
Both with CHECKPOINT_PAUSE_MS = 3000 as on robot 2.
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', '05_path_reproduction', 'twin'))

import math
from dataclasses import dataclass, replace
import pandas as pd
import twin as T

START = {"L+": 39.0, "L-": 33.0, "R+": 27.0, "R-": 39.0}   # robot 2, floor, PWM
KICK = {"L+": 42.0, "L-": 36.0, "R+": 30.0, "R-": 42.0}    # firmware values (start + 3)
STALL_MS = 150


class Robot2(T.Robot):
    stiction = True

    def target(self, u, k, side="L"):
        a = abs(u)
        moving = abs(self.vl if side == "L" else self.vr) > 1.0     # mm/s
        if self.stiction and not moving and a < START[side + ("+" if u >= 0 else "-")]:
            return 0.0
        return math.copysign(k * (a - self.model.deadband), u) if a > self.model.deadband else 0.0

    def step_1ms(self):
        m = self.model
        u_l = float(math.trunc(self.pwm_l))
        self.queue_r.append(float(math.trunc(self.pwm_r)))
        if len(self.queue_r) > m.right_delay_ms + 1:
            self.queue_r.pop(0)
        u_r = self.queue_r[0] if len(self.queue_r) > m.right_delay_ms else 0.0
        self.vl += (self.target(u_l, m.k_left, "L") - self.vl) / m.tau_ms
        self.vr += (self.target(u_r, m.k_right, "R") - self.vr) / m.tau_ms
        sl, sr = self.vl / 1000.0, self.vr / 1000.0
        mmc = 2 * math.pi * m.r / T.CPR
        self.nl += sl / mmc
        self.nr += sr / mmc
        ds, dth = (sl + sr) / 2.0, (sr - sl) / m.B
        self.x += ds * math.cos(self.th)
        self.y += ds * math.sin(self.th)
        self.th += dth


def run(model, kick=True, stiction=True, pause_ms=3000, path=T.PATH, ctrl_r=None, ctrl_B=None):
    """Same loop as twin.run(); adds the start-kick and stiction. Returns rows + end reason.
    ctrl_r, ctrl_B: wheel radius / separation used by the FIRMWARE (default = robot-1 values 16.36 / 83.48);
    Path_Reproduction_Robot2_Calibrated uses ctrl_r=16.10, ctrl_B=87.72."""
    ctrl_r = T.CTRL_R if ctrl_r is None else ctrl_r
    ctrl_B = T.CTRL_B if ctrl_B is None else ctrl_B
    m = model
    bot = Robot2(m); bot.stiction = stiction
    mmc = 2 * math.pi * ctrl_r / T.CPR
    ox = oy = oth = 0.0
    prev_l = prev_r = 0
    state, seg, seg_label = "PRE_ROLL", 0, 0
    seg_t0 = settle_t0 = off_t = 0
    seg_l0 = seg_r0 = 0
    tl = tr = 0.0
    kl = kr = 0; kl_t = kr_t = 0
    rows, t, last_log, reason = [], 0, -T.LOG_MS, "done"

    def start_segment(now, lc, rc):
        nonlocal seg_l0, seg_r0, seg_t0, tl, tr, seg_label, state, kl, kr, kl_t, kr_t
        sl, sr = T.wheel_distances(path[seg], ctrl_B)
        tl, tr = sl / mmc, sr / mmc
        seg_l0, seg_r0, seg_t0, seg_label, state = lc, rc, now, seg + 1, "MOVING"
        kl, kr, kl_t, kr_t = lc, rc, now, now

    while True:
        lc, rc = math.floor(bot.nl), math.floor(bot.nr)
        sl_, sr_ = (lc - prev_l) * mmc, (rc - prev_r) * mmc
        prev_l, prev_r = lc, rc
        ds = 0.5 * (sl_ + sr_)
        ox += ds * math.cos(oth); oy += ds * math.sin(oth); oth += (sr_ - sl_) / ctrl_B
        if state == "PRE_ROLL" and t >= T.PRE_ROLL_MS:
            start_segment(t, lc, rc)
        elif state == "MOVING":
            _, _, _, max_pwm = path[seg]
            dl, dr = lc - seg_l0, rc - seg_r0
            al, ar = abs(tl), abs(tr); tmax = max(al, ar)
            pl = dl / tl if al > 0.5 else 1.0
            pr = dr / tr if ar > 0.5 else 1.0
            p = (al * pl + ar * pr) / (al + ar)
            if p >= 1.0:
                bot.pwm_l = bot.pwm_r = 0.0; state, settle_t0 = "SETTLING", t
            elif t - seg_t0 >= T.SEGMENT_TIMEOUT_MS:
                bot.pwm_l = bot.pwm_r = 0.0; state, off_t = "POST_ROLL", t
                reason = f"timeout seg {seg+1}"; seg_label = len(path) + 1
            else:
                base = min(max(T.K_DIST * (1.0 - p) * tmax, T.MIN_PWM), max_pwm)
                if t - seg_t0 < T.RAMP_MS:
                    base = T.MIN_PWM + (base - T.MIN_PWM) * (t - seg_t0) / T.RAMP_MS
                mag_l = T.FF_DEADBAND + (base - T.FF_DEADBAND) * al / tmax
                mag_r = T.FF_DEADBAND + (base - T.FF_DEADBAND) * ar / tmax
                corr = max(-T.MAX_CORRECTION, min(T.MAX_CORRECTION, T.K_SYNC * (pl - pr) * tmax))
                cl, cr = mag_l - corr, mag_r + corr
                if kick:
                    if lc != kl: kl, kl_t = lc, t
                    if rc != kr: kr, kr_t = rc, t
                    if al > 0.5 and t - kl_t >= STALL_MS: cl = max(cl, KICK["L+" if tl >= 0 else "L-"])
                    if ar > 0.5 and t - kr_t >= STALL_MS: cr = max(cr, KICK["R+" if tr >= 0 else "R-"])
                bot.pwm_l = math.copysign(1.0, tl) * cl
                bot.pwm_r = math.copysign(1.0, tr) * cr
        elif state == "SETTLING" and t - settle_t0 >= T.SETTLE_MS + pause_ms:
            seg += 1
            if seg >= len(path):
                state, off_t, seg_label = "POST_ROLL", t, len(path) + 1
            else:
                start_segment(t, lc, rc)
        finished = state == "POST_ROLL" and t - off_t >= T.POST_ROLL_MS
        if t - last_log >= T.LOG_MS or finished:
            last_log = t
            rows.append((t, seg_label, round(bot.pwm_l, 1), round(bot.pwm_r, 1), lc, rc,
                         ox, oy, oth, bot.x, bot.y, bot.th))
        if finished or t > 200000:
            break
        for _ in range(T.CONTROL_MS):
            bot.step_1ms()
        t += T.CONTROL_MS
    df = pd.DataFrame(rows, columns=["time_ms", "segment", "left_pwm", "right_pwm", "left_counts",
                                     "right_counts", "x_mm", "y_mm", "theta_rad",
                                     "x_true_mm", "y_true_mm", "theta_true_rad"])
    return df, reason
