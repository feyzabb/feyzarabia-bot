"""Race Against Machine: guvenilir baslangic surucusu.

Fikir:
  1. Pist merkez cizgisinden pürüzsüz bir "yaris cizgisi" (racing line) cikar.
  2. Cizginin egriliginden her nokta icin guvenli hiz hesapla (v^2 <= mu*g*r),
     sonra geriye dogru frenleme mesafesini ekle (speed profile).
  3. Gizli tutunma (mu) degerini fren sirasinda olcerek ogren; o zamana kadar
     en kotu degeri (alt sinir) kullan.
  4. Pure-pursuit ile direksiyon, hedef hiza gore gaz/fren, uzun duzlukte boost.
  5. Takilma/duvar durumunda kurtarma modu.

Debug ciktisi sadece stderr'e yazilir. stdout sadece cevaplar icindir.
"""

import json
import math
import sys

# ----------------------------------------------------------------- ayarlar
import os
SAFETY_LAT = float(os.environ.get("RAM_LAT", 1.0))    # viraj hizinda tutunmanin ne kadarini kullanalim (dusuk = daha guvenli)
SAFETY_BRAKE = float(os.environ.get("RAM_BRAKE", 0.95))  # fren planinda tutunmanin ne kadarini kullanalim
EDGE_MARGIN = float(os.environ.get("RAM_EDGE", 1.8))    # yaris cizgisi pist kenarina en fazla bu kadar (m) yaklasir
MU_DEFAULT = [0.95, 0.55, 0.35]   # asfalt, cakil, cim: kurallardaki ALT sinirlar
MU_MAX = [1.15, 0.75, 0.50]
W0 = float(os.environ.get("RAM_W0", 1.0))
ZETA = float(os.environ.get("RAM_ZETA", 0.8))
REMEASURE_TICKS = 300
GRIP_USE = float(os.environ.get('RAM_GRIP', 0.97))
DIAG = os.environ.get('RAM_DIAG') == '1'  # ayrintili teshis gunlugu


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def log(*a):
    print(*a, file=sys.stderr)


class Track:
    def __init__(self, pts, verge):
        self.pts = pts
        self.n = len(pts)
        self.verge = verge
        n = self.n
        # merkez cizgisinin birim normali (sola dogru)
        self.nx = [0.0] * n
        self.ny = [0.0] * n
        for i in range(n):
            a = pts[i - 1]
            b = pts[(i + 1) % n]
            dx, dy = b[0] - a[0], b[1] - a[1]
            L = math.hypot(dx, dy) or 1.0
            self.nx[i] = -dy / L
            self.ny[i] = dx / L

    def racing_line(self, margin):
        """Egriligi azaltan cizgi: noktalari komsularinin ortasina dogru, pist icinde kalarak kaydir."""
        pts, n = self.pts, self.n
        lim = [max(0.0, p[2] / 2 - margin) for p in pts]
        off = [0.0] * n
        cx = [p[0] for p in pts]
        cy = [p[1] for p in pts]
        nx, ny = self.nx, self.ny
        for k, iters in ((12, 60), (6, 80), (3, 120), (1, 200)):
            for _ in range(iters):
                lx = [cx[i] + off[i] * nx[i] for i in range(n)]
                ly = [cy[i] + off[i] * ny[i] for i in range(n)]
                new = off[:]
                for i in range(n):
                    a = i - k
                    b = (i + k) % n
                    mx = (lx[a] + lx[b]) * 0.5 - lx[i]
                    my = (ly[a] + ly[b]) * 0.5 - ly[i]
                    o = off[i] + 0.5 * (mx * nx[i] + my * ny[i])
                    li = lim[i]
                    new[i] = -li if o < -li else li if o > li else o
                off = new
        self.off = off
        self.lx = [cx[i] + off[i] * nx[i] for i in range(n)]
        self.ly = [cy[i] + off[i] * ny[i] for i in range(n)]
        # segment uzunluklari ve egrilik (3 nokta cemberi, +-3 nokta ~ 15 m)
        lx, ly = self.lx, self.ly
        self.ds = [math.hypot(lx[(i + 1) % n] - lx[i], ly[(i + 1) % n] - ly[i]) for i in range(n)]
        kap = [0.0] * n
        k = 3
        for i in range(n):
            ax, ay = lx[i - k], ly[i - k]
            bx, by = lx[i], ly[i]
            qx, qy = lx[(i + k) % n], ly[(i + k) % n]
            cross = (bx - ax) * (qy - ay) - (by - ay) * (qx - ax)
            d1 = math.hypot(bx - ax, by - ay)
            d2 = math.hypot(qx - bx, qy - by)
            d3 = math.hypot(qx - ax, qy - ay)
            den = d1 * d2 * d3
            kap[i] = (2 * cross / den) if den > 1e-9 else 0.0
        self.kappa_s = kap  # isaretli egrilik (+ = sola donus)
        # hiz icin: biraz yumusat ama tepe degerini koru
        self.kappa = [max(abs(kap[i - 1]), abs(kap[i]), abs(kap[(i + 1) % n])) for i in range(n)]
        # cizginin yonu her noktada
        self.hd = [math.atan2(ly[(i + 1) % n] - ly[i - 1], lx[(i + 1) % n] - lx[i - 1]) for i in range(n)]


class Bot:
    def __init__(self, init):
        self.me = init["you"]
        self.k = init["constants"]
        self.setup = init.get("setup", {})
        tr = init["track"]
        self.track = Track(tr["points"], tr.get("verge", 6.0))
        self.track.racing_line(EDGE_MARGIN)
        self.mu = MU_DEFAULT[:]          # yuzey tutunma tahmini (lastik/aero haric)
        self.mu_known = [False, False, False]
        self.idx = None
        self.prev = None                 # (car, komut) bir onceki tik
        self.last_measure = -10 ** 9
        self.stuck_ticks = 0
        self.recover = 0
        self.profile_key = None
        self.vmax = None

    # ------------------------------------------------------------ fizik yardimcilari
    def tyre(self, dist):
        k = self.k
        life = k.get("TYRE_LIFE", 8000.0)
        g = k.get("TYRE_GRIP", 1.0) * (1 - k.get("TYRE_WEAR", 0.03) * min(dist, life) / life)
        if dist > life:
            g *= 1 - k.get("TYRE_CLIFF", 0.2) * min(1.0, (dist - life) / k.get("TYRE_CLIFF_LENGTH", 800.0))
        return g

    def aero(self, v):
        return max(0.5, 1 + self.k.get("DOWNFORCE", 0.0) * v * v)

    # ------------------------------------------------------------ hiz profili
    def build_profile(self, tyre):
        t = self.track
        n = t.n
        G = self.k["G"]
        df = self.k.get("DOWNFORCE", 0.0)
        vmax = [0.0] * n
        mus = [0.0] * n
        for i in range(n):
            surf = t.pts[i][3]
            mu = self.mu[1] if surf == 1 else self.mu[0]
            mu *= tyre
            mus[i] = mu
            kap = t.kappa[i]
            a = mu * G * SAFETY_LAT
            if kap < 1e-4:
                v2 = 120.0 ** 2
            else:
                r = 1.0 / kap
                den = 1 - a * r * df
                v2 = a * r / den if den > 0.05 else 120.0 ** 2
            vmax[i] = min(120.0, math.sqrt(v2))
        # geriye dogru: frenleme mesafesi (iki tur, cunku pist kapali dongu)
        for _ in range(2):
            for j in range(n - 1, -1, -1):
                i = j
                nxt = (j + 1) % n
                a = min(self.k["BRAKE_ACCEL"], mus[i] * G * SAFETY_BRAKE)
                lim = math.sqrt(vmax[nxt] ** 2 + 2 * a * t.ds[i])
                if lim < vmax[i]:
                    vmax[i] = lim
        self.vmax = vmax
        self.mus = mus

    # ------------------------------------------------------------ konum
    def nearest(self, x, y):
        t = self.track
        n = t.n
        lx, ly = t.lx, t.ly
        if self.idx is None:
            rng = range(n)
        else:
            rng = [(self.idx + d) % n for d in range(-15, 40)]
        best, bi = 1e18, 0
        for i in rng:
            d = (lx[i] - x) ** 2 + (ly[i] - y) ** 2
            if d < best:
                best, bi = d, i
        if self.idx is not None and best > 30.0 ** 2:  # kaybolduk: tum piste bak
            for i in range(n):
                d = (lx[i] - x) ** 2 + (ly[i] - y) ** 2
                if d < best:
                    best, bi = d, i
        self.idx = bi
        return bi, math.sqrt(best)

    # ------------------------------------------------------------ tutunma olcumu
    def measure(self, car):
        """Onceki tikte tam fren (-1) bastiysak, enerji artisindan gercek mu'yu hesapla."""
        if self.prev is None:
            return
        pc, (thr, st, bo) = self.prev
        k = self.k
        if thr != -1 or bo != 0 or k.get("BOOST_SYSTEM", 0) != 0 or k.get("BOOST_REGEN", 0) <= 0:
            return
        if car["energy"] >= 0.9999 or pc["energy"] >= 0.9999:
            return
        surf = pc["surface"]
        if surf == 2:
            surf_i = 2
        elif surf == 1:
            surf_i = 1
        else:
            surf_i = 0
        h = car["heading"]
        fx, fy = math.cos(h), math.sin(h)
        nx, ny = -fy, fx
        vlong = pc["vx"] * fx + pc["vy"] * fy
        vside = pc["vx"] * nx + pc["vy"] * ny
        if vlong < 3:
            return
        dE = car["energy"] - pc["energy"]
        along = dE / (k["BOOST_REGEN"] * k["DT"])   # |aLong| fren sonrasi
        B = k["BRAKE_ACCEL"]
        if along >= B * 0.999 or along <= 0:
            return  # kayma yok -> mu hakkinda sadece alt sinir bilgisi
        aside = vside / k["DT"]
        total = math.hypot(B, aside)
        maxA = along * total / (B * k["SLIDE_FACTOR"])
        mu = maxA / k["G"] / (self.tyre(pc.get("distance", 0.0)) * self.aero(vlong))
        if surf == 3:
            mu /= k.get("KERB_GRIP", 0.85)
        if 0.1 < mu < 2.0:
            old = self.mu[surf_i]
            self.mu[surf_i] = mu
            self.mu_known[surf_i] = True
            if abs(old - mu) > 0.005:
                log(f"mu[{surf_i}] olculdu: {mu:.4f} (eski {old:.4f})")
                self.profile_key = None

    # ------------------------------------------------------------ ana karar
    def step(self, msg):
        car = next(c for c in msg["cars"] if c["id"] == self.me)
        tick = msg["tick"]
        self.measure(car)
        k = self.k
        x, y, h = car["x"], car["y"], car["heading"]
        vx, vy = car["vx"], car["vy"]
        speed = math.hypot(vx, vy)
        vlong = vx * math.cos(h) + vy * math.sin(h)
        t = self.track
        n = t.n

        tyre = self.tyre(car.get("distance", 0.0))
        if self.profile_key is None:
            self.build_profile(1.0)   # lastik asinmasi asagida sqrt(tyre) ile olceklenir
            self.profile_key = 1
        tscale = math.sqrt(tyre)

        i, dist = self.nearest(x, y)

        # ---- takilma kurtarma: uzun sure cok yavassak geri gel
        if tick > 60 and speed < 1.5:
            self.stuck_ticks += 1
        else:
            self.stuck_ticks = 0
        if self.stuck_ticks > 30 and self.recover == 0:
            self.recover = 30
        # hedef nokta (pure pursuit)
        look = 7.0 + 0.45 * max(speed, 0.0)
        j = i
        acc = 0.0
        while acc < look:
            acc += t.ds[j]
            j = (j + 1) % n
        tx, ty = t.lx[j], t.ly[j]
        alpha = wrap(math.atan2(ty - y, tx - x) - h)

        if self.recover > 0:
            self.recover -= 1
            # geri vites, direksiyonu ters cevir
            steer = -clamp(alpha * 2, -1, 1)
            return (-1, steer, 0), tick

        # cizgi takibi: egrilik on-besleme + yon ve yanal hata geri beslemesi
        v_eff = max(abs(vlong), 1.0)
        pv = max(speed, 3.0) * k["DT"] * 1.0   # bir tik ilerideki noktayi kullan
        jf = i
        acc = 0.0
        while acc < pv:
            acc += t.ds[jf]
            jf = (jf + 1) % n
        kap_ff = (t.kappa_s[jf] + t.kappa_s[(jf + 1) % n] + t.kappa_s[jf - 1]) / 3.0
        hdg_path = t.hd[i]
        he = wrap(h - hdg_path)
        # yanal hata (+ = cizginin solunda)
        e = (x - t.lx[i]) * (-math.sin(hdg_path)) + (y - t.ly[i]) * math.cos(hdg_path)
        w0 = W0
        yaw_rate = v_eff * kap_ff - 2 * ZETA * w0 * he - w0 * w0 * e / max(v_eff, 5.0)
        turn_scale = min(1.0, abs(vlong) / k["YAW_FULL_SPEED"])
        steer = yaw_rate / (k["YAW_MAX"] * max(turn_scale, 0.15))
        if abs(alpha) > 1.2 or dist > 8.0:  # cizgiden cok uzak / ters: hedef noktaya don
            steer = clamp(alpha * 3, -1, 1)
        steer = clamp(steer, -1, 1)

        # ---- hedef hiz: biraz ileriye bak (tepki gecikmesi)
        vt = self.vmax[i] * tscale
        jj = i
        acc = 0.0
        horizon = max(5.0, speed * 0.15)
        while acc < horizon:
            acc += t.ds[jj]
            jj = (jj + 1) % n
            if self.vmax[jj] * tscale < vt:
                vt = self.vmax[jj] * tscale
        # cizgiden uzaksak (cim, kayma) yavasla
        half = t.pts[i][2] / 2
        if dist > half:
            vt = min(vt, 12.0)
        elif dist > 3.0:
            vt *= 0.95

        G = k["G"]
        mu_here = self.mus[i] * tyre
        brake_frac = clamp(mu_here * G * 0.98 / k["BRAKE_ACCEL"], 0.2, 1.0)
        boost = 0
        if speed < vt - 0.3:
            throttle = 1.0
        elif speed < vt + 0.4:
            throttle = clamp((vt - speed) * 0.8 + 0.3, 0.0, 1.0)
        else:
            throttle = -brake_frac
            # olcum: frenlemeye baslarken bir tik tam fren (kaydirarak) -> mu ogren
            if (tick - self.last_measure) > REMEASURE_TICKS or not self.mu_known[0]:
                surf = car["surface"]
                if surf in (0, 3) and abs(steer) < 0.5 and speed > 12 and car["energy"] < 0.98:
                    throttle = -1
                    self.last_measure = tick

        # henuz mu bilinmiyorsa erken bir test freni (duz yolda, 1 tik)
        if not self.mu_known[0] and tick - self.last_measure > 40 and speed > 15 \
                and abs(steer) < 0.3 and car["surface"] == 0 and car["energy"] < 0.98:
            throttle = -1
            self.last_measure = tick
        # cakil icin de ayni, cakilda ilk kez
        if not self.mu_known[1] and car["surface"] == 1 and speed > 12 and abs(steer) < 0.5 \
                and tick - self.last_measure > 10 and car["energy"] < 0.98:
            throttle = -1
            self.last_measure = tick

        # ---- boost: tam gazdayken, hiz yuksek ve ileride uzun sure frene gerek yoksa
        if throttle >= 1.0 and speed > 25 and car["energy"] > 0.02:
            ahead = int(speed * 1.2 / 5) + 2
            mn = tscale * min(self.vmax[(i + d) % n] for d in range(0, min(ahead, n), 2))
            if mn > speed + 8:
                boost = 1

        # ---- tutunma butcesi (friction circle): gaz+fren+donus toplam tutunmayi asmasin.
        # Asarsa motor arabayi kaydirir (SLIDE_FACTOR) ve her sey %20 kotulesir.
        measuring = (throttle == -1)
        sn = car["surface"]
        if sn == 2:
            mu_s = self.mu[2]
        elif sn == 1:
            mu_s = self.mu[1]
        elif sn == 3:
            mu_s = self.mu[0] * k.get("KERB_GRIP", 0.85)
        else:
            mu_s = self.mu[0]
        maxA = mu_s * tyre * self.aero(vlong) * G
        turn_scale = min(1.0, abs(vlong) / k["YAW_FULL_SPEED"])
        if abs(vlong) > 2.0 and turn_scale > 0:
            # yeni yan hiz ~ vside - vlong*yaw*DT; bunu tutunma sinirinda tut
            vside0 = -vx * math.sin(h) + vy * math.cos(h)
            sgn = 1 if vlong > 0 else -1
            cap = GRIP_USE * maxA * k["DT"]
            lo = (vside0 - cap) / (abs(vlong) * k["DT"])
            hi = (vside0 + cap) / (abs(vlong) * k["DT"])
            if sgn < 0:
                lo, hi = -hi, -lo
            yaw = clamp(steer * k["YAW_MAX"] * turn_scale, lo, hi) if lo <= hi else (lo + hi) / 2
            yaw = clamp(yaw, -k["YAW_MAX"] * turn_scale, k["YAW_MAX"] * turn_scale)
            steer = yaw / (k["YAW_MAX"] * turn_scale)
            nh = h + yaw * (1 if vlong > 0 else -1) * k["DT"]
            vside_new = -vx * math.sin(nh) + vy * math.cos(nh)
            vlong_new = vx * math.cos(nh) + vy * math.sin(nh)
            a_side = abs(vside_new) / k["DT"]
            avail = math.sqrt(max(0.0, (GRIP_USE * maxA) ** 2 - a_side ** 2))
            if not measuring:
                vv = max(abs(vlong_new), 1.0)
                revs = 1.0 if vlong_new < k.get("REV_LIMIT_SPEED", 75.0) else 0.0
                power = 1 - k.get("DAMAGE_POWER_LOSS", 0.5) * car.get("damage", 0.0)
                if throttle > 0:
                    eng = min(k["ENGINE_ACCEL"], k["ENGINE_POWER"] / vv) * revs * power
                    if boost:
                        extra = min(k.get("BOOST_ACCEL", 0), k.get("BOOST_POWER", 0) / vv) * revs * power
                        if eng + extra > avail:
                            boost = 0
                    if eng > 0 and throttle * eng > avail:
                        throttle = max(0.0, avail / eng)
                elif throttle < 0 and vlong_new > 0.5:
                    throttle = -min(-throttle, avail / k["BRAKE_ACCEL"])

        if DIAG:
            vs = -vx * math.sin(h) + vy * math.cos(h)
            log(f"D {tick} {i} {speed:.2f} {vt:.2f} {e:.2f} {vs:.2f} {car['surface']} {throttle:.2f} {steer:.3f} {kap_ff:.4f} {he:.3f}")
        if tick % 2 == 0:
            print(f"@ line {x:.1f} {y:.1f} {tx:.1f} {ty:.1f}; say {speed*3.6:.0f}/{vt*3.6:.0f}", file=sys.stderr)
        return (throttle, steer, boost), tick


def main():
    init = json.loads(sys.stdin.readline())
    bot = Bot(init)
    log(f"hazir: {bot.track.n} nokta")
    for line in sys.stdin:
        msg = json.loads(line)
        if msg.get("type") != "tick":
            continue
        try:
            (thr, st, bo), _ = bot.step(msg)
        except Exception as e:  # asla cokme: guvenli komut gonder
            log("HATA:", repr(e))
            thr, st, bo = 0.3, 0.0, 0
        car = next((c for c in msg["cars"] if c["id"] == bot.me), None)
        if car is not None:
            bot.prev = (car, (thr, st, bo))
        print(f"{thr:.4f} {st:.4f} {bo}", flush=True)


main()
