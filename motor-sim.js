/* Renault K9K 1.5 dCi — fiziksel motor modeli
   Tek bölgeli yanma çevrimi (çift Wiebe + Watson tutuşma gecikmesi + Woschni ısı kaybı),
   değişken geometrili turbo (enerji dengesi), common-rail, EGR, DPF, ısıl model,
   ECU (rölanti PI, duman limiti, devir sınırı, kesme, silindir dengesi, arıza teşhisi),
   debriyaj/şanzıman/araç dinamiği. Birimler SI; aksi belirtilmedikçe. */
(function (root) {
'use strict';
const clamp = (x, a, b) => x < a ? a : x > b ? b : x;
const lerp = (a, b, t) => a + (b - a) * t;
function interp(t, x) {
  if (x <= t[0][0]) return t[0][1];
  for (let i = 1; i < t.length; i++) if (x <= t[i][0]) { const a = t[i - 1], b = t[i]; return a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]); }
  return t[t.length - 1][1];
}
const R = 287, PAMB = 101325, LHV = 42.8 /* J/mg */, AFR = 14.5, RHO_D = 0.835 /* kg/L */;

/* ---- Motor geometrisi (K9K) ---- */
const G = { bore: 0.076, stroke: 0.0805, rod: 0.13375, cyl: 4 };
G.r = G.stroke / 2; G.A = Math.PI * G.bore * G.bore / 4; G.Vs = G.A * G.stroke; G.Vd = G.Vs * 4;
/* Çevrim açısı: 0 = ateşleme ÜÖN, 0-180 iş, 180-360 egzoz, 360-540 emme, 540-720 sıkıştırma */
const VALVE = { IVO: 350, IVC: 570, EVO: 130, EVC: 370, LI: 8.0, LE: 8.3 };
const FIRE = [0, 540, 180, 360]; // silindir 1,2,3,4 ateşleme ÜÖN'si (ateşleme sırası 1-3-4-2)

const VARIANTS = {
  70:  { key: 70,  label: '1.5 dCi 70 BG · Euro 4', kw: 50, nm: 160, rpmT: 1700, cr: 18.25, vgt: false, boost: 0.95, rail: 1400, dpf: false, egrCool: false, norm: 'Euro 4', turbo: 'Sabit geometri + wastegate', clutch: 260 },
  90:  { key: 90,  label: '1.5 dCi 90 BG · Euro 5', kw: 66, nm: 200, rpmT: 1750, cr: 15.7,  vgt: true,  boost: 1.15, rail: 1600, dpf: true,  egrCool: true,  norm: 'Euro 5', turbo: 'Değişken geometri (VGT)', clutch: 300 },
  110: { key: 110, label: '1.5 dCi 110 BG · Euro 5', kw: 81, nm: 240, rpmT: 1750, cr: 15.5, vgt: true,  boost: 1.35, rail: 1600, dpf: true,  egrCool: true,  norm: 'Euro 5', turbo: 'Değişken geometri (VGT)', clutch: 340 },
};

const VEH = { mass: 1395, r: 0.317, cdA: 0.35 * 2.65, crr: 0.011, final: 4.214, gears: { '-1': -3.545, 0: 0, 1: 3.727, 2: 2.048, 3: 1.393, 4: 1.029, 5: 0.756 }, eta: 0.92, Jw: 1.0 };
const J_ENG = 0.17, J_TURBO = 1.8e-5, RPM_CUT = 4850, RPM_SOFT = 4600;

function fullTorque(V, rpm) {
  const f4 = V.kw * 1000 / (4000 * Math.PI / 30) / V.nm;
  return V.nm * interp([[400, .36], [800, .50], [1000, .60], [1250, .78], [1500, .93], [V.rpmT, 1], [2750, 1], [3000, .975], [3500, (1 + f4) / 2 - .01], [4000, f4], [4500, f4 * .78], [RPM_CUT, f4 * .45], [5000, 0]], rpm);
}
function boostShape(rpm) { return interp([[700, .12], [1000, .38], [1250, .62], [1500, .86], [1750, 1], [3500, 1], [4500, .88]], rpm); }
function soiMap(rpm, load, cold) { return -2.5 + 4.0 * rpm / 1000 + 5 * load + (cold ? 3 : 0); } // derece ÜÖN öncesi
function railMap(V, rpm, load) { return 250 + (V.rail - 250) * clamp(0.42 * rpm / 4000 + 0.62 * load, 0, 1); }
function egrMap(rpm, load) { return 0.36 * clamp(1 - load / 0.6, 0, 1) * clamp(1 - (rpm - 2600) / 900, 0, 1); }
function fmep(rpm, Toil) { // bar (Chen-Flynn benzeri) + soğuk yağ viskozite çarpanı
  const n = rpm / 1000; const cold = clamp((85 - Toil) / 115, 0, 1);
  return (0.97 + 0.15 * n + 0.05 * n * n) * (1 + 1.5 * Math.pow(cold, 1.3));
}
const barToNm = 1e5 * G.Vd / (4 * Math.PI); // 1 bar ortalama basınç -> Nm
function wiebe(d, D, m) { return d <= 0 ? 0 : 1 - Math.exp(-6.9 * Math.pow(d / D, m + 1)); }

/* ---- Tek silindir kapalı çevrim ----
 o: rpm, m (şarj kütlesi kg, EGR dahil), Tchg, cr, Q (mg), pilot (mg), soi (°ÜÖN önce), egr, rail (bar),
    Twall (K), leak (1/s), glow (kızdırma), pexh (Pa)
 out (ops.): p,T,hrr Float32Array(361) -180..180° */
const DEG = Math.PI / 180;
function cycle(o, out) {
  const Vc = G.Vs / (o.cr - 1), A = G.A, r = G.r, l = G.rod;
  const vol = th => { const a = th * DEG, s = Math.sin(a); return Vc + A * (r + l - r * Math.cos(a) - Math.sqrt(l * l - r * r * s * s)); };
  const rpm = Math.max(o.rpm, 20), dps = rpm * 6, Sp = 2 * G.stroke * rpm / 60;
  const dth = 0.5, ivc = VALVE.IVC - 720, evo = VALVE.EVO;
  let th = ivc, V = vol(th), m = o.m, T = o.Tchg, p = m * R * T / V;
  const p0 = p;
  const Qt = Math.max(0, o.Q), Qp = Math.min(o.pilot || 0, Qt * 0.5), Qm = Qt - Qp;
  const air = m * (1 - o.egr) * 1e6;
  const lam = Qt > 0.05 ? air / (Qt * AFR) : 99;
  const etac = lam >= 1.45 ? 0.985 : Math.max(0.55, 0.985 - 0.55 * (1.45 - lam) * (1.45 - lam));
  const Ep = Qp * LHV * etac, Em = Qm * LHV * etac;
  const soiM = -o.soi, soiP = soiM - 16;
  const atom = Math.pow(1600 / Math.max(o.rail, 150), 0.3);
  const Dd = clamp(17 + 0.55 * Qm * (1 + 0.7 * o.egr) * atom + rpm * 0.0028, 16, 90);
  let socP = null, socM = null, failP = false, failM = false, beta = 0, xbP = 0, xbM = 0, idMs = 0, Tsoi = 0, igP = 0, igM = 0;
  let gross = 0, pmax = p, apmax = th, Tmax = T, dpmax = 0, qw = 0, qrel = 0;
  if (out) for (let d = -180; d <= Math.floor(ivc); d++) { const k = d + 180; out.p[k] = p0; out.T[k] = d < ivc ? o.Tchg : T; out.hrr[k] = 0; }
  const n = Math.round((evo - ivc) / dth);
  for (let i = 0; i < n; i++) {
    const th1 = th + dth, V1 = vol(th1), dV = V1 - V;
    const gf = o.glow || 0;
    // Tutuşma gecikmesi: Livengood-Wu integrali, Watson korelasyonu + soğuk buharlaşma cezası, kızdırma bujisi sıcak noktası
    const tauNow = () => 3.45 * Math.pow(p / 1e5, -1.02) * Math.exp(2100 / T) * Math.exp(Math.max(0, lerp(700, 610, gf) - T) / 30) * lerp(1, 0.5, gf);
    const dtms = dth / dps * 1000;
    if (Qp > 0 && socP === null && !failP && th >= soiP) {
      igP += dtms / tauNow();
      if (igP >= 1) socP = th; else if (th > 45) failP = true;
    }
    if (Qm > 0 && socM === null && !failM && th >= soiM) {
      if (igM === 0) Tsoi = T;
      const pilotLit = Qp > 0 && socP !== null && th > socP + 2;
      igM += dtms / (tauNow() * (pilotLit ? 0.35 : 1));
      if (igM >= 1) {
        socM = th; idMs = (th - soiM) / dps * 1000;
        const phi = 1 / Math.max(lam, 1);
        beta = clamp(1 - 0.926 * Math.pow(phi, 0.37) * Math.pow(Math.max(idMs, 0.05), -0.26), 0.05, 0.85) * (pilotLit ? 0.3 : 1);
      } else if (th > 45) failM = true;
    }
    let dQ = 0;
    if (socP !== null && !failP) { const x = wiebe(th1 - socP, 6, 2); dQ += Ep * (x - xbP); xbP = x; }
    if (socM !== null && !failM) { const x = beta * wiebe(th1 - socM, 7, 2) + (1 - beta) * wiebe(th1 - socM, Dd, 0.9); dQ += Em * (x - xbM); xbM = x; }
    qrel += dQ;
    const w = 2.28 * Sp * (T > 1000 ? 1 + (T - 1000) / 1100 : 1) + 0.3;
    const h = 3.26 * Math.pow(G.bore, -0.2) * Math.pow(p / 1000, 0.8) * Math.pow(T, -0.55) * Math.pow(w, 0.8);
    const area = 2.5 * A + Math.PI * G.bore * (V / A);
    const dt = dth / dps;
    const Qw = h * area * (T - o.Twall) * dt; qw += Qw;
    const lk = clamp(o.leak * (p / 5e6) * dt, 0, 0.2); m *= 1 - lk; p *= 1 - lk;
    const g = clamp(1.38 - 0.08 * (T - 300) / 1000, 1.26, 1.38);
    const dp = (-g * p * dV + (g - 1) * (dQ - Qw)) / V;
    gross += (p + dp / 2) * dV;
    p += dp; V = V1; th = th1; T = p * V / (R * m);
    if (p > pmax) { pmax = p; apmax = th; }
    if (T > Tmax) Tmax = T;
    const dpd = dp / dth / 1e5; if (dpd > dpmax) dpmax = dpd;
    if (out) { const k = th + 180; if (k === Math.floor(k)) { out.p[k] = p; out.T[k] = T; out.hrr[k] = dQ / dth; } }
  }
  // Egzoz supabı açılışı -> blowdown
  const pE = p, TE = T, g = 1.3;
  for (let d = evo; d < 180; d++) {
    const V1 = vol(d + 1); const p1 = o.pexh + (pE - o.pexh) * Math.exp(-(d + 1 - evo) / 11);
    gross += (p + p1) / 2 * (V1 - V); p = p1; V = V1;
    if (out) { const k = d + 1 + 180; out.p[k] = p; out.T[k] = TE * Math.pow(p / pE, (g - 1) / g); out.hrr[k] = 0; }
  }
  const unb = (Ep + Em) - qrel; // geç yanan / yanmayan enerji egzoza
  const texh = TE * Math.pow(o.pexh / pE, (g - 1) / g) + Math.max(0, unb) * 0.8 / (o.m * 1150) + 25;
  const imepG = gross / G.Vs, pmep = o.pexh - o.Tint_p;
  return { imep: imepG - pmep, imepG, pmax, apmax, Tmax, dpmax, qw, lam, etac, idMs, beta, misfire: Qt > 0.3 && failM && socP === null, socM, Tsoi, texh, Dd, qrel };
}

/* ================= SİMÜLATÖR ================= */
function createSim() {
  const S = {};
  S.G = G; S.VALVE = VALVE; S.FIRE = FIRE; S.VARIANTS = VARIANTS; S.VEH = VEH;
  S.in = { pedal: 0, brake: 0, clutch: 0, gear: 0, key: 0, starter: false, autoClutch: true, ac: false, payload: 150, grade: 0, Tamb: 20, timeScale: 1, regen: false, noFuel: false };
  S.faults = { inj3: false, leak2: false, boostLeak: false, egrStuck: false, railWeak: false, glow: false, thermo: false, dpf: false };
  S.arr = [0, 1, 2, 3].map(() => ({ p: new Float32Array(361), T: new Float32Array(361), hrr: new Float32Array(361) }));
  S.motored = { p: new Float32Array(361), T: new Float32Array(361), hrr: new Float32Array(361) };
  S.cyl = [{}, {}, {}, {}];

  S.calibrate = function () {
    const V = S.V, tbl = [];
    for (let rpm = 400; rpm <= 5000; rpm += 200) {
      const tq = fullTorque(V, rpm);
      const brake = (Q, load) => {
        const b = V.boost * boostShape(rpm) * load, PR = 1 + b;
        const T2 = 293 * (1 + (Math.pow(PR, 0.286) - 1) / 0.68), Tc = T2 - 0.75 * (T2 - 293);
        const pint = PAMB * PR, ev = clamp(0.9 - 0.05 * Math.pow((rpm - 2600) / 2400, 2), 0.75, 0.9);
        const m = ev * pint * G.Vs / (R * Tc);
        const pexh = pint + 0.1e5 + 0.12e5 * (rpm / 4000) ** 2;
        const c = cycle({ rpm, m, Tchg: Tc, cr: V.cr, Q, pilot: rpm < 3200 ? Math.min(1.5, Q * 0.3) : 0, soi: soiMap(rpm, load, false), egr: 0, rail: railMap(V, rpm, load), Twall: 368, leak: 2, glow: false, pexh, Tint_p: pint });
        return c.imep / 1e5 * barToNm - fmep(rpm, 95) * barToNm - 2;
      };
      const solve = (target, load) => { let lo = 0, hi = 90; for (let i = 0; i < 40; i++) { const mid = (lo + hi) / 2; if (brake(mid, load) < target) lo = mid; else hi = mid; } return (lo + hi) / 2; };
      const Qf = tq > 0 ? solve(tq, 1) : 0;
      const Q0 = Math.min(solve(0, 0), Qf * 0.6);
      tbl.push([rpm, Qf, Q0, tq]);
    }
    S.cal = tbl;
    S.calQf = tbl.map(r => [r[0], r[1]]);
    S.calQ0 = tbl.map(r => [r[0], r[2]]);
  };
  S.Qfull = rpm => interp(S.calQf, rpm);
  S.Q0 = rpm => interp(S.calQ0, rpm);
  S.fullTorque = rpm => fullTorque(S.V, rpm);

  S.setVariant = function (k) { S.V = VARIANTS[k]; S.calibrate(); };

  S.reset = function (warm) {
    const Ta = S.in.Tamb + 273.15;
    Object.assign(S, {
      w: 0, rpm: 0, theta: 0, syncRev: 0, running: false, crankT: 0, runT: 0, stallT: 0,
      Tcool: warm ? 88 + 273.15 : Ta, Toil: warm ? 92 + 273.15 : Ta, Tdpf: Ta, T3: Ta, T3s: Ta, T4: Ta,
      Nt: 0, vgt: 0.6, vgtI: 0, wg: 0, boost: 0, boostT: 0, p3: PAMB, p4: PAMB, rail: 0, railT: 0,
      egr: 0, egrCmd: 0, soot: 0.28, Q: 0, Qcmd: 0, Qk: [0, 0, 0, 0], bal: [0, 0, 0, 0], pilot: 0, post: 0, soi: 0,
      idleI: 0, idleT: 800, Tcmd: 0, pedalF: 0, cut: false, limp: false, smokeLim: false,
      v: 0, locked: false, engage: 0, autoEng: 1, autoPhase: 'idle', lastGear: 0,
      preheat: 0, glowOn: false, Tgp: S.in.Tamb, glowF: 0, afterglow: 0, keyT: 0,
      fuelL: 0, dist: 0, simT: 0, thermT: 0, vbat: 12.6, oilP: 0, fan: false, thermo: 0,
      Tb: 0, Ti: 0, Tfric: 0, Tpump: 0, Tacc: 0, Tst: 0, P: 0, mair: 0, mexh: 0, lam: 99, fsn: 0, nox: 0, misfires: 0, ripple: 0,
      imep: 0, imepK: [0, 0, 0, 0], comb: null, regenActive: false, mafMg: 0, airExp: 0,
      t0_100: null, accelStart: null, accelBest: null,
      dtc: S.dtc || {}, mon: {},
    });
    S.dtc = {};
    S.cycleOut();
  };

  /* görselleştirme için silindir dizilerini güncelle */
  S.cycleOut = function () { };

  const DTC = {
    P0087: 'Ray basıncı çok düşük — yüksek basınç pompası / regülatör',
    P0299: 'Turbo şarj basıncı yetersiz (underboost) — hortum/intercooler kaçağı',
    P0263: 'Silindir 1 katkı/denge hatası', P0266: 'Silindir 2 katkı/denge hatası',
    P0269: 'Silindir 3 katkı/denge hatası', P0272: 'Silindir 4 katkı/denge hatası',
    P0402: 'EGR akışı fazla — EGR valfi açık kalmış',
    P0380: 'Kızdırma bujisi devresi arızası',
    P0128: 'Soğutma suyu termostat sıcaklığına ulaşmıyor',
    P2463: 'DPF partikül (is) birikimi aşırı',
    P0217: 'Motor aşırı ısınma',
    P0524: 'Motor yağ basıncı çok düşük',
  };
  S.DTC = DTC;
  const MIL = { P0087: 1, P0299: 1, P0263: 1, P0266: 1, P0269: 1, P0272: 1, P0402: 1, P0380: 1, P0128: 1, P2463: 1 };
  function setDtc(code) {
    const d = S.dtc[code];
    if (d && d.active) return;
    S.dtc[code] = { code, desc: DTC[code], active: true, count: (d ? d.count : 0) + 1, mil: !!MIL[code], ff: { rpm: Math.round(S.rpm), Tcool: Math.round(S.Tcool - 273.15), v: Math.round(S.v * 3.6), boost: +(S.boost).toFixed(2), rail: Math.round(S.rail) } };
  }
  function mon(code, cond, tSet, dt) { const m = S.mon[code] = S.mon[code] || 0; S.mon[code] = cond ? m + dt : Math.max(0, m - dt * 0.5); if (S.mon[code] > tSet) setDtc(code); }
  S.clearDtc = function () { for (const k in S.dtc) delete S.dtc[k]; S.mon = {}; S.limp = false; S.bal = [0, 0, 0, 0]; };

  /* ========== ANA ADIM ========== */
  S.step = function (dt) {
    const I = S.in, V = S.V, F = S.faults;
    const Ta = I.Tamb + 273.15, ts = I.timeScale, dtT = dt * ts;
    S.simT += dt;
    let rpm = S.rpm = Math.max(0, S.w * 30 / Math.PI);
    const key = I.key > 0;
    const Tc = S.Tcool - 273.15;

    /* --- Elektrik / ön ısıtma --- */
    if (key) S.keyT += dt; else { S.keyT = 0; S.preheat = 0; }
    if (key && S.keyT < dt * 1.5) {
      S.preheat = Tc < 60 ? clamp(1.2 + (20 - Tc) * 0.22, 0.6, 12) : 0.3;
    }
    if (S.preheat > 0) S.preheat = Math.max(0, S.preheat - dt);
    const cranking = key && I.starter && !S.running && rpm < 900;
    if (S.running && Tc < 60 && S.afterglow < 180) S.afterglow += dtT;
    S.glowOn = key && !F.glow && ((S.preheat > 0 && Tc < 60) || ((cranking || (S.running && S.afterglow < 180)) && Tc < 60));
    if (key && F.glow) setDtc('P0380');
    S.Tgp += ((S.glowOn ? 1080 : S.Tcool - 273.15) - S.Tgp) * Math.min(1, dt / (S.glowOn ? 1.5 : 6));
    S.glowF = clamp((S.Tgp - 250) / 650, 0, 1);

    /* --- Pedal filtresi, rölanti hedefi --- */
    S.pedalF += (I.pedal - S.pedalF) * Math.min(1, dt * 9);
    const cold = Tc < 40;
    S.regenActive = I.regen && S.running && V.dpf && Tc > 60 && S.soot > 0.05;
    let idleT = 800 + clamp((50 - Tc) * 3.2, 0, 180) + (I.ac ? 50 : 0);
    if (S.regenActive && I.gear === 0) idleT = 2300;
    S.idleT = idleT;

    /* --- Hava yolu (önceki adım turbo durumundan) --- */
    const PR = 1 + 1.2 * Math.pow(S.Nt / 200, 2);
    let p2 = PAMB * PR - 0.006e5 * Math.pow(S.mair / 0.06, 2);
    if (F.boostLeak) p2 = PAMB + (p2 - PAMB) * 0.4;
    S.boost = (p2 - PAMB) / 1e5;
    const T2 = Ta * (1 + (Math.pow(PR, 0.286) - 1) / 0.68);
    const eps = 0.62 + 0.25 * clamp(S.v / 25, 0, 1);
    const Tic = T2 - eps * (T2 - Ta);
    S.T2 = T2; S.Tic = Tic;

    /* --- ECU yakıt / tork talebi --- */
    const Tf = fullTorque(V, rpm);
    const Qf = S.Qfull(rpm), Q0 = S.Q0(rpm);
    let Tdrv = S.pedalF > 0.012 ? S.pedalF * Tf * (S.limp ? 0.6 : 1) : -999;
    let Tidle = -999;
    if (S.running) {
      const err = idleT - rpm;
      Tidle = clamp(0.14 * err + S.idleI, -40, 110);
      if (I.autoClutch && S.autoPhase === 'press' && S.v > 1) Tdrv = -999;
      if (Tidle >= Tdrv - 1) S.idleI = clamp(S.idleI + err * 0.12 * dt, -15, 80);
    }
    let Tdes = Math.max(Tdrv, Tidle); if (Tdes < -900) Tdes = 0;
    S.Tcmd += clamp(Tdes - S.Tcmd, -2500 * dt, 1100 * dt);
    if (S.pedalF < 0.02 && rpm > Math.max(1300, idleT + 400) && !S.regenActive) S.cut = true;
    if (S.cut && (rpm < Math.max(1100, idleT + 250) || S.pedalF > 0.03)) S.cut = false;
    const load = clamp(S.Qcmd / Math.max(Qf, 1), 0, 1);
    const egrCmd = (V.dpf || true) && Tc > 55 && S.running && !S.regenActive ? egrMap(rpm, load) * (V.key === 70 ? 0.85 : 1) : 0;
    S.egrCmd = egrCmd;
    const egr = F.egrStuck ? Math.max(egrCmd, 0.38) : egrCmd;
    S.egr += (egr - S.egr) * Math.min(1, dt * 6);
    const ev = clamp(0.9 - 0.05 * Math.pow((rpm - 2600) / 2400, 2), 0.75, 0.9) * (1 - 0.05 * clamp(S.p3 / p2 - 1, -0.5, 1.5));
    const Tegr = V.egrCool ? Math.min(S.T3, 410) : Math.min(S.T3, 560);
    const Tchg = Tic * (1 - S.egr) + Tegr * S.egr;
    const mch = ev * p2 * G.Vs / (R * Tchg); // kg/silindir/çevrim
    const airMg = mch * (1 - S.egr) * 1e6;
    S.mafMg = airMg; S.Tchg = Tchg;

    let Q;
    if (!key || I.noFuel) Q = 0;
    else if (cranking || (!S.running && rpm > 80)) Q = (S.rail >= 160 && rpm > 80 && S.syncRev > 1.5) ? clamp(22 - 0.15 * Tc, 10, 28) : 0;
    else if (!S.running) Q = 0;
    else {
      Q = S.Tcmd >= 0 ? Q0 + S.Tcmd / Math.max(Tf, 20) * (Qf - Q0) : Q0 * (1 + S.Tcmd / 15);
      Q = Math.max(0, Q);
      const Qsm = airMg / (AFR * 1.15);
      S.smokeLim = Q > Qsm && S.pedalF > 0.05;
      Q = Math.min(Q, Qsm, Qf * (S.limp ? 0.6 : 1.04));
      if (S.cut) Q = 0;
      if (rpm > RPM_SOFT) Q *= clamp((RPM_CUT - rpm) / (RPM_CUT - RPM_SOFT), 0, 1);
    }
    S.Qcmd = Q;

    /* --- Common rail --- */
    S.railT = key ? (S.running ? railMap(V, rpm, load) : 300) : 0;
    const cap = F.railWeak ? 60 + rpm * 0.38 : 120 + rpm * 0.9;
    const railGoal = key && rpm > 30 ? Math.min(S.railT, cap) : 0;
    const dRail = (railGoal - S.rail) * Math.min(1, dt / (railGoal > S.rail ? 0.09 : (key ? 0.12 : 1.5)));
    S.rail += railGoal > S.rail ? Math.min(dRail, rpm * (F.railWeak ? 1.2 : 2.4) * dt) : dRail;
    const railF = S.rail < 200 ? clamp(S.rail / 200, 0, 1) : 1;
    S.pilot = S.running && rpm < 3200 && Q > 0.8 ? Math.min(1.5, Q * 0.3) : (cranking && Q > 0 ? 2 : 0);
    S.post = S.regenActive ? 9 : 0;
    S.soi = soiMap(rpm, load, cold);
    S.injMs = Q > 0 ? (Q - S.pilot) / (0.86 * Math.sqrt(Math.max(S.rail, 100))) : 0;

    /* --- Silindir dengesi (rölantide) --- */
    const balActive = S.running && rpm < 1200 && S.pedalF < 0.02 && Tc > 40 && !S.cut;

    /* --- Çevrim hesabı, her silindir --- */
    const glow = S.glowF;
    const pexh = S.p3;
    let imSum = 0, Ti = 0, texh = 0, mis = 0, Qsum = 0;
    for (let k = 0; k < 4; k++) {
      let qk = Q > 0 ? Math.max(0, Q + (balActive || Math.abs(S.bal[k]) > 0 ? S.bal[k] : 0)) : 0;
      if (F.inj3 && k === 2) qk *= 0.35;
      qk *= railF;
      S.Qk[k] = qk; Qsum += qk;
      const c = cycle({ rpm, m: mch, Tchg, cr: V.cr, Q: qk, pilot: Math.min(S.pilot, qk * 0.5), soi: S.soi, egr: S.egr, rail: S.rail, Twall: S.Tcool + 15, leak: (F.leak2 && k === 1) ? 180 : 2, glow, pexh, Tint_p: p2 }, S.arr[k]);
      S.cyl[k] = c; S.imepK[k] = c.imep;
      imSum += c.imep; texh += c.texh; if (c.misfire) mis++;
    }
    const imep = imSum / 4;
    S.imep = imep; S.misfiring = mis;
    S.comb = S.cyl[0];
    // motored (karşılaştırma)
    S.mot = cycle({ rpm, m: mch, Tchg, cr: V.cr, Q: 0, pilot: 0, soi: 0, egr: 0, rail: 0, Twall: S.Tcool + 15, leak: 2, glow, pexh, Tint_p: p2 }, S.motored);
    if (balActive) {
      for (let k = 0; k < 4; k++) S.bal[k] = clamp(S.bal[k] - (S.imepK[k] - imep) / 1e5 * 0.9 * dt, -3, 3);
    }
    // Zayıf silindir: düzeltme pozitif sınırda. Fazla yakıt veren silindir: negatif sınırda ve başka zayıf silindir yokken.
    const bMax = Math.max(...S.bal);
    ['P0263', 'P0266', 'P0269', 'P0272'].forEach((c, k) => mon(c, balActive && (S.bal[k] > 2.5 || (S.bal[k] < -2.6 && bMax < 1.5)), 3, dt));

    Ti = imep / 1e5 * barToNm;
    const Tfric = fmep(rpm, S.Toil - 273.15) * barToNm * (rpm < 5 ? 0.9 : 1);
    const Tacc = S.running || rpm > 300 ? 2 + (I.ac ? 7 : 0) + (S.glowOn ? 0.6 : 0) : 0;
    let Tst = 0;
    if (cranking) {
      const batt = 0.6 + 0.4 * clamp((I.Tamb + 20) / 40, 0, 1);
      Tst = 92 * batt * Math.max(0, 1 - rpm / 420);
    }
    S.Ti = Ti; S.Tfric = Tfric; S.Tacc = Tacc; S.Tst = Tst;
    // ripple: silindir dengesizliği -> anlık devir dalgalanması
    const sd = Math.sqrt(S.imepK.reduce((a, x) => a + (x - imep) * (x - imep), 0) / 4) / 1e5;
    S.ripple = rpm > 200 ? clamp(sd * 1e5 * G.Vs / (J_ENG * S.w) * 30 / Math.PI, 0, 300) : 0;
    S.sdImep = sd;

    /* --- Güç aktarma: debriyaj + araç (alt adımlar) --- */
    const gear = I.gear, ig = VEH.gears[gear] || 0, itot = ig * VEH.final;
    if (gear !== S.lastGear) { S.locked = false; if (I.autoClutch) { S.autoPhase = gear === 0 ? 'idle' : 'press'; S.autoT = 0; S.autoEng = 0; } S.lastGear = gear; }
    // otomatik debriyaj
    if (I.autoClutch) {
      if (gear === 0) S.autoEng = 0;
      else if (S.autoPhase === 'press') { S.autoT += dt; S.autoEng = 0; if (S.autoT > 0.25) S.autoPhase = 'engage'; }
      else if (S.autoPhase === 'engage') {
        const launch = 950 + 1400 * S.pedalF;
        if (!S.running) S.autoEng = 0;
        else if (rpm > launch - 50) S.autoEng = Math.min(1, S.autoEng + dt * (S.v * 3.6 > 8 ? 2.5 : 1.1));
        else if (rpm < 800) S.autoEng = Math.max(0, S.autoEng - dt * 2.5);
        if (S.locked && S.autoEng > 0.95) { S.autoEng = 1; S.autoPhase = 'locked'; }
      } else if (S.autoPhase === 'locked') {
        S.autoEng = 1;
        if (rpm < 760 && S.pedalF < 0.05) { S.autoPhase = 'engage'; S.autoEng = 0.1; S.locked = false; }
        if (!S.running) S.autoEng = 0;
      } else S.autoEng = 0;
    }
    const manEng = clamp((1 - I.clutch - 0.12) / 0.55, 0, 1);
    const engage = gear === 0 ? 0 : (I.autoClutch ? Math.min(S.autoEng, manEng) : manEng);
    S.engage = engage;
    const capC = V.clutch * Math.pow(engage, 1.6);
    const mveh = VEH.mass + 75 + I.payload;
    const meff = mveh + 4 * VEH.Jw / (VEH.r * VEH.r);
    const alpha = Math.atan(I.grade / 100);
    const Fbmax = I.brake * mveh * 9.81 * 0.95;
    const n = 12, h = dt / n;
    const Teng0 = Ti - Tfric - Tacc;
    for (let s = 0; s < n; s++) {
      const r = S.w * 30 / Math.PI;
      const Tst2 = cranking ? 92 * (0.6 + 0.4 * clamp((I.Tamb + 20) / 40, 0, 1)) * Math.max(0, 1 - r / 420) : 0;
      let Te = Teng0 + Tst2;
      if (S.w < 0.5 && Te < 0) Te = Ti + Tst2 > 0 ? Ti + Tst2 - Tfric * 0.2 : 0; // statik
      const v = S.v;
      const Fres = mveh * 9.81 * (VEH.crr * Math.cos(alpha) * Math.tanh(v / 0.3) + Math.sin(alpha)) + 0.5 * 1.2 * VEH.cdA * v * Math.abs(v);
      const Fbr = Fbmax * Math.tanh(v / 0.15);
      if (itot !== 0 && capC > 0) {
        const wt = v / VEH.r * itot;
        if (S.locked) {
          const Jv = meff * VEH.r * VEH.r / (itot * itot);
          const Tload = (Fres + Fbr) * VEH.r / itot / VEH.eta;
          const a = (Te - Tload) / (J_ENG + Jv);
          const Tc = Te - J_ENG * a;
          if (Math.abs(Tc) > capC) S.locked = false;
          else { S.w = Math.max(0, S.w + a * h); S.v = S.w * VEH.r / itot; }
        }
        if (!S.locked) {
          const dw = S.w - wt;
          const Tc = capC * Math.sign(dw);
          S.w = Math.max(0, S.w + (Te - Tc) / J_ENG * h);
          S.v += (Tc * itot * VEH.eta / VEH.r - Fres - Fbr) / meff * h;
          const wt2 = S.v / VEH.r * itot, dw2 = S.w - wt2;
          if (engage > 0.25 && (Math.sign(dw2) !== Math.sign(dw) || Math.abs(dw2) < 0.5)) {
            const Jv = meff * VEH.r * VEH.r / (itot * itot);
            const wc = Math.max(0, (J_ENG * S.w + Jv * wt2) / (J_ENG + Jv));
            S.locked = true; S.w = wc; S.v = wc * VEH.r / itot;
          }
        }
      } else {
        S.locked = false;
        S.w = Math.max(0, S.w + Te / J_ENG * h);
        S.v += (-Fres - Fbr) / meff * h;
      }
      // fren tutma
      if (Math.abs(S.v) < 0.06 && Fbmax > 0) {
        const Fgrade = mveh * 9.81 * Math.sin(alpha);
        const Fdrv = S.locked ? 0 : (itot !== 0 && capC > 0 ? capC * clamp((S.w - S.v / VEH.r * itot) / 3, -1, 1) * itot * VEH.eta / VEH.r : 0);
        if (Fbmax > Math.abs(Fdrv - Fgrade)) { S.v = 0; if (S.locked) S.w = 0; }
      }
      if (Math.abs(S.v) < 0.02 && Math.abs(Fres) < mveh * 9.81 * VEH.crr && !(S.locked) && I.grade === 0) {
        // durgun araç: yuvarlanma direnci hareketi engeller
      }
    }
    rpm = S.rpm = S.w * 30 / Math.PI;
    S.Tb = Teng0; S.P = S.Tb * S.w / 1000;

    /* --- Çalışma durumu --- */
    const fired = Q > 0.3 && S.misfiring < 4;
    if (!S.running && key && rpm > 480 && fired) { S.running = true; S.runT = 0; S.afterglow = 0; }
    if (S.running) { S.runT += dt; if (rpm < 280 || !key) { S.running = false; S.cut = false; S.idleI = 0; S.Tcmd = 0; } }
    if (S.running && S.misfiring > 0) S.misfires += S.misfiring * rpm / 120 * dt;

    /* --- Turbo (enerji dengesi) --- */
    const cyc = rpm / 120 * 4; // çevrim/s toplam (silindir başı * 4)
    const mfuel = Qsum / 4 * 1e-6 * cyc;
    S.mair = mch * (1 - S.egr) * cyc;
    S.mexh = S.mair + mfuel;
    S.T3 += (texh / 4 * (key && rpm > 50 ? 1 : 0) + (rpm < 50 ? Ta : 0) - S.T3) * Math.min(1, dt / 0.35);
    if (S.post > 0 && S.running) {/* post enjeksiyon motor torku üretmez, DOC'ta yanar */}
    S.T3s += (S.T3 - S.T3s) * Math.min(1, dt / 1.4);
    const dpfDp = V.dpf ? 1.1e6 * S.mexh * S.mexh * (1 + 3 * S.soot) * (S.T3 / 800) * (F.dpf ? 1.3 : 1) : 0.6e6 * S.mexh * S.mexh;
    S.p4 = PAMB + 0.015e5 * clamp(S.mexh / 0.06, 0, 1.5) + dpfDp;
    let area;
    const Nt = S.Nt;
    if (V.vgt) {
      let tgt = V.boost * boostShape(rpm) * Math.pow(clamp((load - 0.08) / 0.92, 0, 1), 0.9);
      if (S.limp) tgt = Math.min(tgt, 0.4);
      if (!S.running) tgt = 0;
      S.boostT = tgt;
      const e = tgt - S.boost;
      const ff = interp([[800, .55], [1500, .85], [2500, .6], [4000, .35]], rpm) * (tgt > 0.05 ? 1 : 0.35);
      S.vgtI = clamp(S.vgtI + e * 0.8 * dt, -0.5, 0.5);
      S.vgt = clamp(ff + 1.1 * e + S.vgtI, 0.05, 0.95);
      if (S.boost > tgt + 0.25) S.vgt = 0.05;
      area = 1 - 0.8 * S.vgt;
    } else {
      S.boostT = S.running ? V.boost * boostShape(rpm) * Math.pow(clamp((load - 0.08) / 0.92, 0, 1), 0.9) : 0;
      S.wg = clamp((S.boost - (V.boost - 0.12)) / 0.25, 0, 1);
      area = 0.55 + 0.9 * S.wg;
      S.vgt = 0;
    }
    const K = 3.0e9;
    const m = Math.max(S.mexh, 1e-5);
    S.p3 = (S.p4 + Math.sqrt(S.p4 * S.p4 + 4 * K * m * m * S.T3 / (area * area))) / 2;
    const turbFrac = V.vgt ? 1 : (0.55 / area);
    const Pt = 0.62 * m * turbFrac * 1150 * S.T3 * (1 - Math.pow(S.p4 / S.p3, 0.248));
    const mcomp = S.mair * (F.boostLeak ? 1.5 : 1);
    const Pc = mcomp * 1005 * Ta * (Math.pow(PR, 0.286) - 1) / 0.68;
    const Pf = 0.004 * Nt * Nt + 2;
    const om = Math.max(Nt * 1000 * Math.PI / 30, 300);
    let omN = Nt * 1000 * Math.PI / 30 + (Pt - Pc - Pf) / (J_TURBO * om) * dt;
    S.Nt = clamp(omN * 30 / Math.PI / 1000, 0, 240);
    S.Pt = Pt; S.Pc = Pc;

    /* --- Lambda, duman, NOx --- */
    S.lam = Qsum > 0.2 ? (airMg * 4) / (Qsum * AFR) : 99;
    const lamE = Math.min(S.lam, 9);
    S.fsn = Qsum > 0.2 ? clamp(0.08 + 4.2 * Math.exp(-(lamE - 1) * 5.2) + (S.rail < 600 ? 0.4 * (600 - S.rail) / 600 : 0), 0, 6) : 0;
    const Tad = S.comb ? S.comb.Tmax : 300;
    S.nox = Qsum > 0.2 ? clamp(Math.exp((Tad - 2100) / 160) * (1 - S.egr) * 380 * clamp(1 - 1 / lamE, 0, 1) * 2.2, 0, 2500) : 0; // ppm (gösterge)

    /* --- DPF --- */
    let Tdoc = S.T3 - (S.T3 - S.T3 * Math.pow(S.p4 / S.p3, 0.248)) * 0.66; // türbin sonrası
    S.T4 = Tdoc;
    if (S.post > 0 && S.mexh > 0) Tdoc += S.post * 1e-6 * cyc / 4 * 4 * LHV * 1e6 * 0.95 / (S.mexh * 1150) * 0.6;
    S.Tdoc = Tdoc;
    S.Tdpf += (Tdoc - S.Tdpf) * Math.min(1, dtT / 25) + (S.mexh < 0.002 ? (Ta - S.Tdpf) * Math.min(1, dtT / 400) : 0);
    if (V.dpf) {
      S.soot += S.fsn * S.mexh * 0.0009 * dtT;
      const Td = S.Tdpf - 273.15;
      if (Td > 550) S.soot -= (Td - 550) / 100 * 0.004 * dtT * (S.soot + 0.05);
      else if (Td > 350) S.soot -= (Td - 350) / 200 * 0.00006 * dtT;
      if (F.dpf && S.soot < 0.95) S.soot = 0.95;
      S.soot = clamp(S.soot, 0, 1.6);
      if (S.regenActive && S.soot < 0.06) S.in.regen = false;
    }

    /* --- Isıl model (soğutma suyu, yağ) --- */
    let qWall = 0; for (let k = 0; k < 4; k++) qWall += S.cyl[k].qw || 0;
    const Pcool = Math.max(0, qWall * rpm / 120) * 1.15 + Math.max(0, Tfric) * S.w * 0.55;
    const thermo = F.thermo ? 1 : clamp((S.Tcool - 273.15 - 89) / 12, 0, 1);
    S.thermo = thermo;
    if (S.Tcool - 273.15 > 99) S.fan = key; if (S.Tcool - 273.15 < 95) S.fan = false;
    const UA = (90 + 260 * clamp(Math.abs(S.v) / 15, 0, 2.6) + (S.fan ? 450 : 0)) * (0.06 + 0.94 * thermo) * (key || S.w > 1 ? 1 : 0.15);
    const Qrad = UA * (S.Tcool - Ta) + 14 * (S.Tcool - Ta);
    S.Tcool += (Pcool - Qrad) / 36000 * dtT;
    S.Pcool = Pcool;
    S.Toil += ((S.Tcool + 6 + 12 * load * clamp(rpm / 4000, 0, 1)) - S.Toil) * Math.min(1, dtT / 140) + (rpm < 1 ? 0 : 0);
    const visc = Math.exp(0.022 * (100 - (S.Toil - 273.15)));
    S.oilP = rpm > 30 ? Math.min(5.0, (0.32 + 1.12 * rpm / 1000) * Math.sqrt(clamp(visc, 0.7, 5))) : 0;

    /* --- Akü / şarj --- */
    const vb0 = 12.6 - clamp((10 - I.Tamb) * 0.01, 0, 0.3);
    S.vbat = cranking ? vb0 - 2.2 - clamp((10 - I.Tamb) * 0.04, 0, 1.2) : (S.running ? 14.2 - (S.glowOn ? 0.25 : 0) - (I.ac ? 0.1 : 0) : (key ? vb0 - (S.glowOn ? 0.5 : 0.08) : vb0));

    /* --- Yakıt tüketimi, mesafe, 0-100 --- */
    const fuelLs = mfuel / RHO_D; // L/s
    S.fuelLh = fuelLs * 3600;
    S.fuelL += fuelLs * dt; S.dist += Math.abs(S.v) * dt;
    S.l100 = Math.abs(S.v) > 1.4 ? S.fuelLh / (Math.abs(S.v) * 3.6) * 100 : null;
    const kmh = S.v * 3.6;
    if (kmh < 0.5 && I.gear > 0) S.accelStart = null;
    if (S.accelStart === null && kmh >= 0.5 && kmh < 3 && I.gear > 0) S.accelStart = S.simT;
    if (S.accelStart !== null && kmh >= 100) { S.t0_100 = S.simT - S.accelStart; S.accelBest = S.accelBest ? Math.min(S.accelBest, S.t0_100) : S.t0_100; S.accelStart = -1; }
    if (S.accelStart === -1 && kmh < 1) S.accelStart = null;

    /* --- Arıza teşhis monitörleri --- */
    if (S.running) {
      mon('P0087', S.railT - S.rail > 250, 1.5, dt);
      mon('P0299', S.boostT - S.boost > 0.3 && rpm > 1700, 3, dt);
      mon('P0402', S.egrCmd < 0.05 && S.egr > 0.2 && rpm > 1100, 3, dt);
      mon('P0128', F.thermo && S.runT * ts > 900 && Tc < 75, 1, dt);
      mon('P2463', V.dpf && S.soot > 0.92, 2, dt);
      mon('P0217', Tc > 117, 2, dt);
      mon('P0524', S.oilP < 0.4 && rpm > 600, 2, dt);
      if (S.dtc.P0087 && S.dtc.P0087.active || S.dtc.P0299 && S.dtc.P0299.active) S.limp = true;
    }

    /* --- Krank açısı (fiziksel), senkron --- */
    S.theta = (S.theta + S.w * dt * 180 / Math.PI) % 720;
    S.syncRev = key && rpm > 40 ? S.syncRev + S.w * dt / (2 * Math.PI) : 0;
  };

  S.setVariant(90);
  S.reset(true);
  return S;
}

const API = { createSim, cycle, VARIANTS, G, VALVE, FIRE, VEH, fullTorque, interp, clamp, lerp };
if (typeof module !== 'undefined' && module.exports) module.exports = API; else root.K9K = API;
})(this);
