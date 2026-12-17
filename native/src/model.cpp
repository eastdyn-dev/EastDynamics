// EastDynamics native core - 15-DOF derivative, RK4 step and outputs; line-for-line port of VehicleModel.cs / Simulation.cs.
#include "model.hpp"
#include <cstring>

namespace ed {

// ------------------------------------------------------------------ aero
AeroCoeffs AeroModel::mapEval(double f, double r, double yaw) const {
    double df = clamp(f, FMin - 5, FMax + 5) - F0, dr = clamp(r, RMin - 5, RMax + 5) - R0, y = mn(std::fabs(yaw), YawMax + 1);
    double xf[8]; int k = 0; xf[k++] = 1;
    if (UseF) xf[k++] = df; if (UseR) xf[k++] = dr; if (UseF2) xf[k++] = df * df; if (UseR2) xf[k++] = dr * dr; if (UseFR) xf[k++] = df * dr; if (UseYaw) xf[k++] = y;
    double fv = 0, rv = 0, dv = 0;
    for (int i = 0; i < k; i++) fv += CFront[i] * xf[i];
    for (int i = 0; i < k; i++) rv += CRear[i] * xf[i];
    for (int i = 0; i < k; i++) dv += CDrag[i] * xf[i];
    double cl = fv + rv;
    AeroCoeffs c; c.ClA = cl; c.CdA = mx(0, dv); c.FrontShare = std::fabs(cl) > 1e-9 ? fv / cl : 0.5;
    return c;
}

AeroCoeffs AeroModel::at(double frontRh, double rearRh, double yawDeg, double speedMs) const {
    AeroCoeffs c = useMap ? mapEval(frontRh, rearRh, yawDeg) : base;
    if (sourcesActive) {
        double vKmh = std::isnan(speedMs) ? refSpeedKmh : std::fabs(speedMs) * 3.6;
        double vars[VAR_N] = {vKmh, frontRh, rearRh, yawDeg};
        c.ClA = clA.eval(c.ClA, vars); c.CdA = cdA.eval(c.CdA, vars); c.FrontShare = bal.eval(c.FrontShare, vars);
    }
    c.ClA *= clAScale; c.CdA *= cdAScale; c.FrontShare = clamp(c.FrontShare + balShift, 0, 1);
    return c;
}

// ------------------------------------------------------------------ powertrain, brakes, conditions
double Model::IronLoss(double rpm) const {
    double f = pt.rotLoss.n() > 1 ? pt.rotLoss.lin(std::fabs(rpm)) : 0;
    double s = pt.spinLoss.n() > 1 ? pt.spinLoss.lin(std::fabs(rpm)) : 0;
    return mx(0, f) + mx(0, s);
}
double Model::DragTorque(double rpm) const {
    rpm = std::fabs(rpm); if (rpm < 1e-6) return 0; double r = mx(rpm, 2500);
    return IronLoss(r) / (r * 2 * PI / 60);
}
double Model::MotorDragHub(int i, double omegaWheel) const {
    if (!Driven[i] || !pt.motorDragInSolve || std::fabs(omegaWheel) < 1e-3) return 0;
    double share = pt.singleDiff ? (double)pt.motors / nDriven : 1.0;
    double td = DragTorque(MotorRpm(omegaWheel));
    double d = td * pt.ratio / mx(0.5, pt.efficiency) * share;
    return std::fabs(omegaWheel) < 0.5 ? d * omegaWheel / 0.5 : d * sgn(omegaWheel);
}
double Model::MaxWheelTorque(int i, double omega) const {
    if (!Driven[i]) return 0;
    double perMotorShare = pt.singleDiff ? (double)pt.motors / nDriven : 1.0;
    double rpm = MotorRpm(omega), t = MaxTorqueAt(rpm);
    if (pt.hasEnv) t = mn(t, pt.env.lin(rpm));
    return t * perMotorShare * pt.ratio * pt.efficiency;
}
double Model::PowerFactor(double speedKmh) const {
    double f = PowerScalePct / 100;
    if (PowerV2Kmh > PowerV1Kmh && speedKmh > PowerV1Kmh) { double t = mn(1, (speedKmh - PowerV1Kmh) / (PowerV2Kmh - PowerV1Kmh)); f *= 1 + t * (PowerAtV2Pct / 100 - 1); }
    return mx(0, f);
}
double Model::BiasAt(double speedMs) const {
    double vars[VAR_N] = {speedMs * 3.6, NaN(), NaN(), NaN()};
    return clamp(bias.eval(BiasFront, vars), 0, 1);
}
double Model::ElectricalPower(double pmech, const double* x) const {
    if (pmech <= 0) return 0;
    double loss = 0; int nm = pt.motors > 1 ? pt.motors : 1;
    double omAvg = 0; int nd = 0; for (int i = 0; i < 4; i++) if (Driven[i]) { omAvg += std::fabs(x[S::Om + i]); nd++; }
    omAvg /= (nd > 1 ? nd : 1);
    double rpm = MotorRpm(omAvg), tm = pmech / mx(1, omAvg * pt.ratio) / nm;
    double I = tm * pt.kt; loss += nm * (1.5 * I * I * pt.windingR + pt.rotLoss.lin(rpm));
    return (pmech / pt.efficiency + loss) * (1 + pt.inverterLoss);
}

static inline double TanhE(double v) { if (v > 20) return 1; if (v < -20) return -1; return 1 - 2 / (Exp(2 * v) + 1); }

// ------------------------------------------------------------------ suspension elements
void Model::ElementGeom(int a, double sLmm, double sRmm, double len[2], double dLds[2][2], double& thL, double& thR) const {
    len[0] = len[1] = 0; dLds[0][0] = dLds[0][1] = dLds[1][0] = dLds[1][1] = 0; thL = thR = 0;
    const Rocker& rk = rockers[a];
    if (!rk.present) return;
    double dthL, dthR;
    rk.thetaAndSlope(0, sLmm, thL, dthL); rk.thetaAndSlope(1, sRmm, thR, dthR);
    double cL = Cos(thL), sL = Sin(thL), cR = Cos(thR), sR = Sin(thR);
    if (!rk.corner) {
        Vec3 hL = rk.rotatePointCS(0, rk.hev[0], cL, sL), hR = rk.rotatePointCS(1, rk.hev[1], cR, sR);
        Vec3 rL = rk.rotatePointCS(0, rk.rol[0], cL, sL), rR = rk.rotatePointCS(1, rk.rol[1], cR, sR);
        Vec3 eh = hL - hR; len[0] = eh.norm(); eh = eh / len[0]; Vec3 er = rL - rR; len[1] = er.norm(); er = er / len[1];
        dLds[0][0] = dot(eh, rk.dPointDTheta(0, hL)) * dthL; dLds[0][1] = -dot(eh, rk.dPointDTheta(1, hR)) * dthR;
        dLds[1][0] = dot(er, rk.dPointDTheta(0, rL)) * dthL; dLds[1][1] = -dot(er, rk.dPointDTheta(1, rR)) * dthR;
    } else {
        Vec3 pL = rk.rotatePointCS(0, rk.hev[0], cL, sL), pR = rk.rotatePointCS(1, rk.hev[1], cR, sR);
        Vec3 eL = pL - rk.rol[0]; len[0] = eL.norm(); eL = eL / len[0]; Vec3 eR = pR - rk.rol[1]; len[1] = eR.norm(); eR = eR / len[1];
        dLds[0][0] = dot(eL, rk.dPointDTheta(0, pL)) * dthL; dLds[1][1] = dot(eR, rk.dPointDTheta(1, pR)) * dthR;
    }
}

double Model::Stops(const AxleSprings& sp, double smm) {
    double f = 0;
    if (smm > sp.bumpStopTravel) { double d = smm - sp.bumpStopTravel, lin = sp.bumpStopRate * d * (1 + d / 10); f -= sp.bumpSrc.active ? sp.bumpSrc.eval1(lin, d) : lin; }
    if (smm < sp.droopLimit) { double d = sp.droopLimit - smm; f += sp.reboundRate * d; }
    return f;
}

void Model::AxleForces(int a, double sL, double sR, double vL, double vR, double* Q, double* o) const {
    const AxleSprings& sp = springs[a];
    int iL = 2 * a, iR = iL + 1;
    double sLmm = sL * 1000, sRmm = sR * 1000;
    Q[iL] = 0; Q[iR] = 0;
    if (!rockers[a].present) {
        Q[iL] = -Fz0Sprung(iL) - springCurves[a][2].force(sLmm) + sp.corner.force(-vL);
        Q[iR] = -Fz0Sprung(iR) - springCurves[a][2].force(sRmm) + sp.corner.force(-vR);
    } else {
        double len[2], dLds[2][2], thL, thR;
        ElementGeom(a, sLmm, sRmm, len, dLds, thL, thR);
        bool cornerLayout = rockers[a].corner;
        for (int e = 0; e < 2; e++) {
            const SpringCurve& curve = springCurves[a][cornerLayout ? 2 : e];
            const Damper& damper = cornerLayout ? sp.corner : (e == 0 ? sp.heave : sp.roll);
            double vel = dLds[e][0] * vL + dLds[e][1] * vR;
            double fs = curve.force(L0[a][e] - len[e]) + Preload[a][e];
            double fd = -damper.force(vel);
            if (dp.ElemFric[a] > 0) fd -= dp.ElemFric[a] * TanhE(vel / dp.FricV[a]);
            double F = fs + fd;
            Q[iL] += F * dLds[e][0]; Q[iR] += F * dLds[e][1];
            if (o) { int k2 = 2 * a + e; o[O::ElemLen + k2] = len[e]; o[O::ElemVel + k2] = vel; o[O::ElemForce + k2] = F; o[O::DamperForce + k2] = fd; }
        }
        if (o) { o[O::RockerTheta + iL] = thL; o[O::RockerTheta + iR] = thR; }
    }
    if (sp.arbWheelRate > 0) { double fa = 0.5 * sp.arbWheelRate * (sLmm - sRmm); Q[iL] -= fa; Q[iR] += fa; }
    Q[iL] += Stops(sp, sLmm); Q[iR] += Stops(sp, sRmm);
}

static inline double heading(double nx, double ny, bool left) { return left ? Atan2(-nx, ny) : Atan2(nx, -ny); }

// Limited-slip differential on a single-motor axle (after Open Car Dynamics, TUM FTM, drivetrain_rwd_lsd):
// M = tanh(w_diff) max(lock |T_in|, preload), w_diff = (w_left - w_right) / 2, from the faster to the slower wheel.
void Model::ApplyLsd(double* Tdrive, const double* x) const {
    if (!pt.singleDiff) return;
    bool visc = dp.Diff != 0; double cv = dp.Diff == 2 ? dp.SpoolCoupling : dp.ViscousCoupling;
    if (!visc && !pt.lsdOn) return;
    for (int a = 0; a < 2; a++) {
        int iL = 2 * a, iR = iL + 1; if (!Driven[iL] || !Driven[iR]) continue;
        double wd = 0.5 * (x[S::Om + iL] - x[S::Om + iR]), m;
        if (visc) m = cv * wd;
        else { double tin = Tdrive[iL] + Tdrive[iR], lk = tin > 0 ? pt.lsdLockDrive : pt.lsdLockCoast; m = TanhE(wd) * mx(lk * std::fabs(tin), pt.lsdPreload); }
        Tdrive[iL] -= m; Tdrive[iR] += m;
    }
}

void Model::TyreF(int i, bool left, double kappa, double alpha, double camber, double fz, double mu, double& fx, double& fy, double& mz) const {
    if (std::fabs(mu - 1) < 1e-12) { tyre[i].VehicleForces(left, kappa, alpha, camber, fz, fx, fy, mz); return; }
    double m = mx(0.05, mu);
    tyre[i].VehicleForces(left, kappa / m, Atan(Tan(alpha) / m), camber, fz, fx, fy, mz);
    fx *= m; fy *= m; mz *= m;
}

void Model::LinePressures(double pedalN, double& pf, double& pr) const {
    double push = mx(0, pedalN) * dp.PedalRatio, af = PI / 4 * Pow(dp.McFrontMm / 1000, 2), ar = PI / 4 * Pow(dp.McRearMm / 1000, 2);
    pf = af > 0 ? push * dp.BalanceBarFront / af : 0; pr = ar > 0 ? push * (1 - dp.BalanceBarFront) / ar : 0; double knee = dp.KneeBar * 1e5;
    if (knee > 0 && pr > knee) pr = knee + dp.Slope * (pr - knee);
}

// ------------------------------------------------------------------ main derivative
void Model::Derivative(const double* x, const ed_controls& c, double* dx, double* o, double roadZ0, double roadZ1, double roadZ2, double roadZ3, const Env* env) const {
    if (o) std::memset(o, 0, sizeof(double) * O::N);
    bool envOn = env && env->active;
    double u = x[S::U], v = x[S::V], r = x[S::R], psi = x[S::Psi];
    double Z = x[S::Z], Wz = x[S::W], phi = x[S::Phi], p = x[S::P], th = x[S::Theta], q = x[S::Q];
    double tw = dp.TwistOn ? x[S::Tw] : 0, twd = dp.TwistOn ? x[S::TwD] : 0, TwShare = dp.TwShare;
    double phiF = phi + (1 - TwShare) * tw, phiR = phi - TwShare * tw, pF = p + (1 - TwShare) * twd, pR = p - TwShare * twd;
    double sphF = Sin(phiF), cphF = Cos(phiF), sphR = Sin(phiR), cphR = Cos(phiR), sth = Sin(th), cth = Cos(th);
    double Qs[4], s[4], sd[4];
    for (int i = 0; i < 4; i++) {
        double sph = i < 2 ? sphF : sphR, cph = i < 2 ? cphF : cphR, pp = i < 2 ? pF : pR;
        double zb = Z - Xc[i] * sth + Yc[i] * sph, zbd = Wz - Xc[i] * cth * q + Yc[i] * cph * pp;
        s[i] = x[S::ZW + i] - zb; sd[i] = x[S::ZWd + i] - zbd;
    }
    AxleForces(0, s[0], s[1], sd[0], sd[1], Qs, o); AxleForces(1, s[2], s[3], sd[2], sd[3], Qs, o);
    bool byTorque = RackDof && c.SteerByTorque > 0.5;
    double swCmd = byTorque ? x[S::Sw] : c.Rack, swRate = byTorque ? x[S::SwD] : c.RackRate;
    double rackCmd = byTorque ? swCmd : clamp(swCmd, -RackCommandLimit(), RackCommandLimit());
    double rack = clamp(RackDof ? x[S::Rack] : c.Rack, -MaxRack, MaxRack), rackQ = 0;
    double sumFx = 0, sumFy = 0, Mzsum = 0, sumFbody = 0, MxF = 0, MxR = 0, My = 0;
    double gxv = 0, gyv = 0, gz = G;
    if (envOn) {
        double cg = Cos(env->grade), gxr = -G * Sin(env->grade), gyr = -G * cg * Sin(env->bank); gz = G * cg * Cos(env->bank);
        double dpsi = psi - env->heading, cdp = Cos(dpsi), sdp = Sin(dpsi);
        gxv = gxr * cdp + gyr * sdp; gyv = -gxr * sdp + gyr * cdp;
    }
    double wx = envOn && env->windSet ? env->windX : WindX, wy = envOn && env->windSet ? env->windY : WindY;
    double ua = u, va = v;
    if (wx != 0 || wy != 0) { double cps = Cos(psi), sps = Sin(psi); ua = u - (wx * cps + wy * sps); va = v - (-wx * sps + wy * cps); }
    double rho = Rho, q2 = 0.5 * rho * ua * ua;
    double frh = AeroRefFront + 1000 * (Z - XFront * sth), rrh = AeroRefRear + 1000 * (Z - XRear * sth);
    double yawAero = Atan2(va, mx(std::fabs(ua), 1)) * RAD;
    AeroCoeffs ac = AeroLive ? aero.at(frh, rrh, yawAero, ua) : AeroNominal;
    double drag = q2 * ac.CdA * sgn(ua), down = q2 * ac.ClA;
    double aeroRear = 1 - ac.FrontShare;
    double fSide = 0, mAeroYaw = 0, mAeroRoll = 0;
    if (dp.AeroSideOn) {
        fSide = q2 * dp.sideSrc.eval1(0, yawAero);
        mAeroYaw = q2 * dp.yawSrc.eval1(0, yawAero) + dp.XCop * fSide; mAeroRoll = q2 * dp.rollSrc.eval1(0, yawAero) - ZCop * fSide;
    }
    double throttle = clamp(c.Throttle, 0, 1), brake = clamp(c.Brake, 0, 1);
    double biasNow = BiasSourced ? BiasAt(u) : 0;
    double pFront = 0, pRear = 0;
    if (dp.BrakeHyd) LinePressures(brake * dp.PedalMax, pFront, pRear);
    double Tdrive[4]; double pmech = 0;
    for (int i = 0; i < 4; i++) { Tdrive[i] = throttle * MaxWheelTorque(i, x[S::Om + i]); pmech += Tdrive[i] * mx(0, x[S::Om + i]); }
    double plim = pt.powerLimitKw * 1000 * pt.efficiency * (CondOn ? PowerFactor(u * 3.6) : 1);
    if (pmech > plim && pmech > 0) { double f = plim / pmech; for (int i = 0; i < 4; i++) Tdrive[i] *= f; pmech = plim; }
    ApplyLsd(Tdrive, x);
    double tvDelta = 0, rRef = 0, tvE = 0; bool tvSat = false;
    if (dp.TvOn) {
        double L = XFront - XRear, uu = mx(std::fabs(u), 1), kus = dp.TvUs * DEG / G;
        double steer = dp.steerFor.empty() ? 0 : dp.steerFor.linExtrap(rack);
        rRef = u * steer / (L + kus * u * u); double lim = dp.TvMu * G / uu; rRef = clamp(rRef, -lim, lim);
        tvE = rRef - r; double raw = dp.TvKp * tvE + dp.TvKi * x[S::TvI];
        tvDelta = clamp(raw, -dp.TvMaxDelta, dp.TvMaxDelta); tvSat = std::fabs(raw) > dp.TvMaxDelta && sgn(raw) == sgn(tvE);
        if (std::fabs(u) < 3) { tvDelta = 0; tvSat = true; }
        bool fr = Driven[0] && Driven[1], rr = Driven[2] && Driven[3];
        for (int a = 0; a < 2; a++) {
            if (a == 0 ? !fr : !rr) continue; double sh = fr && rr ? (a == 0 ? dp.TvFrontShare : 1 - dp.TvFrontShare) : 1;
            int iL = 2 * a, iR = iL + 1; double tl = Tdrive[iL] - 0.5 * tvDelta * sh, tr = Tdrive[iR] + 0.5 * tvDelta * sh;
            double ml = MaxWheelTorque(iL, x[S::Om + iL]), mr = MaxWheelTorque(iR, x[S::Om + iR]);
            Tdrive[iL] = clamp(tl, -ml, ml); Tdrive[iR] = clamp(tr, -mr, mr);
        }
    }
    double Fz[4], J[4]; double pmAct = 0;
    for (int i = 0; i < 4; i++) {
        const CornerTable& ct = corner[i]; CornerTable::W w = ct.weights(s[i] * 1000, ct.steered ? rack : 0); int ax = i / 2;
        double nx = CornerTable::E(ct.Nx, w), ny = CornerTable::E(ct.Ny, w), nz = CornerTable::E(ct.Nz, w);
        double cpx = (CornerTable::E(ct.CpX, w) - CgX) / 1000, cpy = (CornerTable::E(ct.CpY, w) - CgY) / 1000;
        double dxds = CornerTable::E(ct.dCpX, w), dyds = CornerTable::E(ct.dCpY, w), dwxds = CornerTable::E(ct.dWcX, w);
        bool left = ct.left;
        double delta = heading(nx, ny, left);
        double sph = i < 2 ? sphF : sphR, cph = i < 2 ? cphF : cphR, pp = i < 2 ? pF : pR;
        double nz1 = ny * sph + nz * cph; double nz2 = -nx * sth + nz1 * cth;
        double camber = -Asin(clamp(nz2, -1, 1));
        double rz = -Hs - Z;
        double vcx = u + q * rz - r * cpy + dxds * sd[i], vcy = v + r * cpx - pp * rz + dyds * sd[i];
        double rn = std::sqrt(nx * nx + ny * ny);
        double cd = left ? ny / rn : -ny / rn, sdl = left ? -nx / rn : nx / rn;
        double vxw = vcx * cd + vcy * sdl, vyw = -vcx * sdl + vcy * cd;
        double alphaSS = Atan2(-vyw, mx(std::fabs(vxw), VMinLat));
        double alpha = RelaxLen > 0 ? x[S::Alpha + i] : alphaSS;
        double roadZ = i == 0 ? roadZ0 : i == 1 ? roadZ1 : i == 2 ? roadZ2 : roadZ3;
        double fz = Kt[i] * (Delta0[i] - (x[S::ZW + i] - roadZ)) - Ct[i] * x[S::ZWd + i];
        if (fz < 0) fz = 0; Fz[i] = fz;
        double Re = Rw[i] - (fz - Fz0[i]) / Kt[i];
        double om = x[S::Om + i];
        double kappa = (om * Re - vxw) / mx(std::fabs(vxw), VMinSlip);
        kappa = clamp(kappa, -1, 1);
        double mu = envOn ? env->mu[i] : 1;
        double td = Tdrive[i];
        double ell = 1;
        if (TcEllipse) { double ra = std::fabs(Tan(alpha)) / TanAlphaRef[i]; ell = mx(0.3, ra >= 1 ? 0 : EllN == 2 ? std::sqrt(1 - ra * ra) : Pow(1 - Pow(ra, EllN), 1 / EllN)); }
        double kTc = KappaTc * ell, kAbs = KappaAbs * ell;
        if (TcOn && td > 0 && kappa > kTc) td *= mx(0, 1 - (kappa - kTc) / 0.04);
        double tb = dp.BrakeHyd ? (i < 2 ? pFront * dp.BrakeKF : pRear * dp.BrakeKR) : brake * (BiasSourced ? (i < 2 ? biasNow : 1 - biasNow) * TbTotal / 2 : TbMax[i]);
        if (dp.BrakeThermal) tb *= mx(0, dp.padMu.eval1(1, x[S::Tb + i]));
        if (AbsOn && tb > 0 && kappa < -kAbs) tb *= mx(0, 1 - (-kappa - kAbs) / 0.04);
        pmAct += td * mx(0, om);
        double fx, fy, mz; TyreF(i, left, kappa, alpha, camber, fz, mu, fx, fy, mz);
        double dSteer = 0, dCamber = 0;
        if (dp.CompOn) {
            double sideK = left ? 1 : -1;
            dSteer = dp.SteerPerFy[ax] * fy - sideK * dp.ToePerFx[ax] * fx + dp.SteerPerMz[ax] * mz; dCamber = -sideK * dp.CamberPerFy[ax] * fy;
            double cS = Cos(dSteer), sS = Sin(dSteer); double cd2 = cd * cS - sdl * sS, sd2 = sdl * cS + cd * sS; cd = cd2; sdl = sd2; delta += dSteer;
            vxw = vcx * cd + vcy * sdl; vyw = -vcx * sdl + vcy * cd;
            alphaSS = Atan2(-vyw, mx(std::fabs(vxw), VMinLat)); if (RelaxLen <= 0) alpha = alphaSS;
            kappa = clamp((om * Re - vxw) / mx(std::fabs(vxw), VMinSlip), -1, 1); camber += dCamber;
            TyreF(i, left, kappa, alpha, camber, fz, mu, fx, fy, mz);
        }
        double fxb = fx * cd - fy * sdl, fyb = fx * sdl + fy * cd;
        Fz[i] = fz;
        if (ct.steered) {
            double dX = ct.dRack(ct.CpX, w), dY = ct.dRack(ct.CpY, w), dZ = ct.dRack(ct.CpZ, w), dnx = ct.dRack(ct.Nx, w), dny = ct.dRack(ct.Ny, w);
            double d0 = heading(nx, ny, left), dDelta = (heading(nx + 0.1 * dnx, ny + 0.1 * dny, left) - d0) / 0.1;
            rackQ += fxb * dX + fyb * dY + fz * dZ + mz * dDelta * 1000;
        }
        double dxEff = (!HubDrive && Driven[i] && td > tb) ? dwxds : dxds;
        J[i] = -(fxb * dxEff + fyb * dyds);
        dx[S::ZW + i] = x[S::ZWd + i];
        dx[S::ZWd + i] = (fz - Mw[i] * gz + Qs[i] - J[i]) / Mw[i];
        double rr = RollingResistance * fz * Re * sgn(om);
        double tbs = om > 0.5 ? tb : om < -0.5 ? -tb : tb * om / 0.5;
        double mdrag = MotorDragHub(i, om);
        dx[S::Om + i] = (td - tbs - fx * Re - rr - mdrag) / Iw[i];
        double rl = dp.RelaxSourced ? mx(0.01, dp.relaxSrc.eval1(RelaxLen, fz)) : RelaxLen;
        dx[S::Alpha + i] = RelaxLen > 0 ? (std::fabs(vxw) + 0.5) / rl * (alphaSS - x[S::Alpha + i]) : 0;
        double pBrake = tbs * om; if (pBrake < 0) pBrake = -pBrake;
        dx[S::Tb + i] = dp.BrakeThermal ? (pBrake - (dp.DiscCool[i] + dp.CoolPerSpeed * std::fabs(u)) * (x[S::Tb + i] - dp.AmbientC)) / (dp.DiscM[i] * dp.DiscCp) : 0;
        double Fb = -Qs[i] + J[i];
        sumFx += fxb; sumFy += fyb; Mzsum += cpx * fyb - cpy * fxb + mz; sumFbody += Fb;
        double mxi = cpy * Fb - rz * fyb; if (i < 2) MxF += mxi; else MxR += mxi;
        My += rz * fxb - cpx * Fb;
        if (o) {
            o[O::Fz + i] = fz; o[O::Fx + i] = fx; o[O::Fy + i] = fy; o[O::Mz + i] = mz; o[O::Alpha + i] = alpha; o[O::Kappa + i] = kappa; o[O::Camber + i] = camber; o[O::Steer + i] = delta;
            o[O::Travel + i] = s[i]; o[O::TravelRate + i] = sd[i]; o[O::Jack + i] = J[i]; o[O::SuspForce + i] = -Qs[i]; o[O::DriveT + i] = td; o[O::BrakeT + i] = tbs; o[O::FxBody + i] = fxb; o[O::FyBody + i] = fyb;
            o[O::CompSteer + i] = dSteer; o[O::CompCamber + i] = dCamber; o[O::RoadMu + i] = mu; o[O::BrakePower + i] = pBrake;
        }
    }
    double ax_ = (sumFx - drag - 0) / M, ay = (sumFy + fSide) / M;
    dx[S::U] = ax_ + v * r + gxv; dx[S::V] = ay - u * r + gyv; dx[S::R] = (Mzsum + mAeroYaw) / Izz;
    double cpsi = Cos(psi), spsi = Sin(psi);
    dx[S::X] = u * cpsi - v * spsi; dx[S::Y] = u * spsi + v * cpsi; dx[S::Psi] = r;
    for (int i = 0; i < 4; i++) {
        double rzw = (WcZ0[i] - CgZ) / 1000, mi = rzw * Mw[i] * ay;
        if (i < 2) MxF += mi; else MxR += mi;
        My += rzw * (-Mw[i] * ax_);
    }
    MxF += mAeroRoll * ac.FrontShare; MxR += mAeroRoll * (1 - ac.FrontShare);
    double downF = down * (1 - aeroRear), downR = down * aeroRear;
    My += ZCop * (-drag) + XFront * downF + XRear * downR;
    dx[S::Z] = Wz; dx[S::W] = (sumFbody - Ms * gz - down) / Ms;
    dx[S::Phi] = p; dx[S::P] = (MxF + MxR) / Ixx;
    if (dp.TwistOn) {
        double mt = dp.TwK * tw + dp.TwC * twd; dx[S::Tw] = twd;
        dx[S::TwD] = (MxF - mt) / (TwShare * Ixx) - (MxR + mt) / ((1 - TwShare) * Ixx);
    } else { dx[S::Tw] = 0; dx[S::TwD] = 0; }
    dx[S::Theta] = q; dx[S::Q] = My / Iyy;
    double fCol = 0, fAssist = 0;
    if (RackDof) {
        double xr = x[S::Rack], vr = x[S::RackV];
        fCol = (RackK * (rackCmd - xr) + RackC * (swRate - vr)) * 1e-3;
        if (dp.AssistOn) fAssist = dp.assistSrc.eval1(dp.AssistGain, std::fabs(u) * 3.6) * fCol;
        double over = std::fabs(xr) - MaxRack, fStop = over > 0 ? -sgn(xr) * RackStopK * over * 1e-3 - RackStopC * vr * 1e-3 : 0;
        dx[S::Rack] = vr; dx[S::RackV] = (fCol + fAssist + rackQ + fStop - RackFric * vr * 1e-3) / RackMass * 1000;
    } else { dx[S::Rack] = 0; dx[S::RackV] = 0; fCol = -rackQ; }
    if (byTorque) { dx[S::Sw] = x[S::SwD]; dx[S::SwD] = (c.SteerTorque / RackRp - fCol) / (dp.SwInertia / (RackRp * RackRp)) * 1000; }
    else { dx[S::Sw] = 0; dx[S::SwD] = 0; }
    dx[S::TvI] = dp.TvOn && !tvSat ? tvE : 0;
    double pm = pmAct;
    double pe = ElectricalPower(pm, x);
    dx[S::Energy] = pe;
    if (o) {
        o[O::Rack] = rack; o[O::RackForce] = rackQ; o[O::SteeringTorque] = fCol * RackRp;
        o[O::Ax] = ax_; o[O::Ay] = ay; o[O::YawMoment] = Mzsum + mAeroYaw; o[O::FxTotal] = sumFx; o[O::FyTotal] = sumFy; o[O::Beta] = Atan2(v, mx(std::fabs(u), 0.1));
        o[O::Drag] = drag; o[O::Down] = down; o[O::FrontRH] = frh; o[O::RearRH] = rrh; o[O::ClA] = ac.ClA; o[O::CdA] = ac.CdA; o[O::AeroFront] = ac.FrontShare; o[O::PowerMech] = pm; o[O::PowerElec] = pe;
        double ltf = 0.5 * (Fz[1] - Fz[0]), ltr = 0.5 * (Fz[3] - Fz[2]);
        o[O::LltdFront] = std::fabs(ltf + ltr) > 0.05 * M * G ? ltf / (ltf + ltr) : NaN();
        o[O::Grade] = envOn ? env->grade : 0; o[O::Bank] = envOn ? env->bank : 0; o[O::TvDelta] = tvDelta; o[O::YawRateRef] = rRef; o[O::AssistTorque] = fAssist * RackRp;
        o[O::PressureF] = dp.BrakeHyd ? pFront / 1e5 : brake * dp.MaxLineBar; o[O::PressureR] = dp.BrakeHyd ? pRear / 1e5 : brake * dp.MaxLineBar;
        o[O::SideForce] = fSide; o[O::AeroYawMoment] = mAeroYaw; o[O::AeroRollMoment] = mAeroRoll;
    }
}

// ------------------------------------------------------------------ Simulator
void road4(const Model& m, const Road* road, double dist, double r[4]) {
    if (!road) { r[0] = r[1] = r[2] = r[3] = 0; return; }
    double wb = m.XFront - m.XRear;
    r[0] = road->height(true, dist + wb); r[1] = road->height(false, dist + wb); r[2] = road->height(true, dist); r[3] = road->height(false, dist);
}

void rk4Step(const Model& m, const Road* road, double Dt, double* x, const ed_controls& c, double& Distance) {
    stepM(m, road, nullptr, 0, nullptr, Dt, x, c, Distance);
}

void stepM(const Model& m, const Road* road, const Env* env, int method, double* hist, double Dt, double* x, const ed_controls& c, double& Distance) {
    double k1[S::N], k2[S::N], k3[S::N], k4[S::N], tmp[S::N], r[4];
    double u0 = x[S::U];
    road4(m, road, Distance, r);
    m.Derivative(x, c, k1, nullptr, r[0], r[1], r[2], r[3], env);
    switch (method) {
        case 1: { // Heun (RK2)
            for (int i = 0; i < S::N; i++) tmp[i] = x[i] + Dt * k1[i];
            road4(m, road, Distance + Dt * x[S::U], r); m.Derivative(tmp, c, k2, nullptr, r[0], r[1], r[2], r[3], env);
            for (int i = 0; i < S::N; i++) x[i] += 0.5 * Dt * (k1[i] + k2[i]);
            break;
        }
        case 2: for (int i = 0; i < S::N; i++) x[i] += Dt * k1[i]; break; // Euler
        case 3: case 4: { // Adams-Bashforth 2 (and Moulton corrector)
            bool have = hist && hist[0] != 0;
            for (int i = 0; i < S::N; i++) tmp[i] = x[i] + Dt * (have ? 1.5 * k1[i] - 0.5 * hist[1 + i] : k1[i]);
            if (method == 4) {
                road4(m, road, Distance + Dt * x[S::U], r); m.Derivative(tmp, c, k2, nullptr, r[0], r[1], r[2], r[3], env);
                for (int i = 0; i < S::N; i++) tmp[i] = x[i] + 0.5 * Dt * (k1[i] + k2[i]);
            }
            for (int i = 0; i < S::N; i++) x[i] = tmp[i];
            if (hist) { hist[0] = 1; for (int i = 0; i < S::N; i++) hist[1 + i] = k1[i]; }
            break;
        }
        default: {
            for (int i = 0; i < S::N; i++) tmp[i] = x[i] + 0.5 * Dt * k1[i];
            road4(m, road, Distance + 0.5 * Dt * x[S::U], r); m.Derivative(tmp, c, k2, nullptr, r[0], r[1], r[2], r[3], env);
            for (int i = 0; i < S::N; i++) tmp[i] = x[i] + 0.5 * Dt * k2[i];
            m.Derivative(tmp, c, k3, nullptr, r[0], r[1], r[2], r[3], env);
            for (int i = 0; i < S::N; i++) tmp[i] = x[i] + Dt * k3[i];
            road4(m, road, Distance + Dt * x[S::U], r); m.Derivative(tmp, c, k4, nullptr, r[0], r[1], r[2], r[3], env);
            for (int i = 0; i < S::N; i++) x[i] += Dt / 6.0 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
        }
    }
    Distance += 0.5 * (u0 + x[S::U]) * Dt;
}

void outputs(const Model& m, const Road* road, double distance, const double* x, const ed_controls& c, double* out, const Env* env) {
    double d[S::N], r[4]; road4(m, road, distance, r);
    m.Derivative(x, c, d, out, r[0], r[1], r[2], r[3], env);
}

} // namespace ed
