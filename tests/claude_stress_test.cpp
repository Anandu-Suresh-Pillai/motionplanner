// planner_blackbox_test.cpp  (consolidated: all patches applied)
// Black-box stress test for MotionPlanner. No planner internals are touched:
// only generate_path(), planned_path, execute_plannned_path() and RTDEReceiveInterface.
#include <robotdriver.hpp>
#include <config_reader.hpp>
#include <motion_planner.hpp>

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <string>
#include <thread>
#include <vector>

// ------------------------------------------------------------------ constants (match config.json)
static const double SERVO_DT   = 0.002;  // servo_execution_interval (ms) -> path sample period
static const double JOINT_LIM  = 6.28;
static const double VEL_LIM    = 1.0;
static const double ACC_LIM    = 1.0;
static const double MAX_JUMP   = 0.05;   // rad between two consecutive samples
static const double SETTLE_SEC = 0.5;
static const double HOME_TOL_MM = 1.0;
static const double NaN = std::numeric_limits<double>::quiet_NaN();
static const double INF = std::numeric_limits<double>::infinity();

struct Tol {
    double exec_pos_mm = 1.0, exec_rot_deg = 0.1;   // target-reached error (robot)
    double plan_pos_mm = 0.5, plan_rot_deg = 0.05;  // FK(last waypoint) vs target (no robot motion)
    double xtrack_rad  = 0.1;                       // max deviation from planned path while moving
};

using Vec   = std::vector<double>;
using Mat3  = std::array<std::array<double, 3>, 3>;
using Mat4  = std::array<std::array<double, 4>, 4>;
using Clock = std::chrono::steady_clock;

// ------------------------------------------------------------------ output + silencing
static FILE* OUT = nullptr;
static bool  g_quiet = true;

static void say(const char* fmt, ...) {
    va_list ap; va_start(ap, fmt); vfprintf(OUT, fmt, ap); va_end(ap); fflush(OUT);
}

struct Quiet {
    int s1 = -1, s2 = -1;
    Quiet() {
        if (!g_quiet) return;
        std::cout.flush(); std::cerr.flush(); fflush(stdout); fflush(stderr);
        s1 = dup(1); s2 = dup(2);
        int nul = open("/dev/null", O_WRONLY);
        dup2(nul, 1); dup2(nul, 2); close(nul);
    }
    ~Quiet() {
        if (s1 < 0) return;
        std::cout.flush(); std::cerr.flush(); fflush(stdout); fflush(stderr);
        dup2(s1, 1); dup2(s2, 2); close(s1); close(s2);
    }
};

// ------------------------------------------------------------------ rotation / transform math
static Mat3 rotvec2mat(const Vec& v) {  // uses v[3..5]
    double th = std::sqrt(v[3]*v[3] + v[4]*v[4] + v[5]*v[5]);
    Mat3 R{{{1,0,0},{0,1,0},{0,0,1}}};
    if (th < 1e-12) return R;
    double x = v[3]/th, y = v[4]/th, z = v[5]/th, c = std::cos(th), s = std::sin(th), t = 1 - c;
    R = {{{t*x*x + c,   t*x*y - s*z, t*x*z + s*y},
          {t*x*y + s*z, t*y*y + c,   t*y*z - s*x},
          {t*x*z - s*y, t*y*z + s*x, t*z*z + c}}};
    return R;
}
static Mat3 mul3(const Mat3& A, const Mat3& B) {
    Mat3 C{}; for (int i=0;i<3;i++) for (int j=0;j<3;j++) for (int k=0;k<3;k++) C[i][j]+=A[i][k]*B[k][j]; return C;
}
static Mat3 tr3(const Mat3& A) { Mat3 T{}; for (int i=0;i<3;i++) for (int j=0;j<3;j++) T[i][j]=A[j][i]; return T; }
static double rotAngle(const Mat3& R) {
    double c = (R[0][0]+R[1][1]+R[2][2]-1.0)/2.0; return std::acos(std::max(-1.0, std::min(1.0, c)));
}
static Vec mat2rotvec(const Mat3& R) {
    double th = rotAngle(R);
    if (th < 1e-9) return {0,0,0};
    double x, y, z;
    if (M_PI - th < 1e-6) {
        x = std::sqrt(std::max(0.0,(R[0][0]+1)/2)); y = std::sqrt(std::max(0.0,(R[1][1]+1)/2)); z = std::sqrt(std::max(0.0,(R[2][2]+1)/2));
        if (R[0][1]+R[1][0] < 0) y = -y;
        if (R[0][2]+R[2][0] < 0) z = -z;
    } else {
        double s = 2*std::sin(th);
        x = (R[2][1]-R[1][2])/s; y = (R[0][2]-R[2][0])/s; z = (R[1][0]-R[0][1])/s;
    }
    return {x*th, y*th, z*th};
}
static Mat4 eye4() { Mat4 T{}; for (int i=0;i<4;i++) T[i][i]=1; return T; }
static Mat4 mul4(const Mat4& A, const Mat4& B) {
    Mat4 C{}; for (int i=0;i<4;i++) for (int j=0;j<4;j++) for (int k=0;k<4;k++) C[i][j]+=A[i][k]*B[k][j]; return C;
}
static Mat4 inv4(const Mat4& T) {
    Mat4 R = eye4();
    for (int i=0;i<3;i++) for (int j=0;j<3;j++) R[i][j]=T[j][i];
    for (int i=0;i<3;i++) R[i][3] = -(R[i][0]*T[0][3]+R[i][1]*T[1][3]+R[i][2]*T[2][3]);
    return R;
}
static Mat4 poseToMat(const Vec& p) {
    Mat3 R = rotvec2mat(p); Mat4 T = eye4();
    for (int i=0;i<3;i++) for (int j=0;j<3;j++) T[i][j]=R[i][j];
    T[0][3]=p[0]; T[1][3]=p[1]; T[2][3]=p[2]; return T;
}
static Vec matToPose(const Mat4& T) {
    Mat3 R; for (int i=0;i<3;i++) for (int j=0;j<3;j++) R[i][j]=T[i][j];
    Vec rv = mat2rotvec(R); return {T[0][3],T[1][3],T[2][3],rv[0],rv[1],rv[2]};
}
static double posErrMM(const Vec& a, const Vec& b) {
    double s=0; for (int i=0;i<3;i++) s+=(a[i]-b[i])*(a[i]-b[i]); return std::sqrt(s)*1000.0;
}
static double orientErrDeg(const Vec& a, const Vec& b) {
    return rotAngle(mul3(tr3(rotvec2mat(a)), rotvec2mat(b))) * 180.0 / M_PI;
}

// Independent UR5e forward kinematics (nominal DH = your config.json).
static Mat4 dh(double th, double d, double a, double al) {
    double ct=std::cos(th), st=std::sin(th), ca=std::cos(al), sa=std::sin(al);
    Mat4 T = eye4();
    T[0] = {ct, -st*ca,  st*sa, a*ct};
    T[1] = {st,  ct*ca, -ct*sa, a*st};
    T[2] = {0,   sa,     ca,    d};
    return T;
}
static Mat4 fk(const Vec& q) {
    static const double d[6]  = {0.1625, 0, 0, 0.1333, 0.0997, 0.0996};
    static const double a[6]  = {0, -0.425, -0.3922, 0, 0, 0};
    static const double al[6] = {M_PI/2, 0, 0, M_PI/2, -M_PI/2, 0};
    Mat4 T = eye4();
    for (int i=0;i<6;i++) T = mul4(T, dh(q[i], d[i], a[i], al[i]));
    return T;
}
// Which side of the shoulder->wrist line the elbow sits on (+1/-1), from FK frame origins.
static int elbowSig(const Vec& q) {
    static const double d[3]={0.1625,0,0}, a[3]={0,-0.425,-0.3922}, al[3]={M_PI/2,0,0};
    Mat4 T1 = dh(q[0],d[0],a[0],al[0]);
    Mat4 T2 = mul4(T1, dh(q[1],d[1],a[1],al[1]));
    Mat4 T3 = mul4(T2, dh(q[2],d[2],a[2],al[2]));
    double u[3], v[3], z[3];
    for (int i=0;i<3;i++) { u[i]=T2[i][3]-T1[i][3]; v[i]=T3[i][3]-T1[i][3]; z[i]=T1[i][2]; }
    double dot = (u[1]*v[2]-u[2]*v[1])*z[0] + (u[2]*v[0]-u[0]*v[2])*z[1] + (u[0]*v[1]-u[1]*v[0])*z[2];
    return dot >= 0 ? 1 : -1;
}

static Vec makeTarget(const Vec& base, double dx, double dy, double dz,
                      double ax, double ay, double az, double deg, bool tool) {
    Vec t = base; t[0]+=dx; t[1]+=dy; t[2]+=dz;
    if (std::fabs(deg) > 1e-12) {
        double n = std::sqrt(ax*ax+ay*ay+az*az), th = deg*M_PI/180.0;
        Mat3 dR = rotvec2mat({0,0,0, ax/n*th, ay/n*th, az/n*th});
        Mat3 R  = rotvec2mat(base);
        Vec rv = mat2rotvec(tool ? mul3(R, dR) : mul3(dR, R));
        t[3]=rv[0]; t[4]=rv[1]; t[5]=rv[2];
    }
    return t;
}

// ------------------------------------------------------------------ planner / robot wrappers
struct PlanOut { bool ok=false, threw=false; std::string what; double ms=0; std::vector<Vec> path; };

static PlanOut doPlan(MotionPlanner& p, const Vec& tgt, double dur) {
    PlanOut o; Vec t = tgt; auto t0 = Clock::now();
    {
        Quiet q;
        try { o.ok = p.generate_path(t, dur); }
        catch (const std::exception& e) { o.threw = true; o.what = e.what(); }
        catch (...) { o.threw = true; o.what = "unknown exception"; }
    }
    o.ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    if (o.ok) for (const auto& w : p.planned_path) o.path.emplace_back(w.begin(), w.end());
    return o;
}

struct ExecOut { bool ok=false, threw=false; double wall=0; std::vector<Vec> samples; };

// Executes the planned path while a side thread samples actual joint positions (read-only).
static ExecOut doExec(MotionPlanner& p, ur_rtde::RTDEReceiveInterface& rx) {
    ExecOut o; std::atomic<bool> run{true};
    std::thread th([&] {
        while (run.load()) {
            try { o.samples.push_back(rx.getActualQ()); } catch (...) {}
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
    });
    auto t0 = Clock::now();
    {
        Quiet q;
        try { o.ok = p.execute_plannned_path(); } catch (...) { o.threw = true; }
    }
    o.wall = std::chrono::duration<double>(Clock::now() - t0).count();
    run = false; th.join();
    return o;
}

static void settle() { std::this_thread::sleep_for(std::chrono::duration<double>(SETTLE_SEC)); }

// ------------------------------------------------------------------ path analysis
struct PathStats {
    size_t n=0; double dur=0, vmax=0, amax=0, jmax=0, jump=0, v_start=0, v_end=0, gap=0;
    bool finite=true, lim_ok=true, shape_ok=true; Vec travel;
};
static PathStats analyzePath(const std::vector<Vec>& p, const Vec& qc) {
    PathStats s; s.n = p.size(); s.dur = p.size()*SERVO_DT;
    for (const auto& w : p) if (w.size() != 6) { s.shape_ok = false; return s; }
    for (size_t i=0;i<p.size();i++) {
        for (double q : p[i]) { if (!std::isfinite(q)) s.finite=false; if (std::fabs(q)>JOINT_LIM) s.lim_ok=false; }
        for (int j=0;j<6;j++) {
            if (i>=1) { double d=p[i][j]-p[i-1][j]; s.jump=std::max(s.jump,std::fabs(d)); s.vmax=std::max(s.vmax,std::fabs(d)/SERVO_DT); }
            if (i>=2) s.amax=std::max(s.amax,std::fabs(p[i][j]-2*p[i-1][j]+p[i-2][j])/(SERVO_DT*SERVO_DT));
            if (i>=3) s.jmax=std::max(s.jmax,std::fabs(p[i][j]-3*p[i-1][j]+3*p[i-2][j]-p[i-3][j])/(SERVO_DT*SERVO_DT*SERVO_DT));
        }
    }
    if (p.size()>=2) for (int j=0;j<6;j++) {
        s.v_start=std::max(s.v_start,std::fabs(p[1][j]-p[0][j])/SERVO_DT);
        s.v_end  =std::max(s.v_end,  std::fabs(p[p.size()-1][j]-p[p.size()-2][j])/SERVO_DT);
    }
    for (int j=0;j<6;j++) { s.gap=std::max(s.gap,std::fabs(p[0][j]-qc[j])); s.travel.push_back(std::fabs(p.back()[j]-qc[j])); }
    return s;
}
static double l2(const Vec& a, const Vec& b) { double s=0; for (size_t i=0;i<a.size()&&i<b.size();i++) s+=(a[i]-b[i])*(a[i]-b[i]); return std::sqrt(s); }
static double pathDiff(const std::vector<Vec>& a, const std::vector<Vec>& b) {
    if (a.size()!=b.size()) return INF;
    double m=0; for (size_t i=0;i<a.size();i++) for (size_t j=0;j<a[i].size();j++) m=std::max(m,std::fabs(a[i][j]-b[i][j]));
    return m;
}
static void crossTrack(const std::vector<Vec>& path, const std::vector<Vec>& samples, double& mx, double& rms) {
    mx = 0; double s2 = 0; size_t n = 0;
    for (const auto& q : samples) {
        if (q.size()!=6) continue;
        double best = INF;
        for (const auto& w : path) { double d=0; for (int j=0;j<6;j++) d=std::max(d,std::fabs(w[j]-q[j])); best=std::min(best,d); }
        mx=std::max(mx,best); s2+=best*best; n++;
    }
    rms = n ? std::sqrt(s2/n) : 0;
}

// ------------------------------------------------------------------ results
enum class Expect  { MUST_PLAN, SHOULD_PLAN, MAY, MUST_REJECT };
enum class Verdict { PASS, WARN, FAIL };

struct Row {
    std::string cat, name, note; Expect ex = Expect::MAY; Verdict v = Verdict::PASS;
    bool plan_ok=false, threw=false, executed=false, exec_ok=false;
    size_t npts=0; double ms=0, req_dur=-1, plan_dur=-1, vmax=-1, amax=-1, jmax=-1, jump=-1;
    double plan_pos=-1, plan_rot=-1, gap=-1, pos=-1, rot=-1, xtrack=-1, xtrack_rms=-1, tratio=-1;
};
static const char* expStr(Expect e) { switch(e){case Expect::MUST_PLAN:return "MUST";case Expect::SHOULD_PLAN:return "SHOULD";case Expect::MAY:return "MAY";default:return "REJ";} }
static const char* verStr(Verdict v) { return v==Verdict::PASS?"PASS":v==Verdict::WARN?"WARN":"FAIL"; }
// f(): "-" for unknown (negative sentinel). num(): plain formatting, safe for negative values / labels.
static std::string f(double v, int p=2) { if (v<0) return "-"; char b[40]; snprintf(b,sizeof b,"%.*f",p,v); return b; }
static std::string num(double v, int p=2) { char b[40]; snprintf(b,sizeof b,"%.*f",p,v); return b; }
static std::string join(const std::vector<std::string>& v) { std::string s; for (auto& x : v) { if(!s.empty()) s+="; "; s+=x; } return s; }

static void printHeader() {
    say("\n%-7s %-30s %-6s %-5s %7s %6s %5s %6s %7s %8s | %8s %7s %7s %5s | %-4s %s\n",
        "CAT","NAME","EXP","PLAN","ms","dur","vmax","amax","jump","fkErrMM","posMM","rotDeg","xtrkRad","t/t0","RES","NOTE");
    say("%s\n", std::string(190,'-').c_str());
}
static void printRow(const Row& r) {
    say("%-7s %-30.30s %-6s %-5s %7s %6s %5s %6s %7s %8s | %8s %7s %7s %5s | %-4s %s\n",
        r.cat.c_str(), r.name.c_str(), expStr(r.ex), r.threw?"THROW":(r.plan_ok?"ok":"rej"),
        f(r.ms,2).c_str(), f(r.plan_dur,2).c_str(), f(r.vmax,2).c_str(), f(r.amax,2).c_str(),
        f(r.jump,4).c_str(), f(r.plan_pos,4).c_str(),
        f(r.pos,3).c_str(), f(r.rot,3).c_str(), f(r.xtrack,4).c_str(), f(r.tratio,2).c_str(),
        verStr(r.v), r.note.c_str());
}

// ------------------------------------------------------------------ harness
struct Harness {
    MotionPlanner& planner; ur_rtde::RTDEReceiveInterface& rx;
    bool execute, risky; Tol tol; Vec home; Mat4 Toff; double zmin; int homeSig = 1;
    std::mt19937 rng; std::vector<Row> rows; bool aborted=false; double oracle_max_mm=0;

    Harness(MotionPlanner& p, ur_rtde::RTDEReceiveInterface& r, bool ex, bool rk, double z, unsigned seed)
        : planner(p), rx(r), execute(ex), risky(rk), zmin(z), rng(seed) {}

    Vec targetFromQ(const Vec& q) { return matToPose(mul4(fk(q), Toff)); }

    void addSynthetic(const std::string& cat, const std::string& name, bool pass, const std::string& note, bool warnOnly=false) {
        Row r; r.cat=cat; r.name=name; r.note=note; r.v = pass?Verdict::PASS:(warnOnly?Verdict::WARN:Verdict::FAIL);
        r.plan_ok = true; rows.push_back(r); printRow(r);
    }

    Row runCase(const std::string& cat, const std::string& name, const Vec& target, double dur,
                Expect ex, bool mayExec, const Vec* qref = nullptr) {
        Row r; r.cat=cat; r.name=name; r.ex=ex; r.req_dur=dur;
        std::vector<std::string> fails, warns;
        Vec qc = rx.getActualQ();

        PlanOut po = doPlan(planner, target, dur);
        r.ms = po.ms; r.threw = po.threw;
        if (po.threw) warns.push_back("threw: " + po.what);
        if (po.ok && po.path.empty()) fails.push_back("returned true with EMPTY path");
        r.plan_ok = po.ok && !po.path.empty();

        if (ex==Expect::MUST_REJECT && r.plan_ok)  fails.push_back("accepted an infeasible/invalid request");
        if (ex==Expect::MUST_PLAN   && !r.plan_ok) fails.push_back("rejected a feasible target");
        if (ex==Expect::SHOULD_PLAN && !r.plan_ok) warns.push_back("rejected (expected feasible)");

        if (r.plan_ok) {
            PathStats s = analyzePath(po.path, qc);
            r.npts = s.n; r.plan_dur = s.dur;
            if (!s.shape_ok) fails.push_back("waypoint size != 6");
            else {
                r.vmax=s.vmax; r.amax=s.amax; r.jmax=s.jmax; r.jump=s.jump; r.gap=s.gap;
                if (!s.finite)  fails.push_back("NaN/inf in path");
                if (!s.lim_ok)  fails.push_back("joint limit exceeded");
                if (s.vmax > VEL_LIM*1.05) fails.push_back("vel>" + num(VEL_LIM,1));
                if (s.amax > ACC_LIM*1.05) fails.push_back("acc>" + num(ACC_LIM,1));
                if (s.jump > MAX_JUMP)     fails.push_back("step jump " + num(s.jump,3));
                if (s.gap  > 0.02)         fails.push_back("path starts " + num(s.gap,3) + " rad from current q");
                if (s.v_start > 0.1 || s.v_end > 0.1) warns.push_back("non-zero boundary velocity");
                if (s.travel[0] > M_PI+0.02) warns.push_back("q1 long way (" + num(s.travel[0],2) + " rad)");
                if (s.travel[5] > M_PI+0.02) warns.push_back("q6 long way (" + num(s.travel[5],2) + " rad)");
                if (qref) {
                    double sel = l2(po.path.back(), qc), ref = l2(*qref, qc);
                    if (sel > ref + 1e-3) warns.push_back("not closest soln (sel " + num(sel,2) + " > ref " + num(ref,2) + ")");
                }
                if (target.size()==6 && std::isfinite(target[0])) {
                    Vec fkT = targetFromQ(po.path.back());
                    r.plan_pos = posErrMM(target, fkT); r.plan_rot = orientErrDeg(target, fkT);
                    if (r.plan_pos > tol.plan_pos_mm || r.plan_rot > tol.plan_rot_deg)
                        fails.push_back("FK(path end) != target (" + num(r.plan_pos,3) + "mm," + num(r.plan_rot,3) + "deg)");
                }
            }
        }

        bool doExecNow = execute && mayExec && r.plan_ok && fails.empty() && ex != Expect::MUST_REJECT;
        if (execute && mayExec && r.plan_ok && !fails.empty()) warns.push_back("execution skipped (plan failed checks)");
        if (doExecNow) {
            ExecOut eo = doExec(planner, rx);
            r.executed = true; r.exec_ok = eo.ok && !eo.threw; settle();
            Vec tcp = rx.getActualTCPPose(), q = rx.getActualQ();
            r.pos = posErrMM(target, tcp); r.rot = orientErrDeg(target, tcp);
            oracle_max_mm = std::max(oracle_max_mm, posErrMM(targetFromQ(q), tcp));
            crossTrack(po.path, eo.samples, r.xtrack, r.xtrack_rms);
            r.tratio = eo.wall / (po.path.size()*SERVO_DT);
            if (!r.exec_ok) fails.push_back("execute returned false/threw");
            if (r.pos > tol.exec_pos_mm || r.rot > tol.exec_rot_deg) fails.push_back("target not reached");
            if (r.xtrack > tol.xtrack_rad) fails.push_back("tracking dev " + num(r.xtrack,3) + " rad");
            if (r.tratio > 1.5 || r.tratio < 0.8) warns.push_back("exec time off plan x" + num(r.tratio,2));
        }

        r.v = !fails.empty() ? Verdict::FAIL : (!warns.empty() ? Verdict::WARN : Verdict::PASS);
        std::vector<std::string> all = fails; all.insert(all.end(), warns.begin(), warns.end());
        r.note = join(all);
        rows.push_back(r); printRow(r);
        return r;
    }

    bool goHome() {
        if (!execute) return true;
        Vec tcp = rx.getActualTCPPose();
        if (posErrMM(tcp, home) < 0.2 && orientErrDeg(tcp, home) < 0.02) return true;
        PlanOut po = doPlan(planner, home, 8.0);
        if (!po.ok || po.path.empty()) { say("\n[!] cannot plan return to home - aborting\n"); aborted = true; return false; }
        ExecOut eo = doExec(planner, rx); settle();
        double e = posErrMM(home, rx.getActualTCPPose());
        if (!eo.ok || e > HOME_TOL_MM) { say("\n[!] home return failed (%.3f mm) - aborting\n", e); aborted = true; return false; }
        return true;
    }
    bool finish(const Row& r) { return r.executed ? goHome() : true; }

    // ---------------- sampling
    double U(double a, double b) { return std::uniform_real_distribution<double>(a,b)(rng); }
    bool usable(const Vec& q) {
        Mat4 T = mul4(fk(q), Toff);
        return T[2][3] > zmin && std::hypot(T[0][3], T[1][3]) > 0.2;
    }
    bool sampleNear(const Vec& qc, Vec& q, double w) {
        for (int t=0;t<300;t++) {
            q = qc; for (int j=0;j<6;j++) q[j] = std::max(-6.0, std::min(6.0, q[j] + U(-w,w)));
            if (std::fabs(q[2]) < 0.15) q[2] = (qc[2] >= 0 ? 0.15 : -0.15);
            if (elbowSig(q) == homeSig && usable(q)) return true;
        }
        return false;
    }
    bool sampleWide(Vec& q, bool sameClass) {
        for (int t=0;t<300;t++) {
            q = {U(-M_PI,M_PI), U(-2.8,-0.4), U(0.2,2.6)*(U(0,1)<0.5?-1:1), U(-M_PI,M_PI),
                 U(0.15,2.5)*(U(0,1)<0.5?-1:1), U(-M_PI,M_PI)};
            if ((elbowSig(q) == homeSig) == sameClass && usable(q)) return true;
        }
        return false;
    }
    static double estDur(double mm, double deg) { return std::min(12.0, std::max(3.0, 3 + mm/60.0 + deg/20.0)); }
    static double estDurQ(const Vec& a, const Vec& b) { double m=0; for (int j=0;j<6;j++) m=std::max(m,std::fabs(a[j]-b[j])); return std::min(12.0, std::max(3.0, m*4)); }

    // ---------------- sections
    bool sectionCart() {
        struct C { std::string n; double dx,dy,dz,ax,ay,az,ang; bool tool; Expect ex; };
        std::vector<C> cs;
        cs.push_back({"zero move",0,0,0,0,0,1,0,false,Expect::MUST_PLAN});
        cs.push_back({"+1mm X",0.001,0,0,0,0,1,0,false,Expect::MUST_PLAN});
        cs.push_back({"0.5deg tool Z",0,0,0,0,0,1,0.5,true,Expect::MUST_PLAN});
        for (double mm : {10.0, 100.0, 200.0}) {
            double m = mm/1000.0; Expect e = mm<=10 ? Expect::MUST_PLAN : Expect::SHOULD_PLAN;
            cs.push_back({"+X "+std::to_string((int)mm)+"mm", m,0,0, 0,0,1,0,false,e});
            cs.push_back({"-Y "+std::to_string((int)mm)+"mm", 0,-m,0, 0,0,1,0,false,e});
            cs.push_back({"+Z "+std::to_string((int)mm)+"mm", 0,0,m, 0,0,1,0,false,e});
        }
        for (double d : {5.0, 30.0, 90.0, 170.0}) {
            Expect e = d<=5 ? Expect::MUST_PLAN : Expect::SHOULD_PLAN;
            cs.push_back({"toolZ rot "+std::to_string((int)d), 0,0,0, 0,0,1, d,true,e});
            cs.push_back({"toolX rot "+std::to_string((int)d), 0,0,0, 1,0,0, d,true,e});
            cs.push_back({"baseY rot -"+std::to_string((int)d),0,0,0, 0,1,0,-d,false,e});
        }
        cs.push_back({"combo 100mm+45deg",0.10,0.10,0.05, 1,1,0,45,true,Expect::SHOULD_PLAN});
        cs.push_back({"combo 250mm+120deg",0.25,-0.20,0.10, 0,1,1,120,false,Expect::SHOULD_PLAN});
        for (auto& c : cs) {
            Vec t = makeTarget(home,c.dx,c.dy,c.dz,c.ax,c.ay,c.az,c.ang,c.tool);
            double mm = std::sqrt(c.dx*c.dx+c.dy*c.dy+c.dz*c.dz)*1000.0;
            Row r = runCase("cart", c.n, t, estDur(mm, std::fabs(c.ang)), c.ex, true);
            if (!finish(r)) return false;
        }
        return true;
    }

    // Reachable-by-construction targets: sample joints -> FK -> target. Near moves are chained
    // (no return home) so later cases start from arbitrary poses.
    bool sectionJoint(int nNear, int nWide) {
        for (int i=0;i<nNear;i++) {
            Vec qc = rx.getActualQ(), q;
            if (!sampleNear(qc, q, 0.5)) { say("near #%d: no usable sample\n", i); continue; }
            runCase("near", "near #"+std::to_string(i), targetFromQ(q), estDurQ(qc,q), Expect::SHOULD_PLAN, true, &q);
            if (aborted) return false;
        }
        for (int i=0;i<nWide;i++) {
            Vec qc = rx.getActualQ(), q;
            bool same = (i % 2 == 0);
            if (!sampleWide(q, same)) { say("wide #%d: no usable sample\n", i); continue; }
            runCase("wide", std::string(same?"wide-same #":"wide-other #")+std::to_string(i), targetFromQ(q),
                    estDurQ(qc,q), same ? Expect::SHOULD_PLAN : Expect::MAY, risky, same ? &q : nullptr);
            if (aborted) return false;
        }
        return goHome();
    }

    bool sectionSingular() {
        Vec base = rx.getActualQ();
        auto one = [&](const std::string& n, Vec q, Expect ex = Expect::SHOULD_PLAN) -> bool {
            if (!usable(q)) { say("%-7s %-30.30s SKIP (below z floor / too close to base)\n", "sing", n.c_str()); return true; }
            Row r = runCase("sing", n, targetFromQ(q), estDurQ(base,q), ex, risky);
            return finish(r);
        };
        for (double v : {0.2, 0.05, 0.01, 0.001}) for (int s : {1,-1}) {
            Vec q = base; q[4] = s*v; if (!one("wrist q5="+num(s*v,3), q)) return false;
        }
        { Vec q = base; q[4] = 0.0; if (!one("wrist q5=0", q)) return false; }
        double sgn = base[2] >= 0 ? 1 : -1;
        for (double v : {0.3, 0.1, 0.02, 0.002}) {
            Vec q = base; q[1] = -0.8; q[2] = sgn*v;
            if (!one("elbow q3="+num(sgn*v,3), q, Expect::MAY)) return false;
        }
        return true;
    }

    bool sectionWrap() {
        Vec base = rx.getActualQ();
        for (int j : {0, 5}) for (double d : {2.9, -2.9, 3.3, -3.3}) {
            Vec q = base; q[j] += d;
            if (std::fabs(q[j]) > JOINT_LIM) continue;
            if (!usable(q)) continue;
            Row r = runCase("wrap", "q"+std::to_string(j+1)+" "+(d>0?"+":"")+num(d,1), targetFromQ(q), estDurQ(base,q), Expect::SHOULD_PLAN, risky);
            if (!finish(r)) return false;
        }
        return true;
    }

    bool sectionDuration() {
        Vec t = makeTarget(home, 0.12, 0.0, 0.05, 0,0,1, 30, true);
        std::vector<std::pair<double,double>> res;
        for (double d : {8.0, 4.0, 2.0, 1.0, 0.5, 0.25, 0.1}) {
            Row r = runCase("dur", "req " + num(d,2) + "s", t, d, Expect::MAY, risky);
            if (r.plan_ok) res.push_back({d, r.plan_dur});
            if (!finish(r)) return false;
        }
        if (res.size() >= 2) {
            double mn = INF, mx = 0; for (auto& p : res) { mn=std::min(mn,p.second); mx=std::max(mx,p.second); }
            std::string s = "requested->planned: ";
            for (auto& p : res) s += num(p.first,2) + "->" + num(p.second,2) + "s  ";
            say("\n[duration] %s\n", s.c_str());
            if (mx - mn < 0.02*mx) say("[duration] planned duration is ~constant: the duration argument looks IGNORED or fully clamped\n");
            else say("[duration] planned duration varies with the request (honored and/or clamped)\n");
        }
        return true;
    }

    void sectionReach() {
        double ux = home[0], uy = home[1], n = std::hypot(ux, uy); if (n < 1e-3) { ux=1; uy=0; n=1; }
        ux/=n; uy/=n;
        std::vector<std::pair<double,bool>> acc;
        for (double R : {0.45, 0.6, 0.7, 0.8, 0.85, 0.9, 1.0, 1.2, 1.5}) {
            Vec t = home; t[0]=ux*R; t[1]=uy*R;
            Row r = runCase("reach", "radius "+num(R,2)+"m", t, 8.0, R>=1.2?Expect::MUST_REJECT:Expect::MAY, risky);
            acc.push_back({R, r.plan_ok});
            if (r.executed && !goHome()) return;
        }
        double maxAcc = -1, minRej = -1; bool mono = true, seenRej = false;
        for (auto& a : acc) {
            if (a.second) { maxAcc = a.first; if (seenRej) mono = false; }
            else { if (!seenRej) minRej = a.first; seenRej = true; }
        }
        say("\n[reach] accepted up to %.2f m, first rejection at %s m%s\n", maxAcc, minRej<0?"none":num(minRej,2).c_str(),
            mono ? "" : "  (NON-MONOTONIC acceptance!)");
        if (!mono) addSynthetic("reach","monotonic acceptance",false,"planner accepts a farther target after rejecting a nearer one",true);
    }

    // After a rejected plan, planned_path must not still hold an older path.
    void sectionStale() {
        Vec good = makeTarget(home, 0.05, 0, 0.03, 0,0,1, 10, true), far = home; far[0] = 2.0;
        doPlan(planner, good, 4.0);
        PlanOut bad = doPlan(planner, far, 4.0);
        bool cleared = planner.planned_path.empty();
        addSynthetic("safety", "planned_path cleared on reject", !bad.ok && cleared,
                     !bad.ok ? (cleared ? "" : "stale path still present: execute_plannned_path() would replay it")
                             : "planner accepted a 2 m target");
    }

    void sectionDeterminism() {
        Vec A = makeTarget(home, 0.08, 0.04, 0.04, 0,0,1, 30, true);
        Vec B = makeTarget(home, -0.06, 0.05, 0.02, 1,0,0, -20, true);
        std::vector<PlanOut> reps; for (int i=0;i<5;i++) reps.push_back(doPlan(planner, A, 4.0));
        bool ok = reps[0].ok; double worst = 0;
        for (size_t i=1;i<reps.size();i++) { if (!reps[i].ok) ok=false; else worst=std::max(worst,pathDiff(reps[0].path,reps[i].path)); }
        addSynthetic("determ", "same target x5", ok && worst<=1e-5, "max path diff " + (std::isinf(worst)?std::string("size mismatch"):num(worst,9)) + " rad");
        PlanOut a1 = doPlan(planner, A, 4.0); doPlan(planner, B, 4.0); PlanOut a2 = doPlan(planner, A, 4.0);
        double d = pathDiff(a1.path, a2.path);
        addSynthetic("determ", "A,B,A (hidden state)", a1.ok && a2.ok && d<=1e-5, "A-vs-A diff " + (std::isinf(d)?std::string("size mismatch"):num(d,9)) + " rad");
        std::vector<double> ms; int fails = 0;
        for (int i=0;i<200;i++) { PlanOut p = doPlan(planner, A, 4.0); ms.push_back(p.ms); if (!p.ok) fails++; }
        std::sort(ms.begin(), ms.end());
        addSynthetic("determ", "200 replans", fails==0, "fails=" + std::to_string(fails) + " median " + num(ms[100],3) + "ms p99 " + num(ms[198],3) + "ms max " + num(ms.back(),3) + "ms");
    }

    // Plan-only. only>=0 runs a single case (use with a shell loop to isolate crashes).
    void sectionRobust(int only = -1, bool crashy = false) {
        Vec good = makeTarget(home, 0.05, 0.0, 0.03, 0,0,1, 10, true);
        auto bad = [&](int i, double v) { Vec t = good; t[i] = v; return t; };
        struct B { std::string n; Vec t; double d; Expect e; };
        std::vector<B> bs = {
            {"NaN position",          bad(0,NaN), 4, Expect::MUST_REJECT},
            {"inf position",          bad(1,INF), 4, Expect::MUST_REJECT},
            {"NaN rotation",          bad(4,NaN), 4, Expect::MUST_REJECT},
            {"empty target",          Vec{},      4, Expect::MUST_REJECT},
            {"5-element target",      Vec(good.begin(), good.begin()+5), 4, Expect::MUST_REJECT},
            {"7-element target",      [&]{ Vec t=good; t.push_back(0); return t; }(), 4, Expect::MUST_REJECT},
            {"negative duration",     good, -1.0, Expect::MUST_REJECT},
            {"zero duration",         good, 0.0,  Expect::MUST_REJECT},
            {"NaN duration",          good, NaN,  Expect::MUST_REJECT},
            {"huge rotvec (|r|=100)", [&]{ Vec t=good; t[3]=100;t[4]=0;t[5]=0; return t; }(), 4, Expect::MAY},
            {"duration 1e-6",         good, 1e-6, Expect::MAY},
            {"duration 600s",         good, 600.0, Expect::MAY},
            {"2m away",               bad(0, 2.0), 5, Expect::MUST_REJECT},
            {"-2m Z",                 bad(2,-2.0), 5, Expect::MUST_REJECT},
            {"inside base",           [&]{ Vec t=good; t[0]=0;t[1]=0;t[2]=0.0; return t; }(), 5, Expect::MUST_REJECT},
        };
        int idx = 0;
        for (auto& b : bs) {
            int my = idx++;
            if (only >= 0 && my != only) continue;
            if (only < 0 && !crashy && b.t.size() != 6) {
                say("  [robust] %s SKIPPED (wrong-size vector; use --crashy or --robust-only %d)\n", b.n.c_str(), my);
                continue;
            }
            say("  [robust] %s ...\n", b.n.c_str());
            runCase("robust", b.n, b.t, b.d, b.e, false);
        }
    }
};

// ------------------------------------------------------------------ csv + summary
static void writeCsv(const std::string& path, const std::vector<Row>& rows) {
    std::ofstream o(path);
    o << "cat,name,expect,plan_ok,threw,executed,exec_ok,verdict,npts,plan_ms,req_dur,plan_dur,vmax,amax,jmax,jump,fk_pos_mm,fk_rot_deg,start_gap,pos_mm,rot_deg,xtrack_max,xtrack_rms,time_ratio,note\n";
    for (const auto& r : rows)
        o << r.cat << ",\"" << r.name << "\"," << expStr(r.ex) << "," << r.plan_ok << "," << r.threw << "," << r.executed << ","
          << r.exec_ok << "," << verStr(r.v) << "," << r.npts << "," << r.ms << "," << r.req_dur << "," << r.plan_dur << ","
          << r.vmax << "," << r.amax << "," << r.jmax << "," << r.jump << "," << r.plan_pos << "," << r.plan_rot << "," << r.gap << ","
          << r.pos << "," << r.rot << "," << r.xtrack << "," << r.xtrack_rms << "," << r.tratio << ",\"" << r.note << "\"\n";
}

static void summary(const Harness& h) {
    std::map<std::string, std::array<int,3>> cat;
    int P=0, W=0, F=0; double wp=0, wr=0, wx=0, wv=0, wa=0, wfk=0;
    std::vector<double> ms;
    for (const auto& r : h.rows) {
        cat[r.cat][(int)r.v]++; ((int)r.v==0?P:(int)r.v==1?W:F)++;
        if (r.executed) { wp=std::max(wp,r.pos); wr=std::max(wr,r.rot); wx=std::max(wx,r.xtrack); }
        if (r.plan_ok) { wv=std::max(wv,r.vmax); wa=std::max(wa,r.amax); wfk=std::max(wfk,r.plan_pos); }
        if (r.ms>0) ms.push_back(r.ms);
    }
    say("\n================ SUMMARY ================\n");
    for (auto& c : cat) say("  %-7s pass %-3d warn %-3d fail %-3d\n", c.first.c_str(), c.second[0], c.second[1], c.second[2]);
    say("  TOTAL   pass %d  warn %d  fail %d\n", P, W, F);
    say("\n  worst FK(path end) vs target (plan-level, independent oracle): %.4f mm\n", wfk);
    say("  worst planned vmax %.3f rad/s, amax %.3f rad/s^2 (limits %.1f / %.1f)\n", wv, wa, VEL_LIM, ACC_LIM);
    if (h.execute) {
        say("  worst target-reached error: %.4f mm, %.4f deg\n", wp, wr);
        say("  worst cross-track deviation while moving: %.4f rad\n", wx);
        say("  FK oracle vs robot TCP (sanity of this test's FK): %.4f mm%s\n", h.oracle_max_mm,
            h.oracle_max_mm>0.2 ? "  <-- oracle unreliable, plan-level FK checks may be wrong" : "");
    }
    if (!ms.empty()) { std::sort(ms.begin(), ms.end()); say("  plan time: median %.3f ms, p99 %.3f ms\n", ms[ms.size()/2], ms[(size_t)(ms.size()*0.99)]); }
    if (h.aborted) say("\n  SUITE ABORTED EARLY\n");
    say("\nFAIL / WARN details:\n");
    for (const auto& r : h.rows) if (r.v != Verdict::PASS) say("  [%s] %s / %s : %s\n", verStr(r.v), r.cat.c_str(), r.name.c_str(), r.note.c_str());
}

// ------------------------------------------------------------------ main
int main(int argc, char** argv) {
    OUT = fdopen(dup(STDOUT_FILENO), "w");
    bool execute=false, risky=false, crashy=false; int nNear=15, nWide=8, robustOnly=-1; unsigned seed=42; double zmin=0.05;
    std::string csv = "planner_blackbox_results.csv";
    for (int i=1;i<argc;i++) {
        std::string a = argv[i];
        if (a=="--execute") execute=true;
        else if (a=="--risky") risky=true;
        else if (a=="--crashy") crashy=true;
        else if (a=="--verbose") g_quiet=false;
        else if (a=="--near" && i+1<argc) nNear=std::stoi(argv[++i]);
        else if (a=="--wide" && i+1<argc) nWide=std::stoi(argv[++i]);
        else if (a=="--seed" && i+1<argc) seed=std::stoul(argv[++i]);
        else if (a=="--zmin" && i+1<argc) zmin=std::stod(argv[++i]);
        else if (a=="--csv"  && i+1<argc) csv=argv[++i];
        else if (a=="--robust-only" && i+1<argc) robustOnly=std::stoi(argv[++i]);
    }
    say("Mode: %s%s | seed %u | z floor %.2f m | planner output %s\n",
        execute ? "PLAN + EXECUTE" : "PLAN ONLY", (execute && risky) ? " + RISKY (wide/singular/wrap/reach/short-duration moves)" : "",
        seed, zmin, g_quiet ? "silenced" : "verbose");

    std::string config_path = "/home/anandu/motionplanner/config/config.json";
    Config config(config_path, "UR5e");
    std::string ip = "172.17.0.2";
    ur_rtde::RTDEReceiveInterface r(ip);
    ur_rtde::DashboardClient d(ip);
    robotdriver::UR5eDriver driver(ip, r, d);
    MotionPlanner planner(config, driver);

    say("\nMove the robot to a HOME pose with plenty of clearance (URSim recommended; Remote Control mode).\n"
        "Press y to capture it : ");
    char c; std::cin >> c;
    if (c!='y' && c!='Y') { say("Aborted\n"); return 1; }

    Harness h(planner, r, execute, risky, zmin, seed);
    h.home = r.getActualTCPPose();
    Vec qh = r.getActualQ();
    h.Toff = mul4(inv4(fk(qh)), poseToMat(h.home));
    h.homeSig = elbowSig(qh);
    Vec off = matToPose(h.Toff);
    say("Home TCP: "); for (double v : h.home) say("%.4f ", v);
    say("\nHome Q  : "); for (double v : qh) say("%.4f ", v);
    say("\nTool offset assumed by FK oracle: [%.4f %.4f %.4f] m, rotation %.3f deg\n", off[0], off[1], off[2],
        rotAngle(rotvec2mat({0,0,0,off[3],off[4],off[5]})) * 180.0 / M_PI);
    say("Home elbow class: %d\n", h.homeSig);

    if (robustOnly >= 0) {            // single robustness case, for crash isolation
        printHeader(); h.sectionRobust(robustOnly, true); summary(h); return 0;
    }

    if (execute) {
        say("\nThe robot WILL move many times. Clear the workspace, keep the e-stop within reach.\nPress y to start : ");
        std::cin >> c;
        if (c!='y' && c!='Y') { say("Aborted\n"); return 1; }
    }

    printHeader();
    bool ok = h.sectionCart();
    if (ok) ok = h.sectionJoint(nNear, nWide);
    if (ok) ok = h.sectionSingular();
    if (ok) ok = h.sectionWrap();
    if (ok) ok = h.sectionDuration();
    if (ok) h.sectionReach();
    if (ok) h.sectionStale();
    if (ok) h.sectionDeterminism();
    writeCsv(csv, h.rows);
    if (ok) h.sectionRobust(-1, crashy);
    writeCsv(csv, h.rows);

    summary(h);
    say("\nCSV written to %s\n", csv.c_str());
    int fails = 0; for (auto& r2 : h.rows) if (r2.v == Verdict::FAIL) fails++;
    return (fails == 0 && !h.aborted) ? 0 : 1;
}