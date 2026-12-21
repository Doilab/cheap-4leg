// ============================================================================
// fuzz_customkick.cpp
//
// Host-side fuzz and property tests for the maths in IK/CustomKickMovement.h.
// Runs on a PC. No robot, no Arduino libraries. Build and run with build.sh.
//
// What is tested (kick legs 0 and 3, one robot offset set per binary):
//   1. interpolation   keyframes are hit exactly, linear in between, clamped,
//                      bounded by the neighbouring keyframes, no jumps
//   2. mirroring       leg 3 mirrors leg 0 (y), raw IK angles are symmetric
//   3. sanitize        everything ends up in range, idempotent, valid data unchanged
//   4. validate/junk   NaN, inf and huge values are rejected; messages are safe
//                      for JSON and never overflow small buffers
//   5. grid            constant curves: Validate() agrees with SolveLeg();
//                      prints counts + checksum so changes between runs are visible
//   6. store           CustomKickStore returns what was stored
//   7. fine sampling   every curve accepted by Validate() (which samples every
//                      2 %) is re-checked with many more samples:
//                        non-finite angle           -> FAIL
//                        servo limit exceeded       -> WARNING (max overshoot reported)
//   8. robustness      Sample(NaN) probe (informational)
//
// Exit code: 0 = no failures (warnings are allowed), 1 = at least one failure.
// ============================================================================
#include "host_stubs.h"

#include <glm/glm.hpp>
#include "config.h"                    // generated per robot by build.sh (OffsetAngles, ROBOT_NO)
#include "IK/CustomKickMovement.h"

#include <cfloat>
#include <climits>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <random>

#if defined(__unix__) || defined(__APPLE__)
  #include <sys/wait.h>
  #include <unistd.h>
  #define HAVE_FORK 1
#else
  #define HAVE_FORK 0
#endif

// ----------------------------------------------------------------------------
// options
// ----------------------------------------------------------------------------
struct Options {
  uint32_t seed;
  long iterations;          // random curves per generator
  int  fineSteps;           // samples per curve in the fine check
  int  maxFailurePrints;    // failure details printed (all failures are counted)
  bool printGrid;
  Options() : seed(12345), iterations(20000), fineSteps(1000), maxFailurePrints(10), printGrid(false) {}
};

static void printUsage(const char* prog)
{
  printf("Usage: %s [options]\n"
         "  --seed N           random seed (default 12345)\n"
         "  --iterations N     random curves per generator (default 20000)\n"
         "  --fine-steps N     samples per curve in the fine check (default 1000; use a multiple of 200)\n"
         "  --max-failures N   failure details to print (default 10)\n"
         "  --print-grid       print the y=0 reachability slice for both kick legs\n"
         "  --help             this text\n", prog);
}

static bool parseArgs(int argc, char** argv, Options& o)
{
  for (int i = 1; i < argc; i++) {
    const char* a = argv[i];
    bool hasValue = (i + 1 < argc);
    if (!strcmp(a, "--help") || !strcmp(a, "-h")) { printUsage(argv[0]); return false; }
    else if (!strcmp(a, "--print-grid")) o.printGrid = true;
    else if (!strcmp(a, "--seed") && hasValue)         o.seed = (uint32_t)strtoul(argv[++i], NULL, 10);
    else if (!strcmp(a, "--iterations") && hasValue)   o.iterations = strtol(argv[++i], NULL, 10);
    else if (!strcmp(a, "--fine-steps") && hasValue)   o.fineSteps = (int)strtol(argv[++i], NULL, 10);
    else if (!strcmp(a, "--max-failures") && hasValue) o.maxFailurePrints = (int)strtol(argv[++i], NULL, 10);
    else { fprintf(stderr, "unknown or incomplete option: %s\n", a); printUsage(argv[0]); return false; }
  }
  if (o.iterations < 1 || o.fineSteps < 10) {
    fprintf(stderr, "--iterations must be >= 1 and --fine-steps >= 10\n");
    return false;
  }
  return true;
}

// ----------------------------------------------------------------------------
// random numbers
// ----------------------------------------------------------------------------
class Rng {
 public:
  explicit Rng(uint32_t seed) : gen_(seed) {}
  float uni(float a, float b)  { std::uniform_real_distribution<float> d(a, b); return d(gen_); }
  float gauss(float sigma)     { std::normal_distribution<float> d(0.0f, sigma); return d(gen_); }
  int   index(int n)           { std::uniform_int_distribution<int> d(0, n - 1); return d(gen_); }
  bool  chance(float p)        { return uni(0.0f, 1.0f) < p; }
 private:
  std::mt19937 gen_;
};

// Curve generators. A: uniform over the full slider ranges (almost everything is
// rejected - that is the point). B: random walk from the support pose, looks like
// a hand-drawn curve. C: uniform inside the region that is reachable for most x.
enum Gen { GEN_UNIFORM = 0, GEN_WALK = 1, GEN_BOX = 2, GEN_COUNT = 3 };
static const char* GEN_NAME[GEN_COUNT] = {
  "A uniform, full ranges", "B random walk (smooth)", "C box z<=60 |y|<=30"
};

static void generate(Gen g, Rng& r, CustomKick& k)
{
  if (g == GEN_UNIFORM) {
    for (int i = 0; i < CustomKick::POINTS; i++) {
      k.x[i] = r.uni(CK_XY_MIN, CK_XY_MAX); k.y[i] = r.uni(CK_XY_MIN, CK_XY_MAX); k.z[i] = r.uni(0, 120);
    }
  } else if (g == GEN_WALK) {
    float x = -20, y = 0, z = 25;                       // pose the support move ends in
    for (int i = 0; i < CustomKick::POINTS; i++) {
      k.x[i] = x; k.y[i] = y; k.z[i] = z;
      x = ckClamp(x + r.gauss(18), CK_XY_MIN, CK_XY_MAX);
      y = ckClamp(y + r.gauss(8),  CK_XY_MIN, CK_XY_MAX);
      z = ckClamp(z + r.gauss(14),   0, 120);
    }
  } else {
    for (int i = 0; i < CustomKick::POINTS; i++) {
      k.x[i] = r.uni(CK_XY_MIN, CK_XY_MAX); k.y[i] = r.uni(CK_XY_MIN/2, CK_XY_MAX/2); k.z[i] = r.uni(0, 60);
    }
  }
}

// Garbage for the robustness tests: mix of special values and wide random numbers.
static float junkValue(Rng& r)
{
  static const float specials[] = {
    NAN, INFINITY, -INFINITY, FLT_MAX, -FLT_MAX, 1e30f, -1e30f, 1e5f, -1e5f,
    0.0f, -0.0f, 60.0f, -60.0f, 120.0f, 61.0f, -61.0f, 120.5f, -0.5f
  };
  if (r.chance(0.5f)) return specials[r.index((int)(sizeof(specials) / sizeof(specials[0])))];
  return r.uni(-200.0f, 200.0f);
}

static void generateJunk(Rng& r, CustomKick& k)
{
  for (int i = 0; i < CustomKick::POINTS; i++) {
    k.x[i] = r.chance(0.8f) ? r.uni(CK_XY_MIN, CK_XY_MAX) : junkValue(r);
    k.y[i] = r.chance(0.8f) ? r.uni(CK_XY_MIN, CK_XY_MAX) : junkValue(r);
    k.z[i] = r.chance(0.8f) ? r.uni(0, 120)  : junkValue(r);
  }
  static const int durations[] = { INT_MIN, -1, 0, 1, 199, 200, 800, 3000, 3001, INT_MAX };
  k.durationMs = r.chance(0.5f) ? durations[r.index((int)(sizeof(durations) / sizeof(durations[0])))]
                                : (int)r.uni(-5000.0f, 5000.0f);
}

// ----------------------------------------------------------------------------
// reporting
// ----------------------------------------------------------------------------
struct Section {
  const char* name;
  long checks, failures, warnings;
  explicit Section(const char* n) : name(n), checks(0), failures(0), warnings(0) {}
};

static Section*          g_section = NULL;
static long              g_totalFailures = 0;
static long              g_totalWarnings = 0;
static int               g_printedFailures = 0;
static int               g_maxFailurePrints = 10;
static uint32_t          g_seed = 0;
static const CustomKick* g_ctxCurve = NULL;     // curve under test, printed with every failure
static int               g_ctxLeg = 0;
static const char*       g_ctxGen = "";

static void setContext(const CustomKick* k, int leg, const char* gen) { g_ctxCurve = k; g_ctxLeg = leg; g_ctxGen = gen; }
static void clearContext() { g_ctxCurve = NULL; }

// prints a curve in the query format of /kick/set, so a failing case can be pasted into the web page tester
static void printReplay(const CustomKick& k, int leg)
{
  const float* arr[3] = { k.x, k.y, k.z };
  const char   nm[3]  = { 'x', 'y', 'z' };
  printf("      replay: /kick/set?leg=%d&dur=%d", leg, k.durationMs);
  for (int c = 0; c < 3; c++) {
    printf("&%c=", nm[c]);
    for (int i = 0; i < CustomKick::POINTS; i++) {
      if (i) printf(",");
      printf("%.6g", arr[c][i]);
    }
  }
  printf("\n");
}

static void reportFailure(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static void reportFailure(const char* fmt, ...)
{
  g_section->failures++;
  g_totalFailures++;
  if (g_printedFailures >= g_maxFailurePrints) return;
  g_printedFailures++;

  va_list ap;
  va_start(ap, fmt);
  printf("    FAIL [%s] ", g_section->name);
  vprintf(fmt, ap);
  printf("\n");
  va_end(ap);
  if (g_ctxCurve) {
    printf("      seed=%u generator=\"%s\" leg=%d\n", (unsigned)g_seed, g_ctxGen, g_ctxLeg);
    printReplay(*g_ctxCurve, g_ctxLeg);
  }
  if (g_printedFailures == g_maxFailurePrints) printf("    (more failures are counted but not printed)\n");
}

#define CHECK(cond, ...) do { g_section->checks++; if (!(cond)) reportFailure(__VA_ARGS__); } while (0)

static void beginSection(Section& s) { g_section = &s; clearContext(); }

static void endSection(Section& s)
{
  g_totalWarnings += s.warnings;
  printf("  [%s] %-22s %12ld checks, %ld failures", s.failures ? "FAIL" : "PASS", s.name, s.checks, s.failures);
  if (s.warnings) printf(", %ld warnings", s.warnings);
  printf("\n");
  g_section = NULL;
}

static bool nearf(float a, float b, float tol) { return std::fabs(a - b) <= tol; }

// ----------------------------------------------------------------------------
// independent IK evaluation (test side). Uses the firmware IK functions, but
// re-implements the servo-angle mapping of moveLegWithOffset() (servo.h), so the
// class' own mapping is cross-checked instead of trusted.
// ----------------------------------------------------------------------------
struct RawIk {
  bool  finite;
  glm::vec3 joint;      // leg angles from the IK
  float servo[3];       // servo angles as moveLegWithOffset() computes them
  float maxAbs;         // largest |servo angle|
  int   worstJoint;     // 0..2
};

static RawIk rawIk(int leg, const glm::vec3& bodyPos)
{
  RobotState st;
  for (int l = 0; l < 4; l++) { st.legs[l].footPos = glm::vec3(0.0f); st.legs[l].jointAngles = glm::vec3(0.0f); }
  SetFootPosIKBodyCoordinateToRobotState(leg, bodyPos, &st);

  RawIk r;
  r.joint = st.legs[leg].jointAngles;
  r.finite = std::isfinite(r.joint.x) && std::isfinite(r.joint.y) && std::isfinite(r.joint.z);
  r.servo[0] =  r.joint.x + OffsetAngles[leg][0];
  r.servo[1] = -r.joint.y + OffsetAngles[leg][1];
  r.servo[2] =  r.joint.z + OffsetAngles[leg][2] - 90.0f;
  r.maxAbs = 0.0f;
  r.worstJoint = 0;
  if (r.finite) {
    for (int j = 0; j < 3; j++) {
      if (std::fabs(r.servo[j]) > r.maxAbs) { r.maxAbs = std::fabs(r.servo[j]); r.worstJoint = j; }
    }
  }
  return r;
}

static const int KICK_LEGS[2] = { 0, 3 };

// ----------------------------------------------------------------------------
// 1. interpolation
// ----------------------------------------------------------------------------
static void testInterpolation(Rng& rng, const Options& opt)
{
  Section sec("interpolation");
  beginSection(sec);

  for (long n = 0; n < opt.iterations; n++) {
    CustomKick k;
    generate(GEN_UNIFORM, rng, k);
    setContext(&k, 0, GEN_NAME[GEN_UNIFORM]);
    const int P = CustomKick::POINTS;

    // keyframes are hit exactly
    for (int i = 0; i < P; i++) {
      glm::vec3 p = k.Sample((float)i / (float)(P - 1));
      CHECK(nearf(p.x, k.x[i], 1e-3f) && nearf(p.y, k.y[i], 1e-3f) && nearf(p.z, k.z[i], 1e-3f),
            "keyframe %d not hit: got (%.4f, %.4f, %.4f), expected (%.4f, %.4f, %.4f)",
            i, p.x, p.y, p.z, k.x[i], k.y[i], k.z[i]);
    }

    // random phase equals an explicit straight line (double precision reference)
    float ph = rng.uni(0.0f, 1.0f);
    double t = (double)ph * (P - 1);
    int seg = (int)t;
    if (seg > P - 2) seg = P - 2;
    double f = t - seg;
    glm::vec3 p = k.Sample(ph);
    double ex = k.x[seg] + ((double)k.x[seg + 1] - k.x[seg]) * f;
    double ey = k.y[seg] + ((double)k.y[seg + 1] - k.y[seg]) * f;
    double ez = k.z[seg] + ((double)k.z[seg + 1] - k.z[seg]) * f;
    CHECK(nearf(p.x, (float)ex, 1e-3f) && nearf(p.y, (float)ey, 1e-3f) && nearf(p.z, (float)ez, 1e-3f),
          "phase %.5f: got (%.4f, %.4f, %.4f), straight line gives (%.4f, %.4f, %.4f)",
          ph, p.x, p.y, p.z, (float)ex, (float)ey, (float)ez);

    // result stays between the two neighbouring keyframes
    float lox = k.x[seg] < k.x[seg + 1] ? k.x[seg] : k.x[seg + 1], hix = k.x[seg] < k.x[seg + 1] ? k.x[seg + 1] : k.x[seg];
    float loz = k.z[seg] < k.z[seg + 1] ? k.z[seg] : k.z[seg + 1], hiz = k.z[seg] < k.z[seg + 1] ? k.z[seg + 1] : k.z[seg];
    CHECK(p.x >= lox - 1e-3f && p.x <= hix + 1e-3f && p.z >= loz - 1e-3f && p.z <= hiz + 1e-3f,
          "phase %.5f leaves the range of its neighbouring keyframes", ph);

    // phases outside 0..1 are clamped
    glm::vec3 lo = k.Sample(-0.25f), lo0 = k.Sample(0.0f), hi = k.Sample(1.75f), hi1 = k.Sample(1.0f);
    CHECK(nearf(lo.x, lo0.x, 1e-6f) && nearf(lo.y, lo0.y, 1e-6f) && nearf(lo.z, lo0.z, 1e-6f) &&
          nearf(hi.x, hi1.x, 1e-6f) && nearf(hi.y, hi1.y, 1e-6f) && nearf(hi.z, hi1.z, 1e-6f),
          "phase clamping broken: Sample(-0.25) != Sample(0) or Sample(1.75) != Sample(1)");

    // no jumps: a tiny phase step moves the point by at most (max slope * step)
    float ph2 = ph + 1e-4f;
    if (ph2 > 1.0f) ph2 = 1.0f;
    float maxStep = 0.0f;
    for (int i = 0; i < P - 1; i++) {
      float d = std::fabs(k.x[i + 1] - k.x[i]);
      float dy = std::fabs(k.y[i + 1] - k.y[i]);
      float dz = std::fabs(k.z[i + 1] - k.z[i]);
      if (dy > d) d = dy;
      if (dz > d) d = dz;
      if (d > maxStep) maxStep = d;
    }
    glm::vec3 q = k.Sample(ph2);
    float bound = (float)(P - 1) * maxStep * (ph2 - ph) + 1e-3f;
    CHECK(nearf(q.x, p.x, bound) && nearf(q.y, p.y, bound) && nearf(q.z, p.z, bound),
          "jump between phase %.5f and %.5f", ph, ph2);
  }
  endSection(sec);
}

// ----------------------------------------------------------------------------
// 2. mirroring between leg 0 (left) and leg 3 (right)
// ----------------------------------------------------------------------------
static void testMirroring(Rng& rng, const Options& opt)
{
  Section sec("mirroring");
  beginSection(sec);

  for (long n = 0; n < opt.iterations; n++) {
    CustomKick k;
    glm::vec3 v(rng.uni(CK_XY_MIN, CK_XY_MAX), rng.uni(CK_XY_MIN, CK_XY_MAX), rng.uni(0, 120));

    // keyframe coordinates -> body coordinates
    glm::vec3 p0 = k.ToBody(0, v), p3 = k.ToBody(3, v);
    CHECK(p0.x == p3.x && p0.z == p3.z, "x/z differ between legs: (%.3f, %.3f) vs (%.3f, %.3f)", p0.x, p0.z, p3.x, p3.z);
    CHECK(nearf(p0.y - k.FB_vec[0].y, -(p3.y - k.FB_vec[3].y), 1e-4f),
          "y offset is not mirrored: leg0 %+.3f, leg3 %+.3f", p0.y - k.FB_vec[0].y, p3.y - k.FB_vec[3].y);
    CHECK(nearf(p0.z, k.FB_vec[0].z + v.z, 1e-4f), "z is not 'height above floor': got %.3f", p0.z);

    // with mirroring switched off, +y is the same body direction on both sides
    k.mirrorRightSide = false;
    glm::vec3 q3 = k.ToBody(3, v);
    CHECK(nearf(q3.y - k.FB_vec[3].y, v.y, 1e-4f), "mirrorRightSide=false still mirrors y");
    k.mirrorRightSide = true;

    // raw IK of the two mirrored body positions: th1 flips sign, th2/th3 are equal
    RawIk a = rawIk(0, p0), b = rawIk(3, p3);
    CHECK(a.finite == b.finite, "reachability differs between mirrored positions (leg0 %d, leg3 %d)", (int)a.finite, (int)b.finite);
    if (a.finite && b.finite) {
      CHECK(nearf(a.joint.x, -b.joint.x, 0.01f) && nearf(a.joint.y, b.joint.y, 0.01f) && nearf(a.joint.z, b.joint.z, 0.01f),
            "IK not symmetric: leg0 (%.3f, %.3f, %.3f) leg3 (%.3f, %.3f, %.3f)",
            a.joint.x, a.joint.y, a.joint.z, b.joint.x, b.joint.y, b.joint.z);
    }
  }
  endSection(sec);
}

// ----------------------------------------------------------------------------
// 3. Sanitize
// ----------------------------------------------------------------------------
static bool sameCurve(const CustomKick& a, const CustomKick& b)
{
  for (int i = 0; i < CustomKick::POINTS; i++) {
    if (!(a.x[i] == b.x[i] && a.y[i] == b.y[i] && a.z[i] == b.z[i])) return false;   // NaN compares false -> caught
  }
  return a.durationMs == b.durationMs;
}

static void testSanitize(Rng& rng, const Options& opt)
{
  Section sec("sanitize");
  beginSection(sec);

  for (long n = 0; n < opt.iterations; n++) {
    // junk in -> everything valid out, and a second pass changes nothing
    CustomKick k;
    generateJunk(rng, k);
    k.Sanitize();
    setContext(&k, 0, "junk after Sanitize");
    bool ok = true;
    for (int i = 0; i < CustomKick::POINTS; i++) {
      ok = ok && std::isfinite(k.x[i]) && std::isfinite(k.y[i]) && std::isfinite(k.z[i]);
      ok = ok && k.x[i] >= CK_XY_MIN && k.x[i] <= CK_XY_MAX;
      ok = ok && k.y[i] >= CK_XY_MIN && k.y[i] <= CK_XY_MAX;
      ok = ok && k.z[i] >= CK_Z_MIN && k.z[i] <= CK_Z_MAX;
    }
    CHECK(ok, "Sanitize left a value non-finite or out of range");
    CHECK(k.durationMs >= CK_DUR_MIN_MS && k.durationMs <= CK_DUR_MAX_MS, "duration %d out of range after Sanitize", k.durationMs);
    CustomKick again = k;
    again.Sanitize();
    CHECK(sameCurve(k, again), "Sanitize is not idempotent");

    // valid data in -> unchanged
    CustomKick v;
    generate(GEN_UNIFORM, rng, v);
    v.durationMs = 200 + rng.index(2801);
    CustomKick before = v;
    v.Sanitize();
    setContext(&before, 0, "valid before Sanitize");
    CHECK(sameCurve(before, v), "Sanitize changed data that was already valid");
  }
  endSection(sec);
}

// ----------------------------------------------------------------------------
// 4. Validate() against junk, and its error messages
// ----------------------------------------------------------------------------
static bool hasNonFinite(const CustomKick& k)
{
  for (int i = 0; i < CustomKick::POINTS; i++) {
    if (!std::isfinite(k.x[i]) || !std::isfinite(k.y[i]) || !std::isfinite(k.z[i])) return true;
  }
  return false;
}

static void testValidateJunk(Rng& rng, const Options& opt)
{
  Section sec("validate vs junk");
  beginSection(sec);

  for (long n = 0; n < opt.iterations; n++) {
    CustomKick k;
    generateJunk(rng, k);                                   // NOT sanitized on purpose
    for (int li = 0; li < 2; li++) {
      int leg = KICK_LEGS[li];
      setContext(&k, leg, "junk (unsanitized)");

      char msg[96];
      msg[0] = 0;
      bool accepted = k.Validate(leg, msg, sizeof(msg));

      if (hasNonFinite(k)) {
        CHECK(!accepted, "a curve containing NaN/inf was accepted");
      }
      if (!accepted) {
        size_t len = strlen(msg);
        CHECK(len > 0 && len < sizeof(msg), "rejection without a (terminated) message");
        CHECK(!strchr(msg, '"') && !strchr(msg, '\\') && !strchr(msg, '\n') && !strchr(msg, '\r'),
              "message is not JSON-safe: '%s'", msg);
      }

      // tiny buffer: must stay inside it and be terminated
      unsigned char buf[40];
      memset(buf, 0xAA, sizeof(buf));
      k.Validate(leg, (char*)buf, 5);
      bool intact = true;
      for (size_t i = 5; i < sizeof(buf); i++) intact = intact && (buf[i] == 0xAA);
      CHECK(intact, "Validate wrote past the end of a 5 byte buffer");
      if (!accepted) {
        bool terminated = false;
        for (size_t i = 0; i < 5; i++) terminated = terminated || (buf[i] == 0);
        CHECK(terminated, "message in a 5 byte buffer is not terminated");
      }

      // no buffer at all must not crash
      k.Validate(leg, NULL, 0);
    }

    // invalid leg numbers are refused, never used as an array index
    static const int badLegs[] = { -1, 4, 99, INT_MIN };
    for (int bi = 0; bi < 4; bi++) {
      char msg[96];
      CHECK(!k.Validate(badLegs[bi], msg, sizeof(msg)), "invalid leg %d accepted", badLegs[bi]);
    }
  }
  clearContext();
  endSection(sec);
}

// ----------------------------------------------------------------------------
// 5. grid of constant curves: Validate() must agree with SolveLeg()
// ----------------------------------------------------------------------------
static void testGrid(const Options& opt)
{
  Section sec("grid");
  beginSection(sec);

  printf("  grid 13x13x13 (x,y = %f..%f step 10, z = 0..120 step 10)\n", CK_XY_MIN, CK_XY_MAX);
  for (int li = 0; li < 2; li++) {
    int leg = KICK_LEGS[li];
    long okCount = 0, unreachable = 0, limited = 0;
    uint32_t hash = 2166136261u;                                      // FNV-1a over the result codes

    for (int xi = CK_XY_MIN; xi <= CK_XY_MAX; xi += 10) {
      for (int yi = CK_XY_MIN; yi <= CK_XY_MAX; yi += 10) {
        for (int zi = 0; zi <= 120; zi += 10) {
          CustomKick k;
          for (int i = 0; i < CustomKick::POINTS; i++) { k.x[i] = (float)xi; k.y[i] = (float)yi; k.z[i] = (float)zi; }
          setContext(&k, leg, "grid point (constant curve)");

          glm::vec3 angles;
          CustomKick::SolveResult r = k.SolveLeg(leg, k.ToBody(leg, glm::vec3((float)xi, (float)yi, (float)zi)), angles);
          char msg[96];
          bool accepted = k.Validate(leg, msg, sizeof(msg));
          CHECK(accepted == (r == CustomKick::SOLVE_OK),
                "Validate (%s) disagrees with SolveLeg (%d) at x=%d y=%d z=%d", accepted ? "accept" : "reject", (int)r, xi, yi, zi);

          if (r == CustomKick::SOLVE_OK) okCount++; else if (r == CustomKick::SOLVE_LIMIT) limited++; else unreachable++;
          hash ^= (uint32_t)r; hash *= 16777619u;
        }
      }
    }
    printf("    leg %d: ok=%ld  servo-limit=%ld  unreachable=%ld  checksum=%08x\n", leg, okCount, limited, unreachable, (unsigned)hash);
  }

  if (opt.printGrid) {
    for (int li = 0; li < 2; li++) {
      int leg = KICK_LEGS[li];
      printf("\n  reachability slice y=0, leg %d   ('#' ok, 'L' servo limit, '.' unreachable)\n       x:", leg);
      for (int xi = CK_XY_MIN; xi <= CK_XY_MAX; xi += 10) printf("%4d", xi);
      printf("\n");
      for (int zi = 120; zi >= 0; zi -= 10) {
        printf("    z=%3d  ", zi);
        for (int xi = CK_XY_MIN; xi <= CK_XY_MAX; xi += 10) {
          CustomKick k;
          glm::vec3 a;
          CustomKick::SolveResult r = k.SolveLeg(leg, k.ToBody(leg, glm::vec3((float)xi, 0.0f, (float)zi)), a);
          printf("%4c", r == CustomKick::SOLVE_OK ? '#' : (r == CustomKick::SOLVE_LIMIT ? 'L' : '.'));
        }
        printf("\n");
      }
    }
    printf("\n");
  }
  clearContext();
  endSection(sec);
}

// ----------------------------------------------------------------------------
// 6. store
// ----------------------------------------------------------------------------
static void testStore()
{
  Section sec("store");
  beginSection(sec);

  CustomKickStore store;
  CustomKick fresh;
  CustomKick snap0 = store.Snapshot();
  CHECK(sameCurve(snap0, fresh), "a fresh store does not return the default curve");

  CustomKick a;
  a.x[3] = 12.5f; a.y[7] = -33.0f; a.z[10] = 99.0f; a.durationMs = 777;
  store.Store(a);
  CustomKick b = store.Snapshot();
  CHECK(sameCurve(a, b), "Snapshot differs from what was stored");

  a.x[3] = -1.0f;                                          // changing the caller's copy must not touch the store
  CustomKick c = store.Snapshot();
  CHECK(nearf(c.x[3], 12.5f, 1e-6f), "store aliases the caller's object");
  endSection(sec);
}

// ----------------------------------------------------------------------------
// 7. fine sampling of accepted curves (the main check)
// ----------------------------------------------------------------------------
struct FineStats {
  long curves, accepted, warnCurves, nanCurves;
  float worstOver;                // largest servo-limit overshoot in degrees
  float widestNan;                // widest non-finite phase window, in percent of the curve
  FineStats() : curves(0), accepted(0), warnCurves(0), nanCurves(0), worstOver(0.0f), widestNan(0.0f) {}
};

struct WorstCase {
  float over;
  int joint, leg, gen;
  float phase;
  CustomKick curve;
  WorstCase() : over(0.0f), joint(0), leg(0), gen(0), phase(0.0f) {}
};

static void testFineSampling(Rng& rng, const Options& opt)
{
  Section sec("fine sampling");
  beginSection(sec);

  FineStats stats[GEN_COUNT][2];
  WorstCase worst;
  const float tol = 1e-3f;

  for (int g = 0; g < GEN_COUNT; g++) {
    for (long n = 0; n < opt.iterations; n++) {
      CustomKick k;
      generate((Gen)g, rng, k);

      for (int li = 0; li < 2; li++) {
        int leg = KICK_LEGS[li];
        setContext(&k, leg, GEN_NAME[g]);
        FineStats& st = stats[g][li];
        st.curves++;

        char msg[96];
        bool accepted = k.Validate(leg, msg, sizeof(msg));

        if (!accepted) {
          // the rejection must be justified: somewhere on the fine grid the curve really is
          // non-finite or over the limit (independent re-computation; the fine grid contains
          // the validator's own sample points when --fine-steps is a multiple of 200)
          bool found = false;
          for (int s = 0; s <= opt.fineSteps && !found; s++) {
            RawIk r = rawIk(leg, k.BodyPosAt(leg, (float)s / (float)opt.fineSteps));
            found = !r.finite || r.maxAbs > CK_SERVO_LIMIT - tol;
          }
          CHECK(found, "curve was rejected (%s) but the fine grid finds no violation", msg);
          continue;
        }

        st.accepted++;
        bool warned = false;
        int nanCount = 0;
        float nanFirst = 0.0f, nanLast = 0.0f;
        for (int s = 0; s <= opt.fineSteps; s++) {
          float phase = (float)s / (float)opt.fineSteps;
          glm::vec3 body = k.BodyPosAt(leg, phase);
          RawIk r = rawIk(leg, body);

          if (!r.finite) {                                  // NaN/inf: Validate() should have refused this curve
            if (nanCount == 0) nanFirst = phase;
            nanLast = phase;
            nanCount++;
            continue;
          }

          // the class and this independent computation must tell the same story
          glm::vec3 ang;
          CustomKick::SolveResult res = k.SolveLeg(leg, body, ang);
          bool consistent = (r.maxAbs <= CK_SERVO_LIMIT + tol || res != CustomKick::SOLVE_OK) &&
                            (r.maxAbs >= CK_SERVO_LIMIT - tol || res != CustomKick::SOLVE_LIMIT);
          CHECK(consistent, "SolveLeg (%d) disagrees with the independent servo mapping (max |servo| %.3f) at phase %.4f",
                (int)res, r.maxAbs, phase);

          float over = r.maxAbs - CK_SERVO_LIMIT;           // tolerant: a warning, not a failure
          if (over > 0.0f) {
            warned = true;
            if (over > st.worstOver) st.worstOver = over;
            if (over > worst.over) {
              worst.over = over; worst.joint = r.worstJoint; worst.leg = leg; worst.gen = g;
              worst.phase = phase; worst.curve = k;
            }
          }
        }
        CHECK(nanCount == 0,
              "accepted curve is not reachable between validator samples: non-finite angle in phase %.1f%% .. %.1f%% (%d of %d fine samples)",
              nanFirst * 100.0f, nanLast * 100.0f, nanCount, opt.fineSteps + 1);
        if (nanCount) {
          st.nanCurves++;
          float width = (nanLast - nanFirst) * 100.0f;
          if (width > st.widestNan) st.widestNan = width;
        }
        if (warned) { st.warnCurves++; sec.warnings++; }
      }
    }
  }
  clearContext();
  endSection(sec);

  printf("\n  fine sampling of accepted curves: %d samples per curve (validator: 50)\n", opt.fineSteps);
  printf("  %-24s %3s %9s %9s %8s %8s %10s %7s %11s\n", "generator", "leg", "curves", "accepted", "accept%", "NaN", "NaN width", "warn", "worst over");
  for (int g = 0; g < GEN_COUNT; g++) {
    for (int li = 0; li < 2; li++) {
      const FineStats& st = stats[g][li];
      printf("  %-24s %3d %9ld %9ld %7.1f%% %8ld %8.2f %% %7ld %8.2f deg\n", GEN_NAME[g], KICK_LEGS[li], st.curves, st.accepted,
             st.curves ? 100.0 * st.accepted / st.curves : 0.0, st.nanCurves, st.widestNan, st.warnCurves, st.worstOver);
    }
  }
  if (worst.over > 0.0f) {
    printf("\n  WARNING: some accepted curves exceed the %.0f deg servo limit between validator samples.\n", CK_SERVO_LIMIT);
    printf("           worst: +%.2f deg on joint %d, leg %d, phase %.1f%% (generator \"%s\")\n",
           worst.over, worst.joint + 1, worst.leg, worst.phase * 100.0f, GEN_NAME[worst.gen]);
    printf("           moveServo() clamps at the limit, so the effect is a slightly flattened curve, not a stall.\n");
    printReplay(worst.curve, worst.leg);
  } else {
    printf("\n  no servo-limit overshoot between validator samples found.\n");
  }
}

// ----------------------------------------------------------------------------
// 8. robustness probe: Sample(NaN)
// ----------------------------------------------------------------------------
static void probeNanPhase()
{
  printf("  [INFO] probe: Sample(NaN phase) ... ");
#if HAVE_FORK
  fflush(stdout);
  pid_t pid = fork();
  if (pid == 0) {                                          // child: may crash, that is the question
    CustomKick k;
    volatile float nanPhase = NAN;                         // volatile: the compiler must not fold it away
    volatile float v = k.Sample(nanPhase).x;
    (void)v;
    _exit(0);
  }
  int status = 0;
  waitpid(pid, &status, 0);
  if (WIFSIGNALED(status)) {
    printf("CRASHED (signal %d)\n", WTERMSIG(status));
    printf("         Sample() indexes the keyframe arrays with (int)NaN, which is undefined behaviour and\n"
           "         platform dependent (this PC crashes, the ESP32 may not). It is not reachable from the\n"
           "         firmware today (phase = elapsed/duration, duration >= %d ms after Sanitize), but a\n"
           "         one-line guard at the top of Sample() makes it safe everywhere:\n"
           "             if (!(phase > 0.0f)) phase = 0.0f;   // also catches NaN\n", CK_DUR_MIN_MS);
    g_totalWarnings++;
  } else {
    printf("ok (no crash)\n");
  }
#else
  printf("skipped (needs fork())\n");
#endif
}

// ----------------------------------------------------------------------------
int main(int argc, char** argv)
{
  Options opt;
  if (!parseArgs(argc, argv, opt)) return 2;
  g_seed = opt.seed;
  g_maxFailurePrints = opt.maxFailurePrints;
  Rng rng(opt.seed);
  clock_t t0 = clock();

  printf("CustomKick fuzz test  |  robot %d  |  seed %u  |  %ld curves per generator\n", ROBOT_NO, (unsigned)opt.seed, opt.iterations);
  printf("OffsetAngles (servo offsets in degrees):\n");
  for (int l = 0; l < 4; l++) {
    printf("  leg %d%s: %6.1f %6.1f %6.1f\n", l, (l == 0 || l == 3) ? " (kick)" : "       ", OffsetAngles[l][0], OffsetAngles[l][1], OffsetAngles[l][2]);
  }
  printf("\n");

  testInterpolation(rng, opt);
  testMirroring(rng, opt);
  testSanitize(rng, opt);
  testValidateJunk(rng, opt);
  testGrid(opt);
  testStore();
  testFineSampling(rng, opt);
  printf("\n");
  probeNanPhase();

  double secs = (double)(clock() - t0) / CLOCKS_PER_SEC;
  printf("\nRESULT robot=%d seed=%u iterations=%ld failures=%ld warnings=%ld time=%.1fs %s\n",
         ROBOT_NO, (unsigned)opt.seed, opt.iterations, g_totalFailures, g_totalWarnings, secs,
         g_totalFailures ? "FAIL" : "PASS");
  return g_totalFailures ? 1 : 0;
}
