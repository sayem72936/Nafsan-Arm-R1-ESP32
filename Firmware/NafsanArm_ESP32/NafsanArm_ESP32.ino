// ============================================================================
//  NAFSAN ARM R1 - ESP32 edition: 3D-printed desktop robot arm (4 axes + gripper)
// ============================================================================
//  Hardware : ESP32 NodeMCU-32S (USB-C) + PCA9685 servo board, 5 micro servos on outputs 0..4:
//             S1 base, S2 shoulder, S3 elbow, S4 wrist (MG90S), S5 gripper (SG90 or MG90S),
//             passive buzzer on GPIO25, 2 x 18650 -> switch -> 5 V buck -> PCA9685 V+ and ESP32 5V.
//  Phone app: Android: PhoneApp/NafsanArm_Android.aia (App Inventor, Bluetooth)
//             iPhone : join Wi-Fi "NAFSAN-ARM-xxxx" (password nafsan123), open http://192.168.4.1
//  Arduino IDE: board "ESP32 Dev Module", Partition Scheme "Minimal SPIFFS (1.9MB APP with OTA)"
//
//  Joint values (what the app shows):
//    base     0..180   90 = forward, more = turn left
//    shoulder 0..180   elevation of the upper arm (0 = reaching forward, 90 = straight up)
//    elbow    0..180   90 = forearm at right angles to the upper arm, 180 = straight
//    wrist    0..180   90 = hand in line with the forearm, more = hand tips up
//    gripper  0..100   % open (0 = jaws touching)
//
//  Commands (text, each line ends with a newline):
//    b### s### e### w###   move a joint to ### (e.g. "b120")
//    g###                  gripper 0..100 % open
//    v#                    speed 1..9
//    H home   O open gripper   C close gripper   R record this pose   P play recorded poses (loops)
//    X stop (freeze)   Z clear the recorded poses   D demo (pick and place)   T joint test
//    K calibrate: every servo to its middle (90 deg) - for fitting the horns
//  If the phone disconnects, the arm freezes where it is.
//  The arm answers every 300 ms:  T,base,shoulder,elbow,wrist,gripper,poses,mode
//
//  Every move is checked by poseSafe() first: a pose that would hit the table, the base box or the
//  arm itself is refused with a low beep. The numbers below are read by CAD/firmware_sim.py and
//  CAD/check_fit.py, which test them against the real 3D parts.
// ============================================================================
#include "nafsan_esp32.h"

// ---------------- calibration (see the build guide, section 8) ----------------
const float TRIM[5] = {0, 0, 0, 0, 0};            // degrees, if a link is a little off at 90
// +1 or -1: which way each servo turns. Run the joint test (T): every joint must move the way
// the guide says. If one goes the wrong way, flip its sign here.
const float DIR[5] = {1, 1, -1, 1, 1};

// ---------------- arm geometry (mm) - the same numbers as CAD/arm_generator.py ----------------
const float L1 = 75.0;          // shoulder axis -> elbow axis
const float L2 = 75.0;          // elbow axis -> wrist axis
const float Z_SH = 95.0;        // shoulder axis above the table
const float YAW_X = 22.0;       // base axis: this far in front of the middle of the base box
const float U5 = 26.0;          // gripper servo / jaw pivots in the hand
const float V5 = 9.0;
const float GRIP_MAX = 35.0;    // each jaw turns this far from closed (0 %) to open (100 %)
const float BOX_X0 = -72.0;     // base box (seen from above)
const float BOX_X1 = 68.0;
const float BOX_Y = 55.0;
const float BOX_TOP = 56.0;     // top of the lid + the power switch + the electronics
const float TT_R = 45.0;        // turntable
const float TT_TOP = 63.4;
const float CLEAR = 2.0;        // keep at least this much air between parts

// ---------------- joints ----------------
const float J_MIN[5] = {0, 5, 30, 5, 0};
const float J_MAX[5] = {180, 175, 178, 175, 100};
const float HOME[5] = {90, 90, 90, 90, 50};
const uint32_t TICK_MS = 20;    // 50 Hz
const uint32_t TELE_MS = 300;

// ---------------- built-in demo: pick up the cube on the right, put it down on the left ----------------
// base, shoulder, elbow, wrist, gripper %, pause after the move (ms)
const float DEMO[][6] = {
    {90, 90, 90, 90, 50, 300},     // home
    {74, 38, 117, 25, 100, 200},   // above the cube
    {74, 24, 118, 39, 100, 200},   // down, jaws open
    {74, 24, 118, 39, 40, 400},    // grip
    {74, 38, 117, 25, 40, 100},    // lift
    {122, 36, 120, 24, 40, 100},   // swing to the left
    {122, 22, 121, 37, 40, 200},   // down
    {122, 22, 121, 37, 100, 300},  // let go
    {122, 36, 120, 24, 100, 100},  // up
    {90, 90, 90, 90, 50, 600},     // home
};
const int DEMO_N = sizeof(DEMO) / sizeof(DEMO[0]);

// ---------------- safety shapes (see poseSafe) ----------------
// Every moving part is wrapped in one or two capsules (round-ended bars) drawn in the arm's own plane:
// r = distance from the base axis along the arm, z = height. lat / latW = where the capsule sits sideways
// and its half width. Each capsule belongs to a link (0 upper arm, 1 forearm, 2 hand, 3 jaw A, 4 jaw B)
// and is given in that link's frame: u = along the link from its joint, n = across it.
// CAD/guard_shapes.py measures the 3D parts and writes this table.
// --- guard shapes (CAD/guard_shapes.py) ---
// link, u0, n0, u1, n1, radius, lat, half width
const float CAPS[][8] = {
    {0, 0.0, 0.00, 45.0, 0.00, 13.2, 2.5, 5.4},   // upper arm
    {0, 57.0, 0.00, 80.0, 0.00, 13.3, 0.9, 14.5},   // upper arm
    {1, 0.0, 0.00, 45.0, 0.00, 13.2, 17.4, 5.4},   // forearm
    {1, 57.0, 0.00, 80.0, 0.00, 13.3, 19.0, 14.5},   // forearm
    {2, 0.0, 0.00, 0.0, 0.00, 19.2, 1.1, 4.0},   // hand
    {2, 23.0, 1.50, 42.0, 1.50, 19.2, -4.8, 18.5},   // hand
    {3, 0.0, 0.00, 24.0, -4.85, 10.6, -16.2, 6.6},   // jaw A
    {3, 24.0, -5.60, 43.0, -5.60, 4.4, -16.2, 6.6},   // jaw A
    {4, 0.0, 0.00, 24.0, 4.85, 10.6, -16.2, 6.6},   // jaw B
    {4, 24.0, 5.60, 43.0, 5.60, 4.6, -16.2, 6.6},   // jaw B
};
const float TOWER_R = 20.3;     // tower + shoulder servo
const float TOWER_TOP = 112.8;
const float TOWER_LAT0 = 10.2;  // ... sideways
const float TOWER_LAT1 = 37.0;
// --- end guard shapes ---

// ============================================================================ state
const float DEG = PI / 180;
const int NCAP = sizeof(CAPS) / sizeof(CAPS[0]);
float cR0[NCAP], cZ0[NCAP], cR1[NCAP], cZ1[NCAP];
float la[5], ox[5], oz[5], ca[5], sa[5];

float cur[5] = {90, 90, 90, 90, 50};     // where each joint is now
float tgt[5] = {90, 90, 90, 90, 50};     // ... is heading
float from_[5], to_[5];                  // smooth move (home, play, demo)
int moveT = 0, moveN = 0;
int speedLvl = 5;
const char MANUAL = 'M', PLAY = 'P', DEMOING = 'D', TESTING = 'T';
char mode = MANUAL;
int seqIdx = 0;
uint32_t pauseMs = 0, holdTill = 0;
const int MAX_POSES = 30;
float poses[MAX_POSES][5];               // recorded poses (kept until power-off)
int nPoses = 0;
int testJ = 0, testPhase = 0;

// ============================================================================ helpers
float vmax() { return 0.4f + 0.3f * speedLvl; }          // degrees per tick (speed 5 = 95 deg/s)
float ease(float s) { return s * s * (3 - 2 * s); }
void beepOk() { beep(60, 2200); }
void beepErr() { beep(120, 400); }

float servoPulse(int i, float q) {
  float deg;
  if (i == 4) deg = 90 + DIR[4] * (q / 100 * GRIP_MAX - GRIP_MAX / 2);
  else deg = 90 + DIR[i] * (q - 90);
  return drv::angleUs(deg + TRIM[i]);
}

void writeServos() {
  float us[5];
  for (int i = 0; i < 5; i++) us[i] = servoPulse(i, cur[i]);
  drv::servosUs(us, 5);
}

// ---------------- safety: no part of the arm may hit the table, the base box or itself ----------------
bool segBox(float ax, float ay, float bx, float by, float x0, float x1, float y0, float y1) {
  float t0 = 0, t1 = 1;                          // does the segment a-b touch the box? (Liang-Barsky)
  const float p[4] = {ax - bx, bx - ax, ay - by, by - ay};
  const float d[4] = {ax - x0, x1 - ax, ay - y0, y1 - ay};
  for (int i = 0; i < 4; i++) {
    if (p[i] == 0) {
      if (d[i] < 0) return false;
      continue;
    }
    float t = d[i] / p[i];
    if (p[i] < 0) {
      if (t > t1) return false;
      if (t > t0) t0 = t;
    } else {
      if (t < t0) return false;
      if (t < t1) t1 = t;
    }
  }
  return true;
}

float ptSeg2(float px, float pz, float ax, float az, float bx, float bz) {
  float dx = bx - ax, dz = bz - az;
  float l2 = dx * dx + dz * dz;
  float t = l2 > 0 ? clampf(((px - ax) * dx + (pz - az) * dz) / l2, 0, 1) : 0;
  float ex = ax + t * dx - px, ez = az + t * dz - pz;
  return ex * ex + ez * ez;
}

float segSeg2(int a, int b) {                      // squared distance between two capsule centre lines
  float ux = cR1[a] - cR0[a], uz = cZ1[a] - cZ0[a], vx = cR1[b] - cR0[b], vz = cZ1[b] - cZ0[b];
  float d1 = vx * (cZ0[a] - cZ0[b]) - vz * (cR0[a] - cR0[b]);
  float d2 = vx * (cZ1[a] - cZ0[b]) - vz * (cR1[a] - cR0[b]);
  float d3 = ux * (cZ0[b] - cZ0[a]) - uz * (cR0[b] - cR0[a]);
  float d4 = ux * (cZ1[b] - cZ0[a]) - uz * (cR1[b] - cR0[a]);
  if (d1 * d2 < 0 && d3 * d4 < 0) return 0;      // they cross
  float m = ptSeg2(cR0[a], cZ0[a], cR0[b], cZ0[b], cR1[b], cZ1[b]);
  m = min(m, ptSeg2(cR1[a], cZ1[a], cR0[b], cZ0[b], cR1[b], cZ1[b]));
  m = min(m, ptSeg2(cR0[b], cZ0[b], cR0[a], cZ0[a], cR1[a], cZ1[a]));
  return min(m, ptSeg2(cR1[b], cZ1[b], cR0[a], cZ0[a], cR1[a], cZ1[a]));
}

void armShapes(const float* q) {
  la[0] = q[1] * DEG;                              // upper arm
  la[1] = (q[1] + q[2] - 180) * DEG;               // forearm
  la[2] = (q[1] + q[2] + q[3] - 270) * DEG;        // hand
  float jaw = q[4] / 100 * GRIP_MAX * DEG;
  la[3] = la[2] + jaw;                             // jaw A
  la[4] = la[2] - jaw;                             // jaw B
  for (int i = 0; i < 5; i++) {
    ca[i] = cosf(la[i]);
    sa[i] = sinf(la[i]);
  }
  ox[0] = 0;
  oz[0] = Z_SH;                                    // joints
  ox[1] = L1 * ca[0];
  oz[1] = Z_SH + L1 * sa[0];
  ox[2] = ox[1] + L2 * ca[1];
  oz[2] = oz[1] + L2 * sa[1];
  ox[3] = ox[2] + U5 * ca[2] - V5 * sa[2];
  oz[3] = oz[2] + U5 * sa[2] + V5 * ca[2];
  ox[4] = ox[2] + U5 * ca[2] + V5 * sa[2];
  oz[4] = oz[2] + U5 * sa[2] - V5 * ca[2];
  for (int k = 0; k < NCAP; k++) {
    const float* d = CAPS[k];
    int l = (int)d[0];
    cR0[k] = ox[l] + d[1] * ca[l] - d[2] * sa[l];
    cZ0[k] = oz[l] + d[1] * sa[l] + d[2] * ca[l];
    cR1[k] = ox[l] + d[3] * ca[l] - d[4] * sa[l];
    cZ1[k] = oz[l] + d[3] * sa[l] + d[4] * ca[l];
  }
}

bool poseSafe(const float* q) {
  for (int i = 0; i < 5; i++) if (q[i] < J_MIN[i] - 0.01f || q[i] > J_MAX[i] + 0.01f) return false;
  armShapes(q);
  float yaw = (q[0] - 90) * DEG;
  float cy = cosf(yaw), sy = sinf(yaw);
  for (int i = 0; i < NCAP; i++) {
    float rad = CAPS[i][5], lat = CAPS[i][6], latW = CAPS[i][7];
    float r0 = cR0[i], z0 = cZ0[i], r1 = cR1[i], z1 = cZ1[i];
    float m = rad + CLEAR;
    float zlo = min(z0, z1);
    if (zlo - rad < CLEAR) return false;                                              // table
    if (zlo < TT_TOP + m && segBox(r0, z0, r1, z1, -TT_R - m, TT_R + m, -1, TT_TOP + m)) return false;   // turntable
    if (zlo < TOWER_TOP + m && lat + latW > TOWER_LAT0 - CLEAR && lat - latW < TOWER_LAT1 + CLEAR &&
        segBox(r0, z0, r1, z1, -TOWER_R - m, TOWER_R + m, -1, TOWER_TOP + m)) return false;         // tower
    float zl = BOX_TOP + m;                                                           // base box: the low part,
    if (zlo < zl) {                                                                   // seen from above
      float t0 = 0, t1 = 1;
      if (z0 > zl) t0 = (zl - z0) / (z1 - z0);
      if (z1 > zl) t1 = (zl - z0) / (z1 - z0);
      float ra = r0 + t0 * (r1 - r0), rb = r0 + t1 * (r1 - r0);
      float mb = rad + latW + CLEAR;
      if (segBox(YAW_X + ra * cy - lat * sy, ra * sy + lat * cy, YAW_X + rb * cy - lat * sy, rb * sy + lat * cy,
                 BOX_X0 - mb, BOX_X1 + mb, -BOX_Y - mb, BOX_Y + mb)) return false;
    }
  }
  // the hand and the jaws must not fold onto the upper arm, the jaws not onto the forearm
  for (int i = 0; i < NCAP; i++) {
    int li = (int)CAPS[i][0];
    if (li < 2) continue;
    for (int j = 0; j < NCAP; j++) {
      int lj = (int)CAPS[j][0];
      if (lj > 1 || (lj == 1 && li == 2)) continue;
      if (fabsf(CAPS[i][6] - CAPS[j][6]) >= CAPS[i][7] + CAPS[j][7] + CLEAR) continue;   // side by side: they pass
      float d = CAPS[i][5] + CAPS[j][5] + CLEAR;
      if (segSeg2(i, j) < d * d) return false;
    }
  }
  return true;
}

// ---------------- recorded poses (in RAM: lost at power-off) ----------------
void recordPose() {
  if (nPoses >= MAX_POSES) {
    beepErr();
    return;
  }
  for (int i = 0; i < 5; i++) poses[nPoses][i] = roundf(cur[i]);
  nPoses++;
  beep(60, 2600);
}

void clearPoses() {
  nPoses = 0;
  beep(200, 1200);
}

// ---------------- motion ----------------
void stopAll() {
  mode = MANUAL;
  moveN = 0;
  for (int i = 0; i < 5; i++) tgt[i] = cur[i];
}

void startMove(const float* goal) {                // smooth, all joints arrive together
  float big = 0;
  for (int i = 0; i < 5; i++) {
    from_[i] = cur[i];
    to_[i] = clampf(goal[i], J_MIN[i], J_MAX[i]);
    float d = fabsf(to_[i] - from_[i]) * (i == 4 ? 0.4f : 1.0f);
    if (d > big) big = d;
    tgt[i] = to_[i];
  }
  moveN = (int)floorf(big / vmax() * 1.5f) + 1;
  moveT = 0;
}

void setJoint(int i, float v) {                    // a slider moved
  if (mode != MANUAL) stopAll();
  moveN = 0;
  float t[5];
  for (int k = 0; k < 5; k++) t[k] = tgt[k];
  t[i] = clampf(v, J_MIN[i], J_MAX[i]);
  if (poseSafe(t)) tgt[i] = t[i];
  else beepErr();
}

void goHome() {
  stopAll();
  startMove(HOME);
}

void nextStep() {                                  // play / demo
  float q[5];
  if (mode == DEMOING) {
    if (seqIdx >= DEMO_N) seqIdx = 0;
    for (int i = 0; i < 5; i++) q[i] = DEMO[seqIdx][i];
    pauseMs = DEMO[seqIdx][5];
  } else {
    if (seqIdx >= nPoses) seqIdx = 0;
    for (int i = 0; i < 5; i++) q[i] = poses[seqIdx][i];
    pauseMs = 300;
  }
  seqIdx++;
  startMove(q);
}

void startPlay() {
  stopAll();
  if (nPoses == 0) {
    beepErr();
    return;
  }
  mode = PLAY;
  seqIdx = 0;
  beep(80, 2600);
  nextStep();
}

void startDemo() {
  stopAll();
  mode = DEMOING;
  seqIdx = 0;
  beep(80, 2600);
  nextStep();
}

void startTest() {
  stopAll();
  startMove(HOME);
  mode = TESTING;
  testJ = 0;
  testPhase = 0;
}

void testStep() {
  float q[5];
  for (int i = 0; i < 5; i++) q[i] = HOME[i];
  if (testPhase == 0) {
    beep(60, 1800 + 200 * testJ);
    q[testJ] += (testJ == 4 ? 40 : 20);
    testPhase = 1;
  } else {
    testPhase = 0;
    testJ++;
    if (testJ >= 5) {
      mode = MANUAL;
      beep(60, 2200);
    }
  }
  startMove(q);
  pauseMs = 500;
}

void tick(uint32_t now) {
  float next[5];
  if (moveN > 0) {                                 // smooth move
    moveT++;
    float s = ease((float)moveT / moveN);
    for (int i = 0; i < 5; i++) next[i] = from_[i] + (to_[i] - from_[i]) * s;
    if (moveT >= moveN) {
      moveN = 0;
      holdTill = now + pauseMs;
      pauseMs = 0;
    }
  } else {
    if (mode != MANUAL && now >= holdTill) {
      if (mode == TESTING) testStep();
      else nextStep();
      return;
    }
    float m = vmax();
    for (int i = 0; i < 5; i++) {
      float step = m * (i == 4 ? 2.5f : 1.0f);
      next[i] = cur[i] + clampf(tgt[i] - cur[i], -step, step);
    }
  }
  bool moved = false;
  for (int i = 0; i < 5; i++) if (next[i] != cur[i]) moved = true;
  if (!moved) return;
  if (!poseSafe(next) && poseSafe(cur)) {          // never move into the table, the base or itself
    beepErr();
    stopAll();
    return;
  }
  for (int i = 0; i < 5; i++) cur[i] = next[i];
  writeServos();
}

// ---------------- commands ----------------
void handle(char c) {
  if (c == 'H') goHome();
  else if (c == 'O') setJoint(4, 100);
  else if (c == 'C') setJoint(4, 0);
  else if (c == 'R') recordPose();
  else if (c == 'P') {
    if (mode == PLAY) stopAll();
    else startPlay();
  } else if (c == 'X') stopAll();
  else if (c == 'Z') clearPoses();
  else if (c == 'D') {
    if (mode == DEMOING) stopAll();
    else startDemo();
  } else if (c == 'T') startTest();
  else if (c == 'K') {                             // servos to the middle (gripper half open)
    stopAll();
    startMove(HOME);
  } else if (c == '#') beep(40, 2600);             // the app says hello
}

void numberCmd(char c, int v) {
  if (c == 'b') setJoint(0, v);
  else if (c == 's') setJoint(1, v);
  else if (c == 'e') setJoint(2, v);
  else if (c == 'w') setJoint(3, v);
  else if (c == 'g') setJoint(4, v);
  else if (c == 'v') speedLvl = clampi(v, 1, 9);
}

// A line from the phone: "b120", "H", "v7" ... (a number command takes the digits that follow it)
void handleLine(const String& s) {
  char numCmd = 0;
  int num = 0;
  bool haveNum = false;
  for (unsigned k = 0; k <= s.length(); k++) {
    char c = k < s.length() ? s[k] : '\n';
    if (numCmd) {
      if (c >= '0' && c <= '9') {
        num = min(num * 10 + (c - '0'), 999);
        haveNum = true;
        continue;
      }
      if (haveNum) numberCmd(numCmd, num);
      numCmd = 0;
      num = 0;
      haveNum = false;
    }
    if (c == 'b' || c == 's' || c == 'e' || c == 'w' || c == 'g' || c == 'v') numCmd = c;
    else if (c != '\n' && c != '\r' && c != ' ') handle(c);
  }
}

void telemetry() {
  String s = "T";
  for (int i = 0; i < 5; i++) s += "," + String((int)lroundf(tgt[i]));
  s += "," + String(nPoses) + "," + String(mode);
  phone::send(s);
}

// ---------------- status LED (the ESP32 has no display) ----------------
void face() {
  if (mode == DEMOING || mode == PLAY || mode == TESTING) showFace(FACE_BUSY);
  else if (phone::connected) showFace(FACE_READY);
  else showFace(FACE_ASLEEP);
}

// ============================================================================ start
void setup() {
  nafsanBegin();
  writeServos();                                   // all 5 at home, one write
  phone::start("ARM", nullptr, handleLine, "X");   // link lost: freeze ("X")
  chirps({2200, 2600}, 60, 60);
}

// the 50 Hz motion loop; telemetry and the status LED 3 x per second
uint32_t nextTick = 0, lastTele = 0;
void loop() {
  nafsanPoll();
  uint32_t now = millis();
  if ((int32_t)(now - nextTick) >= 0) {
    nextTick += TICK_MS;
    if ((int32_t)(now - nextTick) > 100) nextTick = now + TICK_MS;
    tick(now);
  }
  if (now - lastTele >= TELE_MS) {
    lastTele = now;
    if (phone::connected) telemetry();
    face();
  }
}
