/*
 * ARM Controller - OpenRB-150                         (versi 2026-10-21, sinkron pasangan servo)
 * 7 Dynamixel XL430-W250-T:
 *   ID 1 = base/pan
 *   ID 3 = shoulder_R (primary)   ID 2 = shoulder_L (mirrored follower)
 *   ID 4 = elbow_R    (primary)   ID 5 = elbow_L    (mirrored follower)
 *   ID 6 = wrist
 *   ID 7 = gripper
 * + Stepper motor lift (TMC2209)
 * micro-ROS via USB Serial
 * (Servo kamera pan/tilt TIDAK di sini: dikendalikan ESP32 lewat esp32_servo_bridge.)
 *
 * Subscribe : /arm/joint_command  (sensor_msgs/JointState)
 *   → name="pan/shoulder/elbow/wrist/gripper_joint"  position = target rad
 *   → name="lift_joint"  position: >0=naik, <0=turun, 0=stop
 *   → name="lift_home"   turun sampai limit switch bawah
 *   → name="arm_reboot"  reboot servo yang error (overload dll), selaraskan ulang
 *                        pasangannya, torsi lagi menahan posisi sekarang (tombol Restart Arm)
 * Publish   : /joint_states  (sensor_msgs/JointState) @ 5Hz, 5 joint (posisi servo primer)
 *               effort[i]   = Hardware Error Status: primer | follower (format firmware lama,
 *                             dibaca web_gateway: 32 = Overload, 4 = Overheating, 1 = Input Voltage)
 *               velocity[i] = 1 bila torsi servo primer & follower aktif, 0 bila mati
 *             /lift/steps   (std_msgs/Int32)        @ 20Hz, step dari limit switch bawah
 *             Diagnostik pasangan servo ikut di /joint_states sebagai entri tambahan
 *             (library micro-ROS SAMD21 = colcon_verylowmem: MAKS 2 publisher dan
 *             pesan ~<512 B, jadi tidak bisa topik sendiri / data semua servo):
 *               "d3","d2" (shoulder), "d4","d5" (elbow): position = Present Load
 *                 (% dari maks, bertanda dalam frame servo), velocity = tegangan (V)
 *               "tc": position = suhu ID3, velocity = suhu ID2 (degC)
 *               effort entri ini selalu 0 (web_gateway membaca effort sebagai error).
 *
 * Perbaikan 2026-10-21 -- shoulder "nggak kuat": LED overload ID 2 & 3 berkedip
 * BERGANTIAN = dua servo saling melawan (titik nol SERVO_CENTER tidak sama persis
 * secara mekanis), bukan karena beban. Solusi:
 *   1. align_pairs(): saat boot SEMUA servo masih lemas (torque off), jadi kedua
 *      servo satu pasangan pasti berada di sudut fisik yang sama (dikunci
 *      sambungan mekanis; encoder X-series ada di poros output, backlash gigi
 *      tidak berpengaruh). Titik nol follower dihitung ulang dari pembacaan itu
 *      -> kedua servo menuju sudut fisik yang SAMA, tidak ada tarik-menarik.
 *      Lalu kedua servo ON di posisinya sekarang dan bergerak ke nol BERSAMA
 *      (tidak ada satu servo yang mengangkat lengan sendirian).
 *   2. Pasangan HANYA gain P yang sama (gain I = 0). Karena titik nol sudah selaras,
 *      galat posisi kedua servo identik -> torsi terbagi rata. Gain I pada DUA servo
 *      yang terkunci mekanis justru saling melawan: selisih 0,4 deg terintegrasi ke
 *      arah berlawanan sampai keduanya overload (terbukti 2026-10-21, LED bergantian).
 *      Sisa melorot dikoreksi arm_ik_node (target kedua servo dinaikkan bersama).
 *   3. Diagnostik error & status torsi pasangan di /joint_states (lihat di atas).
 *
 * Wiring stepper (TMC2209):
 *   D6→DIR  D7→STEP  D9→EN(active LOW, sekarang di-bypass ke GND langsung)
 *   D3→limit BAWAH (satu-satunya switch, LOW saat tertekan). TIDAK ada switch atas:
 *   batas atas = LIFT_STEPS_MAX step setelah homing (batas software).
 *   (Dibaca ulang 2026-10-21 dari disassembly firmware lama yang terbukti benar;
 *    komentar lama "D3 atas, D5 bawah" salah -> lift menembus limit bawah.)
 * Lift menolak NAIK sebelum di-home (turun ke switch bawah, step = 0).
 */

#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/joint_state.h>
#include <std_msgs/msg/int32.h>
#include <Dynamixel2Arduino.h>

// ================= DYNAMIXEL CONFIG =================
#define DXL_SERIAL   Serial1
#define DXL_DIR_PIN  -1
#define DXL_BAUD     57600

// 7 servo fisik
// Kolom: [pan]  [shld_R]  [shld_L]  [elbow_R]  [elbow_L]  [wrist]  [gripper]
const uint8_t NUM_SERVOS = 7;
const uint8_t SERVO_IDS[NUM_SERVOS]    = {1,       3,       2,       4,       5,       6,       7};
const float   SERVO_CENTER[NUM_SERVOS] = {196.7f,  179.6f,  180.3f,  180.0f,  180.0f,  180.0f,  221.3f};
const float   SERVO_SIGN[NUM_SERVOS]   = {1.0f,    1.0f,   -1.0f,   -1.0f,    1.0f,    1.0f,    1.0f};
// Titik nol yang dipakai saat jalan (follower dikoreksi align_pairs()).
float servo_center[NUM_SERVOS];

// 5 logical joints (yang dikontrol ROS)
const uint8_t NUM_JOINTS = 5;
const char* JOINT_NAMES[NUM_JOINTS] = {
  "pan_joint", "shoulder_joint", "elbow_joint", "wrist_joint", "gripper_joint"
};
// Batas hard-stop terukur 2026-10-05 (sama dengan URDF & arm_tcp_client Jetson).
const float JOINT_MIN[NUM_JOINTS] = {-0.49f, -1.79f, -0.08f, -1.87f, 0.0f};
const float JOINT_MAX[NUM_JOINTS] = { 0.53f,  0.35f,  3.30f,  1.87f, 1.396f};

// Index ke SERVO_IDS[] untuk servo primer dan pasangan (0xFF = tidak ada pasangan)
const uint8_t JOINT_PRIMARY[NUM_JOINTS] = {0, 1, 3, 5, 6};
const uint8_t JOINT_PAIRED[NUM_JOINTS]  = {0xFF, 2, 4, 0xFF, 0xFF};

const uint32_t PROF_VEL   = 50;
const uint32_t PROF_ACCEL = 20;
// Gain I posisi servo berpasangan: HARUS 0 (lihat catatan 2 di atas).
const uint16_t PAIR_I_GAIN = 0;
// Koreksi titik nol follower dianggap tidak masuk akal di atas ini (mekanik longgar
// / baut lepas) -> pakai SERVO_CENTER bawaan dan laporkan lewat effort.
const float MAX_ALIGN_DEG = 15.0f;

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

// ================= STEPPER CONFIG =================
#define STEP_DIR_PIN      6
#define STEP_STEP_PIN     7
#define STEP_EN_PIN       9
#define LIMIT_BOT_PIN     3
#define LIMIT_TRIGGERED   LOW
#define STEP_INTERVAL_US  500
// Batas atas software: travel ~22.7 cm @ 1846 step/cm (sama dengan firmware lama).
#define LIFT_STEPS_MAX    35907
// Pengaman: lift berhenti sendiri bila satu perintah arah jalan > 25 s
// (travel penuh 23 cm @ ~1.1 cm/s ~= 21 s).
#define LIFT_MAX_RUN_MS   25000UL

volatile int8_t  lift_dir   = 0;
volatile int32_t lift_steps = 0;
volatile bool    lift_homed = false;
uint32_t lift_start_ms = 0;

// ================= micro-ROS =================
enum AgentState { WAITING_AGENT, AGENT_CONNECTED, AGENT_DISCONNECTED };
AgentState agent_state = WAITING_AGENT;

rcl_node_t         node;
rcl_allocator_t    allocator;
rclc_support_t     support;
rclc_executor_t    executor;
rcl_timer_t        timer_pub;
rcl_timer_t        timer_lift;
rcl_subscription_t sub_cmd;
rcl_publisher_t    pub_state;
rcl_publisher_t    pub_lift;

sensor_msgs__msg__JointState msg_cmd, msg_state;
std_msgs__msg__Int32 msg_lift;
// /joint_states: 5 sendi + d3,d2,d4,d5 (indeks servo 1..4) + tc. Total ~416 B serialized.
const uint8_t NUM_DIAG  = 4;
const uint8_t NUM_STATE = NUM_JOINTS + NUM_DIAG + 1;
#define DIAG_BASE  NUM_JOINTS
#define TEMP_IDX   (NUM_JOINTS + NUM_DIAG)

const uint8_t CMD_CAPACITY = NUM_JOINTS + 3;   // + lift_joint + cadangan

static rosidl_runtime_c__String state_name_arr[NUM_STATE];
static char   state_name_buf[NUM_STATE][24];
static double state_pos[NUM_STATE], state_vel[NUM_STATE], state_eff[NUM_STATE];

static rosidl_runtime_c__String cmd_name_arr[CMD_CAPACITY];
static char   cmd_name_buf[CMD_CAPACITY][24];
static double cmd_pos_buf[CMD_CAPACITY];
static double cmd_vel_buf[CMD_CAPACITY];

#define RCSOFTCHECK(fn) { rcl_ret_t rc = (fn); (void)rc; }

// ================= HELPERS =================
inline int32_t rad_to_dxl(float rad, float center_deg, float sign) {
  return (int32_t)(center_deg*(4096.0f/360.0f) + rad*sign*(4096.0f/(2.0f*PI)));
}
inline float dxl_to_rad(int32_t pos, float center_deg, float sign) {
  return (pos - center_deg*(4096.0f/360.0f)) * (2.0f*PI/4096.0f) * sign;
}

// ================= STEPPER =================
inline void set_lift_dir(int8_t dir) {
  if (dir > 0 && !lift_homed) dir = 0;                 // naik ditolak sebelum homing
  if (dir != 0 && dir != lift_dir) lift_start_ms = millis();
  lift_dir = dir;
}

// Berhenti di switch bawah (sekaligus homing) / batas atas software.
inline void check_lift_limits() {
  if (lift_dir < 0 && digitalRead(LIMIT_BOT_PIN) == LIMIT_TRIGGERED) {
    lift_dir = 0; lift_steps = 0; lift_homed = true;
  }
  if (lift_dir > 0 && (!lift_homed || lift_steps >= LIFT_STEPS_MAX)) lift_dir = 0;
}

inline void stepper_tick() {
  // LED berkedip cepat = stepper aktif (konfirmasi firmware menerima lift command)
  if (lift_dir != 0) {
    static uint32_t last_blink_us = 0;
    uint32_t t = micros();
    if (t - last_blink_us > 100000) { // kedip tiap 100ms
      last_blink_us = t;
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    }
  }
  if (lift_dir == 0) return;
  if (millis() - lift_start_ms > LIFT_MAX_RUN_MS) { lift_dir = 0; return; }
  static uint32_t last_us = 0;
  uint32_t now = micros();
  if (now - last_us < STEP_INTERVAL_US) return;
  last_us = now;
  check_lift_limits();
  if (lift_dir == 0) return;
  // HIGH/LOW dibalik dari mapping "intuitif" (lift_dir>0=naik) -- pengkabelan
  // coil stepper fisik ternyata bikin arah putarnya kebalik dari asumsi awal
  // (dikonfirmasi lewat tes real: command naik -> fisik turun, dan sebaliknya).
  digitalWrite(STEP_DIR_PIN, lift_dir > 0 ? LOW : HIGH);
  digitalWrite(STEP_STEP_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(STEP_STEP_PIN, LOW);
  lift_steps += lift_dir;
}

// ================= PASANGAN SERVO =================
// Konfigurasi satu servo (torque harus OFF): mode, profil, gain.
void configure_servo(uint8_t i) {
  // Gripper pakai extended position (raw bisa > 4095), servo lain mode 3
  uint8_t op_mode = (i == 6) ? OP_EXTENDED_POSITION : OP_POSITION;
  dxl.setOperatingMode(SERVO_IDS[i], op_mode);
  dxl.writeControlTableItem(PROFILE_VELOCITY,     SERVO_IDS[i], PROF_VEL);
  dxl.writeControlTableItem(PROFILE_ACCELERATION, SERVO_IDS[i], PROF_ACCEL);
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    if (JOINT_PRIMARY[j] == i || JOINT_PAIRED[j] == i) {
      dxl.writeControlTableItem(POSITION_I_GAIN, SERVO_IDS[i], PAIR_I_GAIN);
    }
  }
}

// Hitung ulang titik nol follower dari posisinya yang ditentukan sambungan mekanis.
// Prasyarat: primer & follower torque OFF (lemas), lengan diam.
void align_pairs() {
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    if (JOINT_PAIRED[j] == 0xFF) continue;
    if (dxl.readControlTableItem(TORQUE_ENABLE, SERVO_IDS[JOINT_PRIMARY[j]]) ||
        dxl.readControlTableItem(TORQUE_ENABLE, SERVO_IDS[JOINT_PAIRED[j]])) continue;
    uint8_t pa = JOINT_PRIMARY[j], pb = JOINT_PAIRED[j];
    int32_t raw_a = dxl.getPresentPosition(SERVO_IDS[pa], UNIT_RAW);
    int32_t raw_b = dxl.getPresentPosition(SERVO_IDS[pb], UNIT_RAW);
    float q = dxl_to_rad(raw_a, servo_center[pa], SERVO_SIGN[pa]);
    // raw_b = center_b*4096/360 + q*sign_b*4096/(2pi)  ->  center_b
    float center_b = (raw_b - q * SERVO_SIGN[pb] * (4096.0f/(2.0f*PI))) * (360.0f/4096.0f);
    if (fabsf(center_b - SERVO_CENTER[pb]) <= MAX_ALIGN_DEG) servo_center[pb] = center_b;
  }
}

// Tombol Restart Arm: reboot servo yang error. Pasangan yang terdampak dimatikan
// dua-duanya (lengan sudah jatuh karena overload), diselaraskan ulang selagi lemas,
// lalu torsi lagi tepat di posisi sekarang -- tanpa sentakan, tanpa kembali ke nol.
void arm_reboot() {
  bool rebooted[NUM_SERVOS] = {false};
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (dxl.readControlTableItem(HARDWARE_ERROR_STATUS, SERVO_IDS[i]) != 0) {
      dxl.reboot(SERVO_IDS[i]);
      rebooted[i] = true;
    }
  }
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    if (JOINT_PAIRED[j] == 0xFF) continue;
    uint8_t pa = JOINT_PRIMARY[j], pb = JOINT_PAIRED[j];
    if (rebooted[pa] || rebooted[pb]) { rebooted[pa] = rebooted[pb] = true; }
  }
  delay(600);                                          // servo selesai boot
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (!rebooted[i]) continue;
    dxl.torqueOff(SERVO_IDS[i]);
    configure_servo(i);
  }
  delay(200);
  align_pairs();                                       // hanya pasangan yang lemas
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    if (!rebooted[i]) continue;
    dxl.setGoalPosition(SERVO_IDS[i], dxl.getPresentPosition(SERVO_IDS[i], UNIT_RAW), UNIT_RAW);
    dxl.torqueOn(SERVO_IDS[i]);
  }
}

void set_joint_goal(uint8_t j, float rad) {
  float clamped = constrain(rad, JOINT_MIN[j], JOINT_MAX[j]);
  uint8_t pa = JOINT_PRIMARY[j];
  dxl.setGoalPosition(SERVO_IDS[pa], rad_to_dxl(clamped, servo_center[pa], SERVO_SIGN[pa]), UNIT_RAW);
  if (JOINT_PAIRED[j] != 0xFF) {
    uint8_t pb = JOINT_PAIRED[j];
    dxl.setGoalPosition(SERVO_IDS[pb], rad_to_dxl(clamped, servo_center[pb], SERVO_SIGN[pb]), UNIT_RAW);
  }
}

// ================= CALLBACKS =================
void cb_joint_cmd(const void* msgin) {
  const sensor_msgs__msg__JointState* msg = (const sensor_msgs__msg__JointState*)msgin;
  for (size_t i = 0; i < msg->name.size; i++) {
    const char* name = msg->name.data[i].data;

    if (strncmp(name, "lift_joint", 23) == 0) {
      float p = (msg->position.size > i) ? (float)msg->position.data[i] : 0.0f;
      set_lift_dir((p > 0.01f) ? 1 : (p < -0.01f) ? -1 : 0);
      continue;
    }
    if (strncmp(name, "arm_reboot", 23) == 0) {
      lift_dir = 0;
      arm_reboot();
      continue;
    }
    if (strncmp(name, "lift_home", 23) == 0) {   // turun sampai limit bawah (step = 0)
      set_lift_dir(-1);
      continue;
    }
    if (msg->position.size <= i) continue;

    for (uint8_t j = 0; j < NUM_JOINTS; j++) {
      if (strncmp(name, JOINT_NAMES[j], 23) == 0) {
        set_joint_goal(j, (float)msg->position.data[i]);
        break;
      }
    }
  }
}

void cb_publish_state(rcl_timer_t* timer, int64_t) {
  if (!timer) return;
  // Diagnostik pasangan dibaca bergiliran satu sendi per siklus supaya bus tidak
  // memblok stepper terlalu lama (posisi primer tetap dibaca semua tiap siklus).
  static uint8_t diag = 0;
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    uint8_t pa = JOINT_PRIMARY[i];
    int32_t raw_a = dxl.getPresentPosition(SERVO_IDS[pa], UNIT_RAW);
    state_pos[i] = dxl_to_rad(raw_a, servo_center[pa], SERVO_SIGN[pa]);
    if (i != diag) continue;
    uint32_t err = dxl.readControlTableItem(HARDWARE_ERROR_STATUS, SERVO_IDS[pa]) & 0xFF;
    bool torque = dxl.readControlTableItem(TORQUE_ENABLE, SERVO_IDS[pa]) != 0;
    if (JOINT_PAIRED[i] != 0xFF) {
      uint8_t pb = JOINT_PAIRED[i];
      err |= dxl.readControlTableItem(HARDWARE_ERROR_STATUS, SERVO_IDS[pb]) & 0xFF;
      torque = torque && dxl.readControlTableItem(TORQUE_ENABLE, SERVO_IDS[pb]) != 0;
    }
    state_eff[i] = (double)err;
    state_vel[i] = torque ? 1.0 : 0.0;
  }
  diag = (diag + 1) % NUM_JOINTS;
  update_diag();
  RCSOFTCHECK(rcl_publish(&pub_state, &msg_state, NULL));
}

inline void state_pos_temp(uint8_t k) {          // k=0 -> ID3, k=1 -> ID2
  double t = dxl.readControlTableItem(PRESENT_TEMPERATURE, SERVO_IDS[k + 1]);
  if (k == 0) state_pos[TEMP_IDX] = t; else state_vel[TEMP_IDX] = t;
}

inline double read_load(uint8_t i) {
  return (int16_t)(dxl.readControlTableItem(PRESENT_LOAD, SERVO_IDS[i]) & 0xFFFF) * 0.1;
}

void update_diag() {
  static uint8_t rr = 0;
  // Beban 4 servo pasangan tiap siklus; tegangan & suhu bergiliran (bus tidak lama terblok).
  for (uint8_t k = 0; k < NUM_DIAG; k++) state_pos[DIAG_BASE + k] = read_load(k + 1);
  state_vel[DIAG_BASE + rr] = dxl.readControlTableItem(PRESENT_INPUT_VOLTAGE, SERVO_IDS[rr + 1]) * 0.1;
  if (rr < 2) state_pos_temp(rr);
  rr = (rr + 1) % NUM_DIAG;
}

void cb_publish_lift(rcl_timer_t* timer, int64_t) {
  if (!timer) return;
  msg_lift.data = lift_steps;
  RCSOFTCHECK(rcl_publish(&pub_lift, &msg_lift, NULL));
}

// ================= INIT =================
void init_msgs() {
  msg_state.name.data = state_name_arr; msg_state.name.size = msg_state.name.capacity = NUM_STATE;
  for (uint8_t i = 0; i < NUM_STATE; i++) {
    if (i < NUM_JOINTS) {
      strncpy(state_name_buf[i], JOINT_NAMES[i], 23); state_name_buf[i][23] = '\0';
    } else if (i < TEMP_IDX) {
      snprintf(state_name_buf[i], 24, "d%u", SERVO_IDS[i - DIAG_BASE + 1]);
    } else {
      strcpy(state_name_buf[i], "tc");
    }
    state_name_arr[i] = {state_name_buf[i], strlen(state_name_buf[i]), 24};
    state_pos[i] = state_vel[i] = state_eff[i] = 0.0;
  }
  msg_state.position = {state_pos, NUM_STATE, NUM_STATE};
  msg_state.velocity = {state_vel, NUM_STATE, NUM_STATE};
  msg_state.effort   = {state_eff, NUM_STATE, NUM_STATE};

  msg_cmd.name.data = cmd_name_arr; msg_cmd.name.size = 0; msg_cmd.name.capacity = CMD_CAPACITY;
  msg_cmd.position  = {cmd_pos_buf, 0, CMD_CAPACITY};
  msg_cmd.velocity  = {cmd_vel_buf, 0, CMD_CAPACITY};
  msg_cmd.effort    = {NULL, 0, 0};
  for (uint8_t i = 0; i < CMD_CAPACITY; i++) cmd_name_arr[i] = {cmd_name_buf[i], 0, 24};
}

bool create_entities() {
  allocator = rcl_get_default_allocator();
  if (RCL_RET_OK != rclc_support_init(&support, 0, NULL, &allocator)) return false;
  if (RCL_RET_OK != rclc_node_init_default(&node, "arm_controller", "", &support)) return false;
  if (RCL_RET_OK != rclc_publisher_init_default(&pub_state, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "/joint_states")) return false;
  if (RCL_RET_OK != rclc_publisher_init_default(&pub_lift, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/lift/steps")) return false;
  if (RCL_RET_OK != rclc_subscription_init_default(&sub_cmd, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "/arm/joint_command")) return false;
  if (RCL_RET_OK != rclc_timer_init_default(&timer_pub, &support, RCL_MS_TO_NS(200), cb_publish_state)) return false;
  if (RCL_RET_OK != rclc_timer_init_default(&timer_lift, &support, RCL_MS_TO_NS(50), cb_publish_lift)) return false;
  if (RCL_RET_OK != rclc_executor_init(&executor, &support.context, 3, &allocator)) return false;
  if (RCL_RET_OK != rclc_executor_add_timer(&executor, &timer_pub)) return false;
  if (RCL_RET_OK != rclc_executor_add_timer(&executor, &timer_lift)) return false;
  if (RCL_RET_OK != rclc_executor_add_subscription(&executor, &sub_cmd, &msg_cmd, &cb_joint_cmd, ON_NEW_DATA)) return false;
  return true;
}

void destroy_entities() {
  rmw_context_t* rmw_context = rcl_context_get_rmw_context(&support.context);
  (void) rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  rcl_publisher_fini(&pub_state, &node);
  rcl_publisher_fini(&pub_lift, &node);
  rcl_subscription_fini(&sub_cmd, &node);
  rcl_timer_fini(&timer_pub);
  rcl_timer_fini(&timer_lift);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

// ============================================================
//                          SETUP
// ============================================================
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  pinMode(STEP_DIR_PIN,  OUTPUT);
  pinMode(STEP_STEP_PIN, OUTPUT);
  pinMode(STEP_EN_PIN,   OUTPUT);
  digitalWrite(STEP_EN_PIN, LOW);
  pinMode(LIMIT_BOT_PIN, INPUT_PULLUP);

  pinMode(BDPIN_DXL_PWR_EN, OUTPUT);
  digitalWrite(BDPIN_DXL_PWR_EN, HIGH);
  delay(100);

  dxl.begin(DXL_BAUD);
  dxl.setPortProtocolVersion(2.0f);
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    servo_center[i] = SERVO_CENTER[i];
    // Reboot membersihkan Hardware Error yang ter-latch (mis. overload sesi lalu).
    if (dxl.readControlTableItem(HARDWARE_ERROR_STATUS, SERVO_IDS[i]) != 0) {
      dxl.reboot(SERVO_IDS[i]);
      delay(500);
    }
    dxl.torqueOff(SERVO_IDS[i]);
    configure_servo(i);
  }
  delay(200);
  align_pairs();                       // semua masih lemas
  // ON tepat di posisi sekarang (tanpa sentakan), lalu ke nol bersama-sama.
  for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    dxl.setGoalPosition(SERVO_IDS[i], dxl.getPresentPosition(SERVO_IDS[i], UNIT_RAW), UNIT_RAW);
    dxl.torqueOn(SERVO_IDS[i]);
  }
  // Pose boot = Home dashboard (ARM_HOME_SHOULDER): siku terlipat, gripper mendatar
  // (wrist = shoulder + elbow - pi/2 - 0.093). Sudut shoulder beban-nol belum final.
  const float HOME_SHOULDER = 0.2049f;   // +11,74 deg: home dipilih user (tuning manual 2026-10-27)
  const float home[NUM_JOINTS] = {0.0f, HOME_SHOULDER, 0.0f, HOME_SHOULDER - PI / 2.0f - 0.093f, 0.0f};
  for (uint8_t j = 0; j < NUM_JOINTS; j++) set_joint_goal(j, home[j]);

  set_microros_transports();
  init_msgs();
  agent_state = WAITING_AGENT;
}

// ============================================================
//                          LOOP
// ============================================================
void loop() {
  // ── LIMIT SWITCH: cek selalu ───────────────────────────────
  check_lift_limits();

  // ── STEPPER: prioritas tertinggi ───────────────────────────
  stepper_tick();

  // ── ROS: background setiap 5ms ────────────────────────────
  static uint32_t last_ros_us = 0;
  uint32_t now_us = micros();
  if (now_us - last_ros_us < 5000) return;
  last_ros_us = now_us;

  static uint32_t last_blink = 0;
  static uint32_t last_ping  = 0;

  switch (agent_state) {

    case WAITING_AGENT:
      if (millis() - last_blink > 500) {
        last_blink = millis();
        digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
      }
      if (millis() - last_ping > 500) {
        last_ping = millis();
        if (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) {
          if (create_entities()) {
            agent_state = AGENT_CONNECTED;
            digitalWrite(LED_BUILTIN, HIGH);
          }
        }
      }
      break;

    case AGENT_CONNECTED:
      RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(0)));
      if (millis() - last_ping > 1000) {
        last_ping = millis();
        if (RMW_RET_OK != rmw_uros_ping_agent(200, 1)) {
          agent_state = AGENT_DISCONNECTED;
          destroy_entities();
          lift_dir = 0;
          digitalWrite(LED_BUILTIN, LOW);
        }
      }
      break;

    case AGENT_DISCONNECTED:
      agent_state = WAITING_AGENT;
      break;
  }
}
