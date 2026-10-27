// esp32_jack_firmware.ino (v2) - limo2 screw-jack lift: ESP32 + BTS7960 (IBT-2) + Johnson DC motor.
// EXPERIMENTAL, 2026-10-06. The Jetson/laptop sends text lines over USB serial (115200 8N1);
// the ESP32 does the PWM, the timing and the safety limits itself, so a hung or
// disconnected host can never leave the motor running.
//
// ---------------- WIRING ----------------
//   BTS7960 pin   ->  ESP32
//   RPWM          ->  GPIO18 (D18)  (PWM, CW  = jack UP)
//   LPWM          ->  GPIO19 (D19)  (PWM, CCW = jack DOWN)
//   R_EN          ->  GPIO2  (D2)   (enable; pulled LOW at boot -> driver off while booting)
//   L_EN          ->  GPIO4  (D4)   (enable; pulled LOW at boot -> driver off while booting)
//   R_IS, L_IS    ->  not connected (current sense; optional later on GPIO34/35)
//   VCC           ->  ESP32 3V3  (logic supply = ESP32 logic level, no level shifter)
//   GND           ->  ESP32 GND  (COMMON GROUND - required)
//   B+ / B-       ->  motor supply (e.g. 12 V) through a fuse. NOT from the ESP32.
//   M+ / M-       ->  Johnson motor. If CW turns the wrong way, swap M+/M- (or use --invert on the host).
//   ESP32 USB     ->  host (power + serial)
// Pins (user choice D2/D4/D18/D19): enables on GPIO2/4 because both are pulled low during
// reset/boot, so the bridge stays disabled until setup() runs. GPIO2 also drives the on-board
// LED on most DevKits: LED on = driver enabled. If upload fails ("wrong boot mode"), unplug the
// D2 wire or hold BOOT while uploading.
//
// ---------------- PROTOCOL (one line per command, '\n' terminated, case-insensitive) --------
//   PING                     -> PONG
//   CW  <ms> [duty%]         -> OK CW <ms> <duty>   ... later: DONE CW    (RPWM side)
//   CCW <ms> [duty%]         -> OK CCW <ms> <duty>  ... later: DONE CCW   (LPWM side)
//   UP / DOWN                   aliases of CW / CCW
//        <ms> = 0           -> run until STOP (still capped at MAX_MOVE_MS)
//   SPEED <duty%>            -> OK SPEED <duty>   change PWM of the running (or next) move
//   STOP                     -> DONE STOPPED  (or OK IDLE if nothing was running)
//   STATUS                   -> STATUS <IDLE|CW|CCW> duty=<n> jack=<UNKNOWN|RAISED|LOWERED> remaining_ms=<n>
//   errors                   -> ERR <reason>
//   on boot                  -> READY esp32_jack v2
// A new CW/CCW while moving is refused (send STOP first). Default duty 80 %.
// jack= comes from completed timed moves only (CW -> RAISED, CCW -> LOWERED); it resets to
// UNKNOWN on every reboot (and most ESP32 boards reboot when the USB port is opened).

#include <Arduino.h>

#define PIN_RPWM 18
#define PIN_LPWM 19
#define PIN_REN  2
#define PIN_LEN  4

#define PWM_FREQ_HZ    20000   // inaudible; BTS7960 is fine up to ~25 kHz
#define PWM_BITS       8       // duty 0..255
#define MAX_MOVE_MS    10000   // hard cap per command, whatever the host asks
#define DEFAULT_DUTY   80      // percent
#define RAMP_MS        200     // soft start (Johnson motors draw a big inrush)
#define REVERSE_GAP_MS 150     // dead time before a direction change

enum Motion { IDLE, MOVING_CW, MOVING_CCW };
enum JackPos { POS_UNKNOWN, POS_RAISED, POS_LOWERED };

static Motion motion = IDLE;
static JackPos jack = POS_UNKNOWN;
static uint32_t move_start = 0, move_ms = 0, last_stop = 0;
static bool timed = true;
static uint8_t duty_pct = DEFAULT_DUTY;
static String line;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwm_init() {
  ledcAttach(PIN_RPWM, PWM_FREQ_HZ, PWM_BITS);
  ledcAttach(PIN_LPWM, PWM_FREQ_HZ, PWM_BITS);
}
static void pwm_write(uint8_t pin, uint32_t duty) { ledcWrite(pin, duty); }
#else  // ESP32 Arduino core 2.x
static void pwm_init() {
  ledcSetup(0, PWM_FREQ_HZ, PWM_BITS); ledcAttachPin(PIN_RPWM, 0);
  ledcSetup(1, PWM_FREQ_HZ, PWM_BITS); ledcAttachPin(PIN_LPWM, 1);
}
static void pwm_write(uint8_t pin, uint32_t duty) { ledcWrite(pin == PIN_RPWM ? 0 : 1, duty); }
#endif

static const char* motion_name(Motion m) {
  return m == MOVING_CW ? "CW" : m == MOVING_CCW ? "CCW" : "IDLE";
}
static const char* jack_name(JackPos p) {
  return p == POS_RAISED ? "RAISED" : p == POS_LOWERED ? "LOWERED" : "UNKNOWN";
}

static void motor_off() {
  pwm_write(PIN_RPWM, 0);       // both PWM low = low-side brake
  pwm_write(PIN_LPWM, 0);
  digitalWrite(PIN_REN, LOW);   // then disable the half bridges
  digitalWrite(PIN_LEN, LOW);
}

static void finish(const char* why, bool completed) {
  Motion was = motion;
  motor_off();
  motion = IDLE;
  last_stop = millis();
  // Only a full TIMED move says where the jack is; a STOP, the safety cap or a
  // run-until-STOP leaves it unknown.
  if (completed && timed) jack = (was == MOVING_CW) ? POS_RAISED : POS_LOWERED;
  else jack = POS_UNKNOWN;
  Serial.print("DONE "); Serial.println(why);
}

static void start_move(Motion dir, long ms, long duty) {
  if (motion != IDLE) { Serial.println("ERR busy - send STOP first"); return; }
  if (ms < 0 || ms > MAX_MOVE_MS) {
    Serial.print("ERR ms must be 0.."); Serial.println(MAX_MOVE_MS); return;
  }
  if (duty < 1 || duty > 100) { Serial.println("ERR duty must be 1..100"); return; }
  uint32_t since = millis() - last_stop;
  if (since < REVERSE_GAP_MS) delay(REVERSE_GAP_MS - since);

  duty_pct = (uint8_t)duty;
  timed = ms > 0;
  move_ms = timed ? (uint32_t)ms : MAX_MOVE_MS;
  move_start = millis();
  motion = dir;
  digitalWrite(PIN_REN, HIGH);
  digitalWrite(PIN_LEN, HIGH);
  Serial.print("OK "); Serial.print(motion_name(dir)); Serial.print(' ');
  Serial.print(ms); Serial.print(' '); Serial.println(duty);
}

static void handle(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  cmd.toUpperCase();
  char verb[8] = {0};
  long a = -1, b = duty_pct;
  int n = sscanf(cmd.c_str(), "%7s %ld %ld", verb, &a, &b);
  String v(verb);

  if (v == "PING") Serial.println("PONG");
  else if (v == "CW" || v == "UP" || v == "CCW" || v == "DOWN") {
    if (n < 2) { Serial.println("ERR usage: CW|CCW <ms> [duty%]  (ms=0: until STOP)"); return; }
    start_move((v == "CW" || v == "UP") ? MOVING_CW : MOVING_CCW, a, b);
  }
  else if (v == "SPEED") {
    if (n < 2 || a < 1 || a > 100) { Serial.println("ERR usage: SPEED <1..100>"); return; }
    duty_pct = (uint8_t)a;                     // picked up by loop() on the next tick
    Serial.print("OK SPEED "); Serial.println(a);
  }
  else if (v == "STOP") {
    if (motion != IDLE) finish("STOPPED", false);
    else { motor_off(); Serial.println("OK IDLE"); }
  }
  else if (v == "STATUS") {
    uint32_t rem = 0;
    if (motion != IDLE) { uint32_t el = millis() - move_start; rem = el < move_ms ? move_ms - el : 0; }
    Serial.print("STATUS "); Serial.print(motion_name(motion));
    Serial.print(" duty="); Serial.print(duty_pct);
    Serial.print(" jack="); Serial.print(jack_name(jack));
    Serial.print(" remaining_ms="); Serial.println(rem);
  }
  else { Serial.print("ERR unknown command: "); Serial.println(cmd); }
}

void setup() {
  pinMode(PIN_REN, OUTPUT);
  pinMode(PIN_LEN, OUTPUT);
  digitalWrite(PIN_REN, LOW);
  digitalWrite(PIN_LEN, LOW);
  pwm_init();
  motor_off();
  Serial.begin(115200);
  line.reserve(64);
  delay(50);
  Serial.println("READY esp32_jack v2");
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') { handle(line); line = ""; }
    else if (line.length() < 60) line += c;
  }

  if (motion != IDLE) {
    uint32_t el = millis() - move_start;
    if (el >= move_ms) { finish(timed ? motion_name(motion) : "MAX_TIME", true); return; }
    uint32_t target = (uint32_t)duty_pct * 255 / 100;
    uint32_t duty = el < RAMP_MS ? target * el / RAMP_MS : target;
    if (motion == MOVING_CW) { pwm_write(PIN_LPWM, 0); pwm_write(PIN_RPWM, duty); }
    else                     { pwm_write(PIN_RPWM, 0); pwm_write(PIN_LPWM, duty); }
  }
}
