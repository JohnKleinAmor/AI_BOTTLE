/*
 * BottleSort AI v3.3 (AUTOMATIC: camera + door motor + coin servo + 16x2 LCD + BUZZER)
 * ESP32-S3 N16R8 DevKitC + OV3660 + Edge Impulse (4 classes incl. "unknown")
 *
 * CHANGES in v3.3:
 *  - IR sensor REMOVED completely.
 *  - BUZZER added on GPIO 38 (the old IR pin), synced to every step of the process.
 *  - 15-BOTTLE LIMIT: every accepted bottle is counted. When MAX_BOTTLES (15) is
 *    reached the machine stops analysing: no camera, no classification, no door,
 *    no coin. LCD shows "SYSTEM IS FULL / Please empty bin".
 *    To start again: empty the bin and press the ESP32 RESET button / power cycle.
 *  - The idle LCD screen shows how many more bottles the system can accept
 *    ("Can accept: 15" ... "Can accept: 1", then SYSTEM IS FULL).
 *  - The "Remove bottle / to continue" message is gone.
 *
 * BUZZER PATTERNS (what you hear = what the machine is doing):
 *   1 very short beep ........ power on
 *   2 short beeps ............ camera ready / system ready
 *   1 tick (60 ms) ........... bottle detected, analysing
 *   2 medium beeps ........... CONTAMINATED bottle rejected
 *   3 fast beeps ............. BROKEN bottle rejected
 *   1 long beep .............. GOOD bottle accepted
 *   1 short beep ............. door opening
 *   2 short beeps ............ coin dispensing
 *   3 short beeps ............ "TAKE YOUR COIN"
 *   1 medium beep ............ door closing (warning)
 *   1 short beep ............. door closed / ready for next bottle
 *   3 long beeps ............. 15 bottles reached = SYSTEM IS FULL
 *                              (then 2 short beeps every 30 s as a reminder)
 *   5 fast beeps ............. camera / AI error
 *
 * ARDUINO IDE SETTINGS (Tools menu):
 *   Board:            ESP32S3 Dev Module
 *   PSRAM:            OPI PSRAM
 *   Flash Size:       16MB (128Mb)
 *   Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS) or Huge APP
 *   USB CDC On Boot:  Enabled  (then use the port labeled USB)
 *
 * PIN MAP:
 *   Camera           : GPIO 4-13, 15-18
 *   Relay 1 IN1      : GPIO 1
 *   Relay 2 IN2      : GPIO 2
 *   Coin servo signal: GPIO 48
 *   LCD SDA / SCL    : GPIO 21 / GPIO 47
 *   Buzzer (+)       : GPIO 38   (buzzer (-) to GND)
 *
 * BUZZER WIRING: ACTIVE buzzer (has its own oscillator, beeps when powered).
 *   3.3V-logic active buzzer module: signal pin -> GPIO 38, VCC -> 3V3/5V, GND -> GND.
 *   Bare 5V buzzer: drive it through an NPN transistor (e.g. 2N2222 + 1k on the base)
 *   instead of straight from the GPIO.
 *   Low-level trigger module (beeps when pin is LOW)? set BUZZER_ACTIVE_HIGH to false.
 *
 * Use a separate supply for the motor and the servo; join all GNDs together.
 * The ESP32-S3 + camera needs a solid 5V/1A+ supply (weak USB = brownout reboot loop).
 */

/* Includes ---------------------------------------------------------------- */
#include <BOTTLE_AI_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "esp_camera.h"
#include "esp_system.h"
#include <Wire.h>

// Bigger stack for the loop task (only exists in Arduino-ESP32 core 3.x)
#if defined(SET_LOOP_TASK_STACK_SIZE)
SET_LOOP_TASK_STACK_SIZE(16 * 1024);
#endif

// Camera pins (ESP-EYE style mapping for ESP32-S3 + OV3660)
#define PWDN_GPIO_NUM    -1
#define RESET_GPIO_NUM   -1
#define XCLK_GPIO_NUM    15
#define SIOD_GPIO_NUM    4
#define SIOC_GPIO_NUM    5

#define Y9_GPIO_NUM      16
#define Y8_GPIO_NUM      17
#define Y7_GPIO_NUM      18
#define Y6_GPIO_NUM      12
#define Y5_GPIO_NUM      10
#define Y4_GPIO_NUM      8
#define Y3_GPIO_NUM      9
#define Y2_GPIO_NUM      11
#define VSYNC_GPIO_NUM   6
#define HREF_GPIO_NUM    7
#define PCLK_GPIO_NUM    13

/* Constant defines -------------------------------------------------------- */
#define EI_CAMERA_RAW_FRAME_BUFFER_COLS           320
#define EI_CAMERA_RAW_FRAME_BUFFER_ROWS           240
#define EI_CAMERA_FRAME_BYTE_SIZE                 3

/* BottleSort settings ----------------------------------------------------- */
#define ACCEPT_THRESHOLD   0.80f   // good_bottle must be >= this to count as good
#define REJECT_THRESHOLD   0.80f   // broken / contaminated confidence
#define UNKNOWN_THRESHOLD  0.80f   // unknown >= this = empty chamber / no bottle

#define CONFIRM_FRAMES     2       // good frames in a row needed before the door cycle starts
#define REARM_FRAMES       2       // non-good frames in a row = bottle removed
#define REMOVE_TIMEOUT_MS  6000    // max wait for bottle removal after the door closes
#define LOOP_DELAY_MS      0       // pause between classifications (0 = as fast as possible)
#define STALE_FRAMES       0       // not needed: camera uses GRAB_LATEST with 2 buffers
#define CAM_FAIL_LIMIT     5       // consecutive capture failures before "Camera error"

#define LCD_REFRESH_MS     3000    // re-send both LCD lines this often (self-heal)

// ---- Bin capacity ----
#define MAX_BOTTLES        15      // accepted bottles before the machine stops (SYSTEM IS FULL)

// ---- Buzzer ----
#define PIN_BUZZER           38
#define BUZZER_ACTIVE_HIGH   true  // false if your buzzer module beeps when the pin is LOW
#define EVENT_BEEP_GAP_MS    1500  // min time between "detected"/"rejected" beeps (no flicker spam)
#define FULL_REMINDER_MS     30000 // while FULL: 2 short beeps this often

// ---- Coin hopper servo (continuous rotation) ----
#define PIN_SERVO      48
#define SERVO_STOP_US  1500
#define SERVO_FWD_US   1700
#define SERVO_REV_US   1300
#define SERVO_CYCLE_MS 1400
#define SERVO_REVERSE  true

// ---- LCD (16x2 with I2C backpack) ----
#define PIN_LCD_SDA    21
#define PIN_LCD_SCL    47

// ---- Door test ----
#define DOOR_TEST_ON_BOOT  false

/* ---- Door motor (relay H-bridge) ----------------------------------------- */
const int RELAY1_PIN = 1;
const int RELAY2_PIN = 2;

const bool RELAY_ACTIVE_LOW = true;

const unsigned long FORWARD_TIME  = 4000;
const unsigned long BACKWARD_TIME = 3500;
const unsigned long PAUSE_TIME    = 2000;

void relayWrite(int pin, bool on) {
  digitalWrite(pin, (on == RELAY_ACTIVE_LOW) ? LOW : HIGH);
}

void motorStop() {
  relayWrite(RELAY1_PIN, false);
  relayWrite(RELAY2_PIN, false);
}

void motorForward() {
  relayWrite(RELAY1_PIN, true);
  relayWrite(RELAY2_PIN, false);
}

void motorBackward() {
  relayWrite(RELAY1_PIN, false);
  relayWrite(RELAY2_PIN, true);
}

/* Private variables ------------------------------------------------------- */
static bool debug_nn = false;
static bool is_initialised = false;
uint8_t *snapshot_buf = nullptr;

// auto-mode state
static int      good_streak      = 0;
static int      clear_streak     = 0;
static bool     awaiting_removal = false;
static uint32_t removal_start    = 0;
static int      last_verdict     = -1;
static int      cam_fail_count   = 0;
static uint32_t last_score_print = 0;
static uint32_t last_event_beep  = 0;
static bool     cam_error_beeped = false;

// bin state: counts accepted bottles, FULL when MAX_BOTTLES is reached
static int      bottles_accepted = 0;
static bool     system_full      = false;
static bool     full_shown       = false;
static uint32_t last_full_beep   = 0;

// LCD state
static uint8_t  lcd_addr = 0;       // 0 = no LCD found
static uint8_t  lcd_bl   = 0x08;    // backlight bit
static char     lcd_last1[20] = "";
static char     lcd_last2[20] = "";
static uint32_t lcd_last_refresh = 0;

static camera_config_t camera_config = {
    .pin_pwdn = PWDN_GPIO_NUM,
    .pin_reset = RESET_GPIO_NUM,
    .pin_xclk = XCLK_GPIO_NUM,
    .pin_sscb_sda = SIOD_GPIO_NUM,
    .pin_sscb_scl = SIOC_GPIO_NUM,

    .pin_d7 = Y9_GPIO_NUM,
    .pin_d6 = Y8_GPIO_NUM,
    .pin_d5 = Y7_GPIO_NUM,
    .pin_d4 = Y6_GPIO_NUM,
    .pin_d3 = Y5_GPIO_NUM,
    .pin_d2 = Y4_GPIO_NUM,
    .pin_d1 = Y3_GPIO_NUM,
    .pin_d0 = Y2_GPIO_NUM,
    .pin_vsync = VSYNC_GPIO_NUM,
    .pin_href = HREF_GPIO_NUM,
    .pin_pclk = PCLK_GPIO_NUM,

    .xclk_freq_hz = 20000000,
    .ledc_timer = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,

    .pixel_format = PIXFORMAT_JPEG,
    .frame_size = FRAMESIZE_QVGA,

    .jpeg_quality = 12,
    .fb_count = 2,
    .fb_location = CAMERA_FB_IN_PSRAM,
    .grab_mode = CAMERA_GRAB_LATEST,
};

/* Function declarations --------------------------------------------------- */
bool ei_camera_init(void);
void ei_camera_deinit(void);
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf);
static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr);

/* Buzzer ------------------------------------------------------------------- */
static void buzzer_set(bool on) {
    digitalWrite(PIN_BUZZER, (on == BUZZER_ACTIVE_HIGH) ? HIGH : LOW);
}

// beep 'count' times: each beep 'on_ms' long, 'off_ms' of silence between beeps
static void beep(uint16_t on_ms, uint8_t count = 1, uint16_t off_ms = 80) {
    for (uint8_t i = 0; i < count; i++) {
        buzzer_set(true);
        delay(on_ms);
        buzzer_set(false);
        if (i < count - 1) delay(off_ms);
    }
}

// named patterns so the main code reads like the process
static void beep_power_on()      { beep(60); }
static void beep_ready()         { beep(80, 2, 80); }
static void beep_detected()      { beep(60); }
static void beep_contaminated()  { beep(250, 2, 120); }
static void beep_broken()        { beep(100, 3, 70); }
static void beep_accepted()      { beep(500); }
static void beep_door_open()     { beep(100); }
static void beep_coin()          { beep(100, 2, 80); }
static void beep_take_coin()     { beep(100, 3, 80); }
static void beep_door_closing()  { beep(300); }
static void beep_door_closed()   { beep(100); }
static void beep_full()          { beep(600, 3, 150); }
static void beep_full_reminder() { beep(100, 2, 100); }
static void beep_error()         { beep(60, 5, 60); }

/* LCD (HD44780 16x2 through PCF8574 I2C backpack, no library) ------------- */
static void lcd_expander(uint8_t d) {
    Wire.beginTransmission(lcd_addr);
    Wire.write(d);
    Wire.endTransmission();
}

static void lcd_write4(uint8_t nibble, uint8_t rs) {
    uint8_t d = (uint8_t)((nibble << 4) | rs | lcd_bl);
    lcd_expander(d);
    lcd_expander(d | 0x04);                 // EN high
    delayMicroseconds(2);
    lcd_expander(d & ~0x04);                // EN low
    delayMicroseconds(60);
}

static void lcd_send(uint8_t v, uint8_t rs) {
    lcd_write4(v >> 4, rs);
    lcd_write4(v & 0x0F, rs);
}

static void lcd_cmd(uint8_t v) {
    lcd_send(v, 0);
    if (v <= 0x03) delay(3);                // clear / home are slow
}

// (re)start the I2C bus and the LCD controller. Safe to call more than once.
static bool lcd_init() {
    Wire.end();
    Wire.begin(PIN_LCD_SDA, PIN_LCD_SCL);
    Wire.setClock(100000);

    lcd_addr = 0;
    const uint8_t addrs[2] = { 0x27, 0x3F };
    for (int i = 0; i < 2; i++) {
        Wire.beginTransmission(addrs[i]);
        if (Wire.endTransmission() == 0) { lcd_addr = addrs[i]; break; }
    }
    if (lcd_addr == 0) return false;

    delay(50);
    lcd_write4(0x03, 0); delay(5);
    lcd_write4(0x03, 0); delay(5);
    lcd_write4(0x03, 0); delay(1);
    lcd_write4(0x02, 0);                    // 4-bit mode
    lcd_cmd(0x28);                          // 2 lines, 5x8 font
    lcd_cmd(0x0C);                          // display on, cursor off
    lcd_cmd(0x06);                          // entry mode
    lcd_cmd(0x01);                          // clear

    lcd_last1[0] = 0;                       // forget what was on screen
    lcd_last2[0] = 0;
    lcd_last_refresh = millis();
    return true;
}

static void lcd_line(int row, const char *s) {
    lcd_cmd(0x80 | (row ? 0x40 : 0x00));
    size_t n = strlen(s);
    for (int i = 0; i < 16; i++) lcd_send(i < (int)n ? (uint8_t)s[i] : (uint8_t)' ', 1);
}

// show two lines (max 16 chars each). Writes a line when its text changes, and
// re-sends both lines every LCD_REFRESH_MS so a garbled screen fixes itself.
static void lcd_show(const char *l1, const char *l2) {
    if (lcd_addr == 0) return;
    uint32_t now = millis();
    bool force = (now - lcd_last_refresh) >= LCD_REFRESH_MS;
    if (force) lcd_last_refresh = now;

    if (force || strcmp(l1, lcd_last1) != 0) { lcd_line(0, l1); strncpy(lcd_last1, l1, 19); lcd_last1[19] = 0; }
    if (force || strcmp(l2, lcd_last2) != 0) { lcd_line(1, l2); strncpy(lcd_last2, l2, 19); lcd_last2[19] = 0; }
}

// idle screen: no bottle in front of the camera
// line 2 shows how many more bottles the system can still accept (15 -> 0)
static void lcd_show_ready() {
    char l2[17];
    int left = MAX_BOTTLES - bottles_accepted;
    if (left < 0) left = 0;
    snprintf(l2, sizeof(l2), "Can accept: %d", left);
    lcd_show("PLACE THE BOTTLE", l2);
}

/* Servo (direct 50 Hz pulses, no library) --------------------------------- */
static void servo_drive(int pulse_us, uint32_t duration_ms) {
    uint32_t end = millis() + duration_ms;
    while ((int32_t)(millis() - end) < 0) {
        digitalWrite(PIN_SERVO, HIGH);
        delayMicroseconds(pulse_us);
        digitalWrite(PIN_SERVO, LOW);
        delayMicroseconds(20000 - pulse_us);
    }
}

// One full turn = one 1-peso coin
static void servo_one_cycle() {
    ei_printf(">>> Coin servo: ON - one 360-degree cycle (%d ms)\n", SERVO_CYCLE_MS);
    lcd_show("Dispensing coin", "Please wait...");
    beep_coin();                            // BUZZER: coin dispensing
    servo_drive(SERVO_REVERSE ? SERVO_REV_US : SERVO_FWD_US, SERVO_CYCLE_MS);
    servo_drive(SERVO_STOP_US, 300);
    digitalWrite(PIN_SERVO, LOW);
    ei_printf(">>> Coin servo: OFF - done.\n");
}

/* Door --------------------------------------------------------------------- */
static void door_open_motor() {
    ei_printf(">>> Door: OPENING (FORWARD %lu ms)\n", FORWARD_TIME);
    beep_door_open();                       // BUZZER: door opening
    motorStop();
    motorForward();
    delay(FORWARD_TIME);
    motorStop();
    ei_printf(">>> Door: OPEN\n");
}

static void door_close_motor() {
    ei_printf(">>> Door: CLOSING (BACKWARD %lu ms)\n", BACKWARD_TIME);
    motorStop();
    beep_door_closing();                    // BUZZER: warning before the door moves
    delay(PAUSE_TIME);
    motorBackward();
    delay(BACKWARD_TIME);
    motorStop();
    ei_printf(">>> Door: CLOSED\n");
}

/* Helpers ----------------------------------------------------------------- */
static void drop_frames(int n, int wait_ms) {
    for (int i = 0; i < n; i++) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb) esp_camera_fb_return(fb);
        if (wait_ms > 0) delay(wait_ms);
    }
}

static const char *reset_reason_text(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:   return "POWER ON";
        case ESP_RST_SW:        return "SOFTWARE";
        case ESP_RST_PANIC:     return "PANIC/CRASH";
        case ESP_RST_INT_WDT:   return "INT WATCHDOG";
        case ESP_RST_TASK_WDT:  return "TASK WATCHDOG";
        case ESP_RST_WDT:       return "WATCHDOG";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_DEEPSLEEP: return "DEEP SLEEP";
        case ESP_RST_USB:       return "USB";
        default:                return "OTHER";
    }
}

// ONE full accepted-bottle cycle: door forward -> coin -> door backward.
// Counts the bottle; when MAX_BOTTLES is reached the system becomes FULL.
static void accept_bottle_cycle() {
    lcd_show("GOOD BOTTLE!", "Door opening...");
    beep_accepted();                        // BUZZER: good bottle accepted
    door_open_motor();

    servo_one_cycle();

    bottles_accepted++;                     // counted on Serial only (not on the LCD)
    ei_printf("Bottles accepted: %d / %d\n", bottles_accepted, MAX_BOTTLES);

    lcd_show("TAKE YOUR COIN", "");
    beep_take_coin();                       // BUZZER: take your coin
    delay(1500);

    lcd_show("Door closing...", "Please wait");
    door_close_motor();

    lcd_show("Door is CLOSED", "Thank you!");
    beep_door_closed();                     // BUZZER: door closed
    delay(800);

    if (bottles_accepted >= MAX_BOTTLES) {
        system_full = true;                 // loop() stops all analysis from now on
        ei_printf(">>> %d bottles accepted - SYSTEM IS FULL\n", MAX_BOTTLES);
    }
}

/**
* @brief      Arduino setup function
*/
void setup()
{
    // door relays first: make sure the motor is OFF at power-up
    pinMode(RELAY1_PIN, OUTPUT);
    pinMode(RELAY2_PIN, OUTPUT);
    motorStop();

    // servo pin: start LOW so the servo stays still
    pinMode(PIN_SERVO, OUTPUT);
    digitalWrite(PIN_SERVO, LOW);

    // buzzer: start silent
    pinMode(PIN_BUZZER, OUTPUT);
    buzzer_set(false);

    Serial.begin(115200);
    uint32_t t0 = millis();
    while (!Serial && millis() - t0 < 3000);
    Serial.println("BottleSort AI v3.3 - AUTOMATIC (door + coin + LCD + buzzer + 15-bottle limit)");

    beep_power_on();                        // BUZZER: power on

    esp_reset_reason_t rr = esp_reset_reason();
    Serial.printf("Reset reason: %s\n", reset_reason_text(rr));
    Serial.printf("Bin capacity: %d bottles\n", MAX_BOTTLES);

    // LCD early, so it can show every start-up step
    if (lcd_init()) {
        Serial.printf("LCD found at 0x%02X\n", lcd_addr);
        lcd_show("BottleSort AI", "Starting...");

        // if the board restarted because of a fault, show why for a moment
        if (rr == ESP_RST_BROWNOUT || rr == ESP_RST_PANIC || rr == ESP_RST_INT_WDT ||
            rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT) {
            lcd_show("Last reset:", reset_reason_text(rr));
            delay(3000);
        }
    }
    else {
        Serial.println("LCD not found (check SDA=GPIO21, SCL=GPIO47, 5V, GND). Continuing without it.");
    }

    if (DOOR_TEST_ON_BOOT) {
        lcd_show("Door test", "Opening...");
        door_open_motor();
        delay(1000);
        lcd_show("Door test", "Closing...");
        door_close_motor();
    }

    lcd_show("Starting camera", "Please wait...");
    bool cam_ok = ei_camera_init();
    if (!cam_ok) {
        ei_printf("Failed to initialize Camera!\r\n");
    }
    else {
        ei_printf("Camera initialized\r\n");
    }

    // The camera driver uses its own I2C (SCCB) on GPIO4/5. Restart the LCD bus
    // afterwards so the two never leave each other in a bad state.
    lcd_init();
    if (!cam_ok) {
        lcd_show("Camera error", "Check wiring");
        beep_error();                       // BUZZER: camera error
    }
    else {
        lcd_show("Camera ready", "Warming up...");
    }

    // allocate the image buffer once (PSRAM first, normal RAM as backup)
    size_t buf_size = EI_CAMERA_RAW_FRAME_BUFFER_COLS * EI_CAMERA_RAW_FRAME_BUFFER_ROWS * EI_CAMERA_FRAME_BYTE_SIZE;
    snapshot_buf = (uint8_t *)ps_malloc(buf_size);
    if (snapshot_buf == nullptr) snapshot_buf = (uint8_t *)malloc(buf_size);
    if (snapshot_buf == nullptr) {
        ei_printf("ERR: Failed to allocate snapshot buffer! Enable PSRAM in Tools menu.\n");
        lcd_show("Memory error", "Enable PSRAM");
        beep_error();
    }

    // warm-up: let auto exposure / white balance settle
    if (cam_ok) drop_frames(10, 50);

    Serial.printf("PSRAM size: %d bytes (should be about 8388608 on N16R8)\n", ESP.getPsramSize());
    ei_printf("\nAUTOMATIC MODE. Place a bottle in front of the camera.\n");
    if (cam_ok && snapshot_buf != nullptr) {
        lcd_show_ready();
        beep_ready();                       // BUZZER: system ready
    }
}

/**
* @brief      Classify; for a good bottle run the door/coin cycle; stop after MAX_BOTTLES
*/
void loop()
{
    if (snapshot_buf == nullptr) {
        ei_printf("ERR: No image buffer. Enable PSRAM and restart.\n");
        lcd_show("Memory error", "Enable PSRAM");
        delay(2000);
        return;
    }

    // FULL (15 bottles accepted): no camera, no classification, no door, no coin.
    // Only the message and a reminder beep. Press RESET after emptying the bin.
    if (system_full) {
        lcd_show("SYSTEM IS FULL", "Please empty bin");
        uint32_t now = millis();
        if (!full_shown) {
            ei_printf("SYSTEM IS FULL - analysis stopped (reset the board after emptying the bin)\n");
            full_shown       = true;
            good_streak      = 0;
            clear_streak     = 0;
            awaiting_removal = false;
            last_verdict     = -1;
            beep_full();                    // BUZZER: bin full
            last_full_beep   = millis();
        }
        else if ((now - last_full_beep) >= FULL_REMINDER_MS) {
            beep_full_reminder();           // BUZZER: reminder
            last_full_beep = millis();
        }
        delay(200);
        return;
    }

    float p_good = 0, p_broken = 0, p_contam = 0, p_unknown = 0;
    int   timing_ms = 0;
    bool  frame_ok  = false;
    bool  clf_ok    = false;

    // make sure the image is current, not a stale buffered frame
    drop_frames(STALE_FRAMES, 0);

    ei::signal_t signal;
    signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
    signal.get_data = &ei_camera_get_data;

    frame_ok = ei_camera_capture((size_t)EI_CLASSIFIER_INPUT_WIDTH, (size_t)EI_CLASSIFIER_INPUT_HEIGHT, snapshot_buf);
    if (!frame_ok) {
        cam_fail_count++;
        ei_printf("Camera not capturing (%d)\r\n", cam_fail_count);
        if (cam_fail_count >= CAM_FAIL_LIMIT) {
            lcd_show("Camera error", "Check wiring");
            if (!cam_error_beeped) {        // BUZZER: once per error, not continuously
                beep_error();
                cam_error_beeped = true;
            }
        }
        delay(300);
        return;                              // do NOT pretend this is "no bottle"
    }
    cam_fail_count   = 0;
    cam_error_beeped = false;

    ei_impulse_result_t result = { 0 };
    EI_IMPULSE_ERROR err = run_classifier(&signal, &result, debug_nn);
    if (err != EI_IMPULSE_OK) {
        ei_printf("ERR: Failed to run classifier (%d)\n", err);
        lcd_show("AI error", "Check model");
        if ((millis() - last_event_beep) >= EVENT_BEEP_GAP_MS) {
            beep_error();
            last_event_beep = millis();
        }
        delay(300);
        return;
    }
    clf_ok = true;

    timing_ms = result.timing.dsp + result.timing.classification;
    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        const char *lbl = ei_classifier_inferencing_categories[i];
        float v = result.classification[i].value;
        if (strcmp(lbl, "good_bottle") == 0) p_good = v;
        else if (strcmp(lbl, "broken_bottle") == 0) p_broken = v;
        else if (strcmp(lbl, "contaminated_bottle") == 0) p_contam = v;
        else if (strcmp(lbl, "unknown") == 0) p_unknown = v;
    }

    // live scores on Serial once per second (see what the model really sees)
    if (clf_ok && (millis() - last_score_print) >= 1000) {
        last_score_print = millis();
        ei_printf("[live] good=%.2f broken=%.2f contam=%.2f unknown=%.2f  (%d ms)\n",
                  p_good, p_broken, p_contam, p_unknown, timing_ms);
    }

    bool is_unknown = (p_unknown >= UNKNOWN_THRESHOLD);
    bool is_good    = (!is_unknown && p_good >= ACCEPT_THRESHOLD);

    // 0 = good, 1 = contaminated, 2 = broken,
    // 3 = bottle seen but still analysing, 4 = no bottle (unknown)
    int verdict;
    if (is_unknown)                        verdict = 4;
    else if (is_good)                      verdict = 0;
    else if (p_contam >= REJECT_THRESHOLD) verdict = 1;
    else if (p_broken >= REJECT_THRESHOLD) verdict = 2;
    else                                   verdict = 3;

    // ---- the door is closed and we are waiting for the bottle to be taken out ----
    if (awaiting_removal) {
        if (!is_good) clear_streak++;
        else          clear_streak = 0;

        bool removed  = (clear_streak >= REARM_FRAMES);
        bool timedout = ((millis() - removal_start) >= REMOVE_TIMEOUT_MS);

        if (removed || timedout) {
            ei_printf(removed ? "Bottle removed. Ready for the next bottle.\n"
                              : "Removal wait finished. Ready for the next bottle.\n");
            awaiting_removal = false;
            clear_streak     = 0;
            good_streak      = 0;
            last_verdict     = -1;
            lcd_show_ready();
        }
        else {
            lcd_show_ready();                           // no "Remove bottle" message anymore
        }
        delay(LOOP_DELAY_MS);
        return;
    }

    // ---- normal operation ----
    if (verdict != last_verdict) {
        ei_printf("good=%.2f broken=%.2f contam=%.2f unknown=%.2f  (%d ms)\n",
                  p_good, p_broken, p_contam, p_unknown, timing_ms);
        if (verdict == 1)      ei_printf("RESULT: Contaminated Bottle - Rejected (P0.00)\n");
        else if (verdict == 2) ei_printf("RESULT: Broken Bottle - Rejected (P0.00)\n");
        else if (verdict == 4) ei_printf("RESULT: No bottle (unknown)\n");

        // BUZZER synced to the verdict (with a gap so a flickering score cannot spam it)
        bool gap_ok = (millis() - last_event_beep) >= EVENT_BEEP_GAP_MS;
        bool was_idle_or_rejected = (last_verdict == -1 || last_verdict == 4 ||
                                     last_verdict == 1  || last_verdict == 2);
        if (gap_ok) {
            if ((verdict == 0 || verdict == 3) && was_idle_or_rejected) {
                beep_detected();            // bottle detected, analysing
                last_event_beep = millis();
            }
            else if (verdict == 1) {
                beep_contaminated();        // rejected: contaminated
                last_event_beep = millis();
            }
            else if (verdict == 2) {
                beep_broken();              // rejected: broken
                last_event_beep = millis();
            }
        }
        last_verdict = verdict;
    }

    // LCD is updated every loop (lcd_show only touches changed lines)
    if (verdict == 0 || verdict == 3) {
        lcd_show("Bottle detected", "Analyzing...");
    }
    else if (verdict == 1) {
        lcd_show("CONTAMINATED", "Rejected  P0.00");
    }
    else if (verdict == 2) {
        lcd_show("BROKEN BOTTLE", "Rejected  P0.00");
    }
    else {
        lcd_show_ready();
    }

    // ---- wait for a confirmed good bottle ----
    if (is_good) good_streak++;
    else         good_streak = 0;

    if (good_streak >= CONFIRM_FRAMES) {
        ei_printf("RESULT: Good Bottle - Accepted (P1.00)\n");
        good_streak = 0;

        accept_bottle_cycle();              // door forward -> coin -> door backward + count

        if (system_full) {                  // 15th bottle just accepted: stop here
            last_verdict = -1;
            return;                         // loop() shows SYSTEM IS FULL on the next pass
        }

        drop_frames(3, 0);
        awaiting_removal = true;
        removal_start    = millis();
        clear_streak     = 0;
        last_verdict     = -1;
        lcd_show_ready();                   // shows the updated "Can accept: N"
        ei_printf("Door closed. Waiting for the next bottle...\n");
    }

    delay(LOOP_DELAY_MS);
}

/**
 * @brief   Setup image sensor & start streaming
 */
bool ei_camera_init(void) {

    if (is_initialised) return true;

    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
      Serial.printf("Camera init failed with error 0x%x\n", err);
      return false;
    }

    sensor_t * s = esp_camera_sensor_get();
    if (s->id.PID == OV3660_PID) {
      s->set_vflip(s, 1);
      s->set_brightness(s, 0);
      s->set_saturation(s, 0);
      s->set_hmirror(s, 0);
      s->set_awb_gain(s, 1);
    }

    is_initialised = true;
    return true;
}

/**
 * @brief      Stop streaming of sensor data
 */
void ei_camera_deinit(void) {
    esp_err_t err = esp_camera_deinit();

    if (err != ESP_OK) {
        ei_printf("Camera deinit failed\n");
        return;
    }

    is_initialised = false;
}

/**
 * @brief      Capture, rescale and crop image
 */
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf) {
    bool do_resize = false;

    if (!is_initialised) {
        ei_printf("ERR: Camera is not initialized\r\n");
        return false;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        ei_printf("Camera capture failed\n");
        return false;
    }

    bool converted = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, snapshot_buf);
    esp_camera_fb_return(fb);

    if (!converted) {
        ei_printf("Conversion failed\n");
        return false;
    }

    if ((img_width != EI_CAMERA_RAW_FRAME_BUFFER_COLS)
        || (img_height != EI_CAMERA_RAW_FRAME_BUFFER_ROWS)) {
        do_resize = true;
    }

    if (do_resize) {
        ei::image::processing::crop_and_interpolate_rgb888(
            out_buf,
            EI_CAMERA_RAW_FRAME_BUFFER_COLS,
            EI_CAMERA_RAW_FRAME_BUFFER_ROWS,
            out_buf,
            img_width,
            img_height);
    }

    return true;
}

static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr)
{
    size_t pixel_ix = offset * 3;
    size_t pixels_left = length;
    size_t out_ptr_ix = 0;

    while (pixels_left != 0) {
        // Swap BGR to RGB (https://github.com/espressif/esp32-camera/issues/379)
        out_ptr[out_ptr_ix] = (snapshot_buf[pixel_ix + 2] << 16) + (snapshot_buf[pixel_ix + 1] << 8) + snapshot_buf[pixel_ix];

        out_ptr_ix++;
        pixel_ix += 3;
        pixels_left--;
    }
    return 0;
}

#if !defined(EI_CLASSIFIER_SENSOR) || EI_CLASSIFIER_SENSOR != EI_CLASSIFIER_SENSOR_CAMERA
#error "Invalid model for current sensor"
#endif