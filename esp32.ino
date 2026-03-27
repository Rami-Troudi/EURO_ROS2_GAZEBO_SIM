#include <Arduino.h>
#include <Wire.h>
#include "BluetoothSerial.h" 
#include "driver/twai.h" 
#include <AccelStepper.h> 

// ================================================================
// ================== 1. HARDWARE CONFIGURATION ===================
// ================================================================

BluetoothSerial SerialBT; 

// CAN Bus Pins
#define CAN_RX_PIN  GPIO_NUM_16  
#define CAN_TX_PIN  GPIO_NUM_17  
#define CAN_CMD_ID          0x100  
#define CAN_RESP_ID         0x103  
#define CAN_MSG_DONE        0xAA

// Stepper Pins (GPIO 25/26 to avoid I2C conflict)
#define STEPPER_STEP_PIN    GPIO_NUM_26  
#define STEPPER_DIR_PIN     GPIO_NUM_25  
#define MAX_SPEED           1100.0   
#define ACCELERATION        1500.0  
#define RAIL_LIMIT          390    
#define BIG_STEP_SIZE       225 
#define BIG_STEP_SIZE1      225

AccelStepper stepper(AccelStepper::DRIVER, STEPPER_STEP_PIN, STEPPER_DIR_PIN);

// Maestro Serial Pins (Mapped to SDA/SCL)
const int MAESTRO_TX_PIN = 22; // SDA
const int MAESTRO_RX_PIN = 21; // SCL
HardwareSerial MaestroSerial(2);

// Valve & Pump Pins
#define VALVE_PIN_ARM1_SUCKER  GPIO_NUM_27  
#define VALVE_PIN_INT1_SUCKER  GPIO_NUM_12  
#define VALVE_PIN_ARM2_SUCKER  GPIO_NUM_13  
#define VALVE_PIN_INT2_SUCKER  GPIO_NUM_14  
#define VALVE_PIN_PUMP         GPIO_NUM_32  

// Maestro Channels & Positions
#define CH_A1_STORAGE      7
#define CH_A2_STORAGE      8 
#define CH_Curseur_Yellow  1
#define CH_Curseur_Blue    3 
#define POS_ROT_NORMAL     6000  
#define POS_ROT_INVERSE    9457 

// Pump State Tracking
bool arm1_open = false;
bool arm2_open = false;
bool int1_open = false;
bool int2_open = false;

// ================================================================
// ================== 2. XML FRAMES (VERIFIED) ====================
// ================================================================

#define FRAME_INIT              2585, 3653, 3647, 4042, 3305, 2954,   50, 80, 0, 50, 0, 20,    50, 80, 0, 50, 0, 20
#define FRAME_PICK_UP_1         4894, 7820, 9728, 7615, 9792, 4860,   20, 80, 0, 80, 0, 20,    20, 80, 0, 80, 0, 20
#define FRAME_STORE_1           4398, 3328, 2925, 3852, 3155, 4112,   20, 80, 0, 80, 0, 20,    20, 0, 0, 80, 0, 20
#define FRAME_STORE_1_ENHANCED  3539, 3158, 2925, 3343, 3155, 3541,   20, 80, 0, 80, 0, 20,    20, 0, 0, 80, 0, 20
#define FRAME_PICK_UP_2         4894, 7820, 9728, 7615, 9792, 4860,   20, 80, 0, 80, 0, 20,    20, 80, 0, 80, 0, 20
#define FRAME_STORE_2           3994, 3032, 3835, 2993, 3155, 4232,   20, 0, 80, 0, 60, 20,    20, 80, 0, 80, 0, 20
#define FRAME_PICK_STORE_1      3737, 3131, 2368, 3197, 2112, 4429,   50, 0, 0, 0, 0, 50,      50, 0, 0, 0, 0, 50
#define FRAME_PICK_DOWN         4503, 7332, 9632, 7615, 9605, 4721,   5, 70, 0, 70, 80, 4,     80, 70, 0, 70, 0, 80
#define FRAME_PICK_UP_ELEVATE_1 4694, 7820, 9728, 7615, 9792, 4660,   20, 80, 0, 80, 0, 20,    20, 80, 0, 80, 0, 20

// ================================================================
// ================== 3. UTILS & CAN ==============================
// ================================================================

void logToAll(String msg) {
    Serial.println(msg);
    SerialBT.println(msg);
}

void setupCAN() {
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
    g_config.rx_queue_len = 20; 
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) twai_start();
}

void sendCANStatus(uint8_t status_code) {
    twai_message_t message;
    message.identifier = CAN_RESP_ID;
    message.extd = 0;
    message.data_length_code = 1;
    message.data[0] = status_code;
    twai_transmit(&message, pdMS_TO_TICKS(100));
}

void executeMove(long steps) {
    long targetPos = constrain(stepper.currentPosition() + steps, 0, RAIL_LIMIT);
    if (targetPos != stepper.currentPosition()) {
        logToAll("Rail: Move to " + String(targetPos));
        stepper.moveTo(targetPos);
    }
}

void waitForRail(unsigned long timeout_ms = 8000) {
    unsigned long start = millis();
    while (stepper.distanceToGo() != 0) {
        stepper.run();
        if (millis() - start > timeout_ms) break;
    }
}

void moveForward190() { executeMove(BIG_STEP_SIZE); }
void moveBackward190() { executeMove(-BIG_STEP_SIZE); }
void moveForward230() { executeMove(BIG_STEP_SIZE1); }
void moveBackward230() { executeMove(-BIG_STEP_SIZE1); }

// ================================================================
// ================== 4. PUMP & VALVE MANAGEMENT ==================
// ================================================================

void refreshPumpState() {
    if (arm1_open || arm2_open || int1_open || int2_open) {
        digitalWrite(VALVE_PIN_PUMP, HIGH);
    } else {
        digitalWrite(VALVE_PIN_PUMP, LOW);
    }
}

void setArmSuckers(bool state) {
    arm1_open = state;
    arm2_open = state;
    digitalWrite(VALVE_PIN_ARM1_SUCKER, state ? HIGH : LOW);
    digitalWrite(VALVE_PIN_ARM2_SUCKER, state ? HIGH : LOW);
    refreshPumpState();
}

void setIntSuckers(bool state) {
    int1_open = state;
    int2_open = state;
    digitalWrite(VALVE_PIN_INT1_SUCKER, state ? HIGH : LOW);
    digitalWrite(VALVE_PIN_INT2_SUCKER, state ? HIGH : LOW);
    refreshPumpState();
}

// ================================================================
// ================== 5. MAESTRO CONTROL ==========================
// ================================================================

void maestroSetTarget(uint8_t channel, uint16_t target) {
    MaestroSerial.write(0x84); MaestroSerial.write(channel);
    MaestroSerial.write(target & 0x7F); MaestroSerial.write((target >> 7) & 0x7F);
}

void maestroSetSpeed(uint8_t channel, uint16_t speed) {
    MaestroSerial.write(0x87); MaestroSerial.write(channel);
    MaestroSerial.write(speed & 0x7F); MaestroSerial.write((speed >> 7) & 0x7F);
}

void maestroSetAccel(uint8_t channel, uint16_t accel) {
    MaestroSerial.write(0x89); MaestroSerial.write(channel);
    MaestroSerial.write(accel & 0x7F); MaestroSerial.write((accel >> 7) & 0x7F);
}

void applyFrameDual(
    uint16_t p4, uint16_t p5, uint16_t p6, uint16_t p9, uint16_t p10, uint16_t p11,
    uint16_t s4, uint16_t s5, uint16_t s6, uint16_t s9, uint16_t s10, uint16_t s11,
    uint16_t a4, uint16_t a5, uint16_t a6, uint16_t a9, uint16_t a10, uint16_t a11
) {
    maestroSetSpeed(4, s4); maestroSetSpeed(5, s5); maestroSetSpeed(6, s6);
    maestroSetAccel(4, a4); maestroSetAccel(5, a5); maestroSetAccel(6, a6);
    maestroSetTarget(4, p4); maestroSetTarget(5, p5); maestroSetTarget(6, p6);

    maestroSetSpeed(9, s9); maestroSetSpeed(10, s10); maestroSetSpeed(11, s11);
    maestroSetAccel(9, a9); maestroSetAccel(10, a10); maestroSetAccel(11, a11);
    maestroSetTarget(9, p9); maestroSetTarget(10, p10); maestroSetTarget(11, p11);
}

// ================================================================
// ================== 6. MACRO SEQUENCES (OPTIMISÉES) =============
// ================================================================

void Curseur_init_pos() {
    logToAll("--- init_curseur---");
    maestroSetSpeed(1, 50); maestroSetAccel(1, 50); maestroSetTarget(1, 6181); 
    maestroSetSpeed(3, 50); maestroSetAccel(3, 50); maestroSetTarget(3, 3876); 
    delay(800); 
    sendCANStatus(CAN_MSG_DONE); 
}

void Curseur_Yellow_Down() {
    logToAll("=== SEQ START: YellowCurDown ===");
    maestroSetSpeed(1, 50); maestroSetAccel(1, 50); maestroSetTarget(1, 3021); 
    sendCANStatus(CAN_MSG_DONE); 
}

void Curseur_Blue_Down() {
    logToAll("=== SEQ START: BlueCurDown ===");
    maestroSetSpeed(3, 50); maestroSetAccel(3, 50); maestroSetTarget(3, 7102); 
    sendCANStatus(CAN_MSG_DONE); 
}

void init_pos() {
    logToAll(">> EXEC: Init Dual");
    setArmSuckers(false); 
    setIntSuckers(false);
    Curseur_init_pos(); 
    delay(300);
    applyFrameDual(FRAME_INIT);
    delay(800); 
    maestroSetTarget(CH_A1_STORAGE, POS_ROT_NORMAL);
    maestroSetTarget(CH_A2_STORAGE, POS_ROT_NORMAL);
}

void AVANCE_pickup_1_simple() {
    logToAll("--- DUAL: PICK UP 1- AVANCE_STEPPER ---");
    moveForward190(); waitForRail();
    logToAll("--- DUAL: PICK UP 1 ---");
    setArmSuckers(true); // Anticipation pompe
    applyFrameDual(FRAME_PICK_UP_1);
    delay(1100); 
    logToAll("--- DUAL: ELEVATE ---");
    applyFrameDual(FRAME_PICK_UP_ELEVATE_1);
    delay(800); 
    sendCANStatus(CAN_MSG_DONE); 
    moveBackward190(); waitForRail(); 
}

void pickup_1_simple() {
    logToAll("--- DUAL: PICK UP 1 ---");
    setArmSuckers(true); // Anticipation pompe
    applyFrameDual(FRAME_PICK_UP_1);
    delay(1100); 
    logToAll("--- DUAL: ELEVATE ---");
    applyFrameDual(FRAME_PICK_UP_ELEVATE_1);
    delay(800); 
    sendCANStatus(CAN_MSG_DONE); 
    moveBackward190(); waitForRail(); 
}

void dropdown_simple() {
    logToAll("--- DUAL: PICK DOWN 1 ---");
    applyFrameDual(FRAME_PICK_DOWN);
    delay(1500); 
    setArmSuckers(false); 
    delay(800); 
    applyFrameDual(FRAME_INIT);
    delay(800); 
    sendCANStatus(CAN_MSG_DONE); 
}

// --- FONCTIONS PARALLÉLISÉES ---

// Le paramètre 'overlap_steps' permet de choisir la direction du rail pendant le rangement
void pickup_1_store_internally(long overlap_steps = 0) {
    logToAll("--- DUAL: PICK UP 1 SIMPLE ---");
    setArmSuckers(true); // Anticipation pompe
    applyFrameDual(FRAME_PICK_UP_1);
    delay(1300); 
    
    logToAll("--- DUAL: STORE 1 ---");
    applyFrameDual(FRAME_STORE_1);
    delay(600); // On laisse les bras commencer à remonter pour éviter la collision
    
    // Si un chevauchement est demandé, on lance le moteur pas-à-pas
    if (overlap_steps != 0) {
        executeMove(overlap_steps); 
        waitForRail();
    } else {
        delay(600); // Sinon on attend juste la fin du mouvement des bras
    }
    
    applyFrameDual(FRAME_STORE_1_ENHANCED);
    delay(500);
    setIntSuckers(true);  
    delay(500); 
    setArmSuckers(false); 
    delay(500); 
}

void pickup_2_active_hold() {
    logToAll("--- DUAL: PICK UP 2 ---");
    applyFrameDual(FRAME_PICK_UP_2);
    delay(1300);
    setArmSuckers(true);  
    delay(800); 
    logToAll("--- DUAL: STORE 2 ---");
    applyFrameDual(FRAME_STORE_2);
    delay(1200);
}

void drop_1_from_arms(long overlap_steps = 0) {
    logToAll("--- DUAL: DROP 1 ---");
    applyFrameDual(FRAME_PICK_DOWN);
    delay(900);
    setArmSuckers(false); 
    delay(1200);
    applyFrameDual(FRAME_PICK_STORE_1);
    delay(1000); // On laisse les bras remonter un peu
    
    // Si un chevauchement est demandé, on lance le moteur pas-à-pas
    if (overlap_steps != 0) {
        executeMove(overlap_steps); 
        waitForRail();
    } else {
        delay(600); 
    }
    
    setArmSuckers(true);  
    delay(1000);
    setIntSuckers(false); 
    delay(300);
}

void drop_2_from_storage(bool inv1, bool inv2) { 
    maestroSetTarget(CH_A1_STORAGE, inv1 ? POS_ROT_INVERSE : POS_ROT_NORMAL);
    maestroSetTarget(CH_A2_STORAGE, inv2 ? POS_ROT_INVERSE : POS_ROT_NORMAL);
    delay(800); 
    applyFrameDual(FRAME_PICK_DOWN);
    delay(1100);
    setArmSuckers(false); 
    delay(1000);
    applyFrameDual(FRAME_INIT);
}

// ================================================================
// ================== MACROS CAN PRINCIPALES ======================
// ================================================================

void FRWRD_seq_pickup_both() {
    logToAll("=== SEQ START: PICKUP BOTH (FWD FIRST) ===");
    moveForward190(); waitForRail();
    
    // Après le pickup 1, le rail REcule (-BIG_STEP_SIZE) pendant le rangement
    pickup_1_store_internally(-BIG_STEP_SIZE); 
    
    pickup_2_active_hold();
    sendCANStatus(CAN_MSG_DONE); 
}

void seq_pickup_both() {
    logToAll("=== SEQ START: PICKUP BOTH ===");
    
    // Après le pickup 1, le rail AVance (BIG_STEP_SIZE) pendant le rangement
    pickup_1_store_internally(BIG_STEP_SIZE); 
    
    pickup_2_active_hold();
    sendCANStatus(CAN_MSG_DONE);
    moveBackward190(); waitForRail();
}

void _seq_3_base_runner(bool inv1, bool inv2) {
    logToAll("=== SEQ START: DROP BOTH ===");
    moveBackward190(); waitForRail();
    
    // Après avoir lâché le 1, le rail AVance (BIG_STEP_SIZE1) vers le drop 2
    drop_1_from_arms(BIG_STEP_SIZE1); 
    
    drop_2_from_storage(inv1, inv2); 
    sendCANStatus(CAN_MSG_DONE);
    moveBackward230(); waitForRail();
}

// ================================================================

void processCommand(char cmd) {
    if(cmd == '1') seq_pickup_both();
    if(cmd == 'A') _seq_3_base_runner(false, false);
    if(cmd == 'B') _seq_3_base_runner(true, true);
    if(cmd == '2') pickup_1_simple();
    if(cmd == '3') AVANCE_pickup_1_simple();
    if(cmd == '4') dropdown_simple();
    if(cmd == 'i') init_pos();
}

// ================================================================
// ================== 7. SETUP & LOOP =============================
// ================================================================

void setup() {
    Serial.begin(115200);
    SerialBT.begin("ESP32_Robot_Maestro"); 
    
    setupCAN();
    
    // Stepper Setup
    stepper.setMaxSpeed(MAX_SPEED);
    stepper.setAcceleration(ACCELERATION);
    stepper.setPinsInverted(true, false, false);

    // Valve Pins Setup
    pinMode(VALVE_PIN_PUMP, OUTPUT);
    pinMode(VALVE_PIN_ARM1_SUCKER, OUTPUT);
    pinMode(VALVE_PIN_ARM2_SUCKER, OUTPUT);
    pinMode(VALVE_PIN_INT1_SUCKER, OUTPUT);
    pinMode(VALVE_PIN_INT2_SUCKER, OUTPUT);
    
    // Initial State: Everything OFF
    digitalWrite(VALVE_PIN_PUMP, LOW);
    setArmSuckers(false);
    setIntSuckers(false);

    // Maestro Serial Mapping
    MaestroSerial.begin(9600, SERIAL_8N1, MAESTRO_RX_PIN, MAESTRO_TX_PIN);
    
    init_pos();
}

void loop() {
    if (Serial.available()) processCommand(Serial.read());
    if (SerialBT.available()) processCommand(SerialBT.read());
    
    stepper.run(); 
    
    twai_message_t msg;
    if (twai_receive(&msg, 0) == ESP_OK) {
        if (msg.identifier == CAN_CMD_ID) {
            uint8_t cmd = msg.data[0];
            if(cmd == 0x20) seq_pickup_both();
            if(cmd == 0x21) FRWRD_seq_pickup_both();
            if(cmd == 0x22) _seq_3_base_runner(true, false);
            if(cmd == 0x23) _seq_3_base_runner(true, true);
            if(cmd == 0x24) _seq_3_base_runner(false, true);
            if(cmd == 0x25) AVANCE_pickup_1_simple();
            if(cmd == 0x26) pickup_1_simple();
            if(cmd == 0x27) dropdown_simple();
            if(cmd == 0x29) Curseur_init_pos();
            if(cmd == 0x30) Curseur_Blue_Down();
            if(cmd == 0x31) Curseur_Yellow_Down();
            if(cmd == 0xFF) init_pos();
        }
    }
}
