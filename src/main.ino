#include "driver/twai.h" //espressif's TWAI driver
#include "esp_err.h"     //ESP error type + esp_err_to_name() for human-readable error strings

//steering wheel button state — defined here so visible to all functions below
struct WheelState {
    bool shiftUp;
    bool shiftDown;
    bool drs;
};

#define CAN_TX_PIN GPIO_NUM_10
#define CAN_RX_PIN GPIO_NUM_3
#define CAN_BAUD   TWAI_TIMING_CONFIG_1MBITS() //macro fills in bit timing registers for 1Mbps

//steering wheel button pins
#define PIN_DRS        D3
#define PIN_SHIFT_DOWN D4
#define PIN_SHIFT_UP   D5

//CAN TX config
#define WHEEL_CAN_ID   0x700 //placeholder — confirm with MoTeC engineer before deployment
#define TX_INTERVAL_MS 10    //transmit wheel state every 10ms

bool driverInstalled = false;
unsigned long totalFramesRx = 0;
unsigned long framesThisWindow = 0; //RX count for 1-second window
unsigned long lastWindowTime = 0;
unsigned long lastNoFrameTime = 0;
unsigned long lastRxTime = 0; //tracks last received frame for quiet-gap TX

//install and start TWAI driver — call once at boot or on full restart
bool installTWAI() {
    if (driverInstalled) {
        twai_stop();             //stop controller before uninstall
        twai_driver_uninstall(); //free driver resources for clean reinstall
        driverInstalled = false;
        delay(50); //brief pause lets bus settle
    }

    //TWAI_MODE_NORMAL — full CAN participation: transmit, receive, send ACKs
    //alternatives: TWAI_MODE_LISTEN_ONLY (no TX, no ACK), TWAI_MODE_NO_ACK (TX without requiring ACK)
    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
    g_config.rx_queue_len = 32; //# received frames to buffer before dropping
    g_config.tx_queue_len = 16; //# outgoing frames to queue before blocking

    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL(); //hardware filter accepts every ID
    twai_timing_config_t t_config = CAN_BAUD;

    //install driver — allocates internal resources, does not start controller
    esp_err_t r = twai_driver_install(&g_config, &t_config, &f_config);
    if (r != ESP_OK) {
        Serial.printf("[TWAI] driver_install FAILED: %s\n", esp_err_to_name(r));
        return false;
    }

    //start controller — begins actively participating on CAN bus
    r = twai_start();
    if (r != ESP_OK) {
        Serial.printf("[TWAI] twai_start FAILED: %s\n", esp_err_to_name(r));
        twai_driver_uninstall();
        return false;
    }

    driverInstalled = true;
    totalFramesRx = 0;
    framesThisWindow = 0;
    lastWindowTime = millis();
    lastNoFrameTime = millis();
    lastRxTime = millis();

    Serial.println("[TWAI] running @ 1Mbps NORMAL MODE");
    Serial.println("[TWAI] commands: 's' = status | 'r' = restart");
    return true;
}

//recover from BUS_OFF state — triggered when TX error count hits 128
//BUS_OFF means controller removed itself from bus due to excessive errors
void recoverBusOff() {
    Serial.println("[BUS_OFF] recovering...");

    //signals controller to begin 128-bit recovery sequence defined by CAN spec
    twai_initiate_recovery();

    //wait up to 1 second for controller to finish recovering
    unsigned long start = millis();
    while (millis() - start < 1000) {
        twai_status_info_t info;
        twai_get_status_info(&info);
        if (info.state == TWAI_STATE_RUNNING) break; //recovery complete
        delay(10);
    }

    //after recovery controller is stopped — need to explicitly start again
    esp_err_t r = twai_start();
    if (r != ESP_OK) {
        //if start fails after recovery, do full driver reinstall as fallback
        Serial.printf("[BUS_OFF] recovery failed: %s — reinstalling\n", esp_err_to_name(r));
        installTWAI();
    } else {
        Serial.println("[BUS_OFF] recovery complete");
    }
}

//print current controller state and error counters
void printStatus() {
    if (!driverInstalled) { Serial.println("[STATUS] driver not installed"); return; }

    twai_status_info_t info;
    if (twai_get_status_info(&info) != ESP_OK) { Serial.println("[STATUS] failed"); return; }

    const char* stateStr[] = { "STOPPED", "RUNNING", "BUS_OFF", "RECOVERING" };
    Serial.println("\n===== TWAI STATUS =====");
    Serial.printf("  state      : %s\n", info.state <= TWAI_STATE_RECOVERING ? stateStr[info.state] : "UNKNOWN");
    Serial.printf("  TX errors  : %lu\n", info.tx_error_counter); //increments each TX error, BUS_OFF at 128
    Serial.printf("  RX errors  : %lu\n", info.rx_error_counter); //increments on malformed received frames
    Serial.printf("  TX failed  : %lu\n", info.tx_failed_count);  //frames dropped because TX queue was full
    Serial.printf("  arb lost   : %lu\n", info.arb_lost_count);   //times lost ID arbitration to another node
    Serial.printf("  bus errors : %lu\n", info.bus_error_count);  //total protocol errors detected on bus
    Serial.printf("  total RX   : %lu\n", totalFramesRx);
    Serial.println("=======================\n");
}

//read all button states into struct
WheelState readWheel() {
    WheelState w = {};
    //INPUT_PULLUP = pin reads LOW when button pressed (button connects pin to GND)
    w.shiftUp   = !digitalRead(PIN_SHIFT_UP);
    w.shiftDown = !digitalRead(PIN_SHIFT_DOWN);
    w.drs       = !digitalRead(PIN_DRS);
    return w;
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    //configure button pins with internal pullups
    //buttons should connect pin to GND when pressed
    pinMode(PIN_DRS,        INPUT_PULLUP);
    pinMode(PIN_SHIFT_DOWN, INPUT_PULLUP);
    pinMode(PIN_SHIFT_UP,   INPUT_PULLUP);

    Serial.println("\n=== STEERING WHEEL CAN | 1Mbps ===");
    Serial.printf("TX: GPIO%d  RX: GPIO%d\n", CAN_TX_PIN, CAN_RX_PIN);
    Serial.printf("wheel ID: 0x%03X  interval: %dms\n\n", WHEEL_CAN_ID, TX_INTERVAL_MS);

    installTWAI();
}

void loop() {
    if (!driverInstalled) return;
    unsigned long now = millis();

    //handle serial commands
    if (Serial.available()) {
        char c = Serial.read();
        while (Serial.available()) Serial.read(); //flush remaining chars
        if      (c == 's' || c == 'S') printStatus();
        else if (c == 'r' || c == 'R') installTWAI();
        return;
    }

    //drain RX queue — required to keep controller healthy, output suppressed
    twai_message_t rxMsg;
    if (twai_receive(&rxMsg, pdMS_TO_TICKS(0)) == ESP_OK) {
        totalFramesRx++;
        framesThisWindow++;
        lastRxTime = now; //update quiet-gap timer on every received frame
    }

    //transmit wheel state at TX_INTERVAL_MS rate
    static unsigned long lastTxTime = 0;
    //quiet-gap check: only transmit if bus silent for ≥1ms — reduces collisions with ECU frame schedule
    if (now - lastTxTime >= TX_INTERVAL_MS && now - lastRxTime >= 1) {
        lastTxTime = now;

        WheelState w = readWheel();

        twai_message_t txMsg = {};   //zero-init prevents garbage in unused fields
        txMsg.identifier       = WHEEL_CAN_ID;
        txMsg.extd             = 0;  //0 = standard 11-bit ID, 1 = extended 29-bit ID
        txMsg.rtr              = 0;  //0 = data frame, 1 = remote request frame (no data)
        //cycle front bit 0–65535 to verify ECU decodes value correctly
        static uint16_t frontBit = 0;
        frontBit++;  //wraps automatically at 65535

        txMsg.data_length_code = 8;
        txMsg.data[0] = (frontBit >> 8) & 0xFF; //front bit high byte
        txMsg.data[1] =  frontBit       & 0xFF; //front bit low byte
        txMsg.data[2] = 0x00; //rear bit high byte
        txMsg.data[3] = 0x00; //rear bit low byte
        //data[4–7] = 0x00 from zero-init

        //pdMS_TO_TICKS(5) = wait up to 5ms for space in TX queue before giving up
        esp_err_t s = twai_transmit(&txMsg, pdMS_TO_TICKS(5));
        if (s != ESP_OK) Serial.printf("[TX] error: %s\n", esp_err_to_name(s));

        //check for BUS_OFF after every TX attempt and recover if needed
        twai_status_info_t info;
        twai_get_status_info(&info);
        if (info.state == TWAI_STATE_BUS_OFF) recoverBusOff();
    }
}