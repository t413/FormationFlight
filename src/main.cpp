//
// ESP8266 Radar
// Github : https://github.com/OlivierC-FR/ESP32-INAV-Radar
// RCgroups : https://www.rcgroups.com/forums/showthread.php?3304673-iNav-Radar-ESP32-LoRa-modems
//
// -------------------------------------------------------------------------------------------

#include <Arduino.h>
#include <main.h>
#include <lib/Helpers.h>
#include <lib/ConfigHandler.h>
// Power
#include <lib/Power/PowerManager.h>
// Internals
#include <lib/Cryptography/CryptoManager.h>
#include <lib/Peers/PeerManager.h>
#include <lib/MSPManager/MSPManager.h>
#include <lib/Statistics/StatsManager.h>
// GNSS
#include <lib/GNSS/GNSSManager.h>
#include <lib/GNSS/MSP_GNSS.h>
#ifdef GNSS_ENABLED
#include <lib/GNSS/Direct_GNSS.h>
#endif
// Radios
#include <lib/WiFi/WiFiManager.h>
#include <lib/Radios/RadioManager.h>
#include <lib/Radios/LoRa_SX128X.h>
#include <lib/Radios/LoRa_SX127X.h>


// -------- VARS

config_t cfg;
system_t sys;
curr_t curr;

// -------- INTERRUPTS

volatile int interruptCounter = 0;
int numberOfInterrupts = 0;

void setup()
{
    DBGLN("[main] start");
    DBGF("%s version %s UID %s\n", PRODUCT_NAME, VERSION, generate_id().c_str());

    sys.phase = MODE_START;

    config_init();
    sys.lora_cycle = cfg.lora_nodes * cfg.slot_spacing;
#ifdef IO_LED_PIN
    pinMode(IO_LED_PIN, OUTPUT);
#endif
    delay(START_DELAY);

    // Create PowerManager
    DBGLN("[main] start PowerManager");
    PowerManager *powerManager = PowerManager::getSingleton();
    powerManager->enablePeripherals();

    // Create StatsManager
    DBGLN("[main] start StatsManager");
    StatsManager::getSingleton();

    // Create PeerManager
    DBGLN("[main] start PeerManager");
    PeerManager *peerManager = PeerManager::getSingleton();
    peerManager->reset();

    // Create WiFiManager
    DBGLN("[main] start WiFiManager");
    WiFiManager::getSingleton();

    // Create MSPManager
    DBGLN("[main] start MSPManager");
    MSPManager *mspManager = MSPManager::getSingleton();
    mspManager->begin(Serial);
    Serial.begin(SERIAL_SPEED, SERIAL_8N1);

    // Create CryptoManager
    DBGLN("[main] start CryptoManager");
    CryptoManager *cryptoManager = CryptoManager::getSingleton();
    cryptoManager->setEnabled(true);

    // Create GNSSManager
    DBGLN("[main] start GNSSManager");
    GNSSManager *gnssManager = GNSSManager::getSingleton();
#ifndef GNSS_INJECT
    // Use MSP GNSS as our primary provider
    gnssManager->addProvider(new MSP_GNSS());
#endif
    // Use Direct GNSS if MSP isn't available
#ifdef GNSS_ENABLED
    gnssManager->addProvider(new Direct_GNSS());
#endif
#ifdef GNSS_INJECT
    // Send GNSS updates to a listening FC over MSP (an F411 for example)
    gnssManager->addListener(new MSP_GNSS());
#endif
    // Create RadioManager
    DBGLN("[main] start RadioManager");
    RadioManager *radioManager = RadioManager::getSingleton();

#ifdef LORA_FAMILY_SX128X
    DBGLN("[main] RadioManager::addRadio LoRa_SX128X");
    radioManager->addRadio(LoRa_SX128X::getSingleton());
#endif
#ifdef LORA_FAMILY_SX127X
    DBGLN("[main] RadioManager::addRadio LoRa_SX127X");
    radioManager->addRadio(LoRa_SX127X::getSingleton());
#endif

    DBGLN("[main] init complete");

    sys.cycle_scan_begin = millis();
    sys.now = millis();
    curr.host = HOST_NONE;
}

// ----------------------------------------------------------------------------- MAIN LOOP

void loop()
{
    if (WiFiManager::getSingleton()->getOTAActive()) {
        WiFiManager::getSingleton()->loop();
        return;
    }
    sys.now = millis();
    // Setup timers
    StatsManager *statsManager = StatsManager::getSingleton();
    statsManager->startEpoch();
    // Run our periodic system tasks
    statsManager->startTimer();
    // Run our periodic radio tasks
    RadioManager::getSingleton()->loop();
    statsManager->storeTimerAndRestart(STATS_KEY_RADIOMANAGER_LOOPTIME_US);
    // Periodic WiFi Tasks
    WiFiManager::getSingleton()->loop();
    statsManager->storeTimerAndRestart(STATS_KEY_WIFIMANAGER_LOOPTIME_US);
    // Periodic peer tasks
    PeerManager::getSingleton()->loop();
    statsManager->storeTimerAndRestart(STATS_KEY_PEERMANAGER_LOOPTIME_US);
    // Periodic GNSS tasks
    GNSSManager::getSingleton()->loop();
    statsManager->storeTimerAndRestart(STATS_KEY_GNSSMANAGER_LOOPTIME_US);
    // Periodic MSP tasks
    MSPManager::getSingleton()->loop();
    statsManager->storeTimerAndRestart(STATS_KEY_MSPMANAGER_LOOPTIME_US);

#ifdef IO_LED_PIN
    if (millis() - sys.last_tx_start > cfg.slot_spacing) {
        digitalWrite(IO_LED_PIN, LOW);
    }
#endif

    // ---------------------- HOST SCAN

    if (sys.phase == MODE_START)
    {
        sys.phase = MODE_HOST_SCAN;
    }

    // ---------------------- HOST SCAN

    if (sys.phase == MODE_HOST_SCAN)
    {

        if ((sys.now > (sys.cycle_scan_begin + HOST_MSP_TIMEOUT)) || (curr.name[0] != '\0') || (curr.host == HOST_ARDU))
        {
            // If we don't have a craft name at this point, let's assign a random string.
            if (curr.name[0] == '\0')
            {
                String chipIDString = generate_id();
                for (int i = 0; i < 3; i++)
                {
                    curr.name[i] = chipIDString.charAt(i + 3);
                }
                curr.name[3] = 0;
            }
            DBGF("[main] selected name %s\n", curr.name);

            curr.id = 0;

            sys.cycle_scan_begin = millis();
            sys.phase = MODE_OTA_SCAN;
        }
    }

    // ---------------------- LORA INIT

    if (sys.phase == MODE_OTA_SCAN)
    {

        if (sys.now > (sys.cycle_scan_begin + LORA_CYCLE_SCAN))
        {
            // End of the scan, set the ID then sync
            if (PeerManager::getSingleton()->count() >= cfg.lora_nodes || curr.host == HOST_GCS)
            {
                // Too many nodes already, or connected to a ground station: go to silent mode
                sys.disable_tx = 1;
                DBGLN("[main] disabling TX due to too many nodes or host=GCS");
            }
            else
            {
                sys.disable_tx = 0;
                pick_id();
            }
            sys.phase = MODE_OTA_SYNC;
        }
        else
        {
            // Still scanning
            delay(20);
        }
    }

    // ---------------------- LORA SYNC

    if (sys.phase == MODE_OTA_SYNC)
    {

        if (PeerManager::getSingleton()->count(false) == 0 || sys.disable_tx)
        {
            // Alone or Silent mode, no need to sync
            sys.next_tx = millis() + sys.lora_cycle;
        }
        else
        {
            // Not alone, sync by slot
            resync_tx_slot(cfg.lora_timing_delay);
        }
        sys.phase = MODE_OTA_RX;
    }

    // ---------------------- LORA RX

    if ((sys.phase == MODE_OTA_RX) && (sys.now > sys.next_tx))
    {
        while (sys.now > sys.next_tx)
        {
            // In case we skipped some beats
            sys.next_tx += sys.lora_cycle;
        }

        if (sys.disable_tx)
        {
            sprintf(sys.message, "%s", "SILENT MODE (NO TX)");
        }
        else
        {
            sys.phase = MODE_OTA_TX;
        }
        sys.ota_nonce++;
    }

    // ---------------------- LORA TX

    if (sys.phase == MODE_OTA_TX)
    {
        if (curr.id != 0)
        {
            sys.last_tx_start = millis();
#ifdef IO_LED_PIN
            digitalWrite(IO_LED_PIN, HIGH);
#endif
            air_type0_t packet = RadioManager::getSingleton()->prepare_packet();
            statsManager->startTimer();
            MSPManager::getSingleton()->scheduleNextAt(millis() + cfg.slot_spacing);
            //DBGLN("[main] begin transmit");
            RadioManager::getSingleton()->transmit(&packet, sys.ota_nonce);
            statsManager->storeTimerAndRestart(STATS_KEY_OTA_SENDTIME_US);
            //sys.last_tx_end = millis();
            // DBGLN("[main] end transmit");
        }
        sys.phase = MODE_OTA_RX;
    }


    static uint32_t lastDriftCalculation = 0;
    // Drift correction
    if (curr.id > 1 && PeerManager::getSingleton()->count_active() > 0)
    {
        int prev = curr.id - 2;
        const peer_t *peer = PeerManager::getSingleton()->getPeer(prev);
        if (peer->id > 0 && millis() - peer->updated < sys.lora_cycle && millis() - lastDriftCalculation > sys.lora_cycle)
        {
            if (sys.last_tx_end > peer->updated)
            {
                sys.drift = sys.last_tx_end - peer->updated - cfg.slot_spacing;
                lastDriftCalculation = millis();
                DBGF("D: %d\n", sys.drift);
                if ((abs(sys.drift) > LORA_DRIFT_THRESHOLD)) // && (abs(sys.drift) < cfg.slot_spacing))
                {
                    sys.drift_correction = constrain(sys.drift, -LORA_DRIFT_CORRECTION, LORA_DRIFT_CORRECTION);
                    sys.next_tx -= sys.drift_correction;
                    DBGF("[main] adjusting timing by %d\n", sys.drift_correction);
                    sprintf(sys.message, "%s", "TIMING ADJUST");
                }
            }
        }
    }

}