#include <SPI.h>
#include "DW3000.h"

// Scalable Anchor Configuration
#define NUM_ANCHORS 4
#define TAG_ID 10
#define FIRST_ANCHOR_ID 1
#define ANTENNA_DELAY 16350

// Ranging Configuration
#define FILTER_SIZE 30 // For median filter
#define MIN_DISTANCE 0
#define MAX_DISTANCE 1000.0
// Timeout for the Response and the Report. Anchors answer in ~1-2 ms.
#define RX_TIMEOUT_MS 10

// Αν μια άγκυρα δεν έχει επιτυχημένη μέτρηση για τόσο χρόνο, η τιμή της θεωρείται παλιά
#define STALE_MS 500
// Global variables
static int rx_status;
static int current_anchor_index = 0;
static int curr_stage = 0;

struct AnchorData
{
    int anchor_id;

    // Timing measurements
    int t_roundA = 0;
    int t_replyA = 0;
    long long rx = 0;
    long long tx = 0;
    int clock_offset = 0;

    // Distance & signal metrics
    float distance = 0;
    float signal_strength = 0;
    int history_index = 0;
    float filtered_distance = 0;
    unsigned long last_ok_ms = 0; // millis() of the last successful ranging (0 = never)

    // Signal quality metrics
    float signal_strength = 0;    // RSSI in dBm
    float fp_signal_strength = 0;
    // Diagnostics
    unsigned long failed_exchanges = 0;
};

AnchorData anchors[NUM_ANCHORS];

void initializeAnchors()
{
    for (int i = 0; i < NUM_ANCHORS; i++)
    {
        anchors[i].anchor_id = FIRST_ANCHOR_ID + i;
    }
}

AnchorData *getCurrentAnchor()
{
    return &anchors[current_anchor_index];
}

int getCurrentAnchorId()
{
    return anchors[current_anchor_index].anchor_id;
}

void switchToNextAnchor()
{
    current_anchor_index = (current_anchor_index + 1) % NUM_ANCHORS;
}

void printAllDistances()
{
    Serial.print("Distances - ");
    for (int i = 0; i < NUM_ANCHORS; i++)
    {
        Serial.print("A");
        Serial.print(anchors[i].anchor_id);
        Serial.print(": ");
        if (anchors[i].distance > 0)
        {
            DW3000.printDouble(anchors[i].distance, 100, false);
            Serial.print(" cm");
        }
        else
        {
            Serial.print("INVALID");
        }

        if (i < NUM_ANCHORS - 1)
        {
            Serial.print(" | ");
        }
    }
    Serial.println();
}

void setup()
{
    Serial.begin(115200);
    initializeAnchors();

    Serial.print("Initialized ");
    Serial.print(NUM_ANCHORS);
    Serial.println(" anchors.");

    // Initialize UWB
    DW3000.begin();
    DW3000.hardReset();
    delay(200);

    if (!DW3000.checkSPI())
    {
        Serial.println("[ERROR] Could not establish SPI Connection to DW3000!");
        while (1)
            ;
    }

    while (!DW3000.checkForIDLE())
    {
        Serial.println("[ERROR] IDLE1 FAILED\r");
        delay(1000);
    }

    DW3000.softReset();
    delay(200);

    if (!DW3000.checkForIDLE())
    {
        Serial.println("[ERROR] IDLE2 FAILED\r");
        while (1)
            ;
    }

    DW3000.init();
    DW3000.setupGPIO();
    DW3000.setTXAntennaDelay(ANTENNA_DELAY);
    DW3000.setSenderID(TAG_ID);

    Serial.println("> TAG - Multi Anchor Ranging System <");
    Serial.println("[INFO] Setup is finished.");
    Serial.print("Antenna delay set to: ");
    Serial.println(DW3000.getTXAntennaDelay());

    DW3000.configureAsTX();
    DW3000.clearSystemStatus();
}

void loop()
{
    AnchorData *currentAnchor = getCurrentAnchor();
    int currentAnchorId = getCurrentAnchorId();

    switch (curr_stage)
    {
    case 0: // Start ranging with current target
        currentAnchor->t_roundA = 0;
        currentAnchor->t_replyA = 0;

        DW3000.setDestinationID(currentAnchorId);
        DW3000.ds_sendFrame(1);                       // Sends "Poll" (Stage 1)
        currentAnchor->tx = DW3000.readTXTimestamp(); // T1
        curr_stage = 1;
        break;

    case 1: // Await Response
        rx_status = DW3000.receivedFrameSucc();
        if (rx_status == 1)
        {
            DW3000.clearSystemStatus();
            if (DW3000.getSenderID() == currentAnchorId && DW3000.ds_getStage() == 2)
            {
                curr_stage = 2;
            }
            else
            {
                DW3000.standardRX();
            }
        }
        else if (rx_status == 2)
        {
            DW3000.clearSystemStatus();
            switchToNextAnchor();
            curr_stage = 0;
        }
        break;

    case 2: // Response received. Send Final
        currentAnchor->rx = DW3000.readRXTimestamp();                    // T4
        DW3000.ds_sendFrame(3);                                          // "Final"
        currentAnchor->t_roundA = currentAnchor->rx - currentAnchor->tx; // Ra = T4 - T1
        currentAnchor->tx = DW3000.readTXTimestamp();                    // T5
        currentAnchor->t_replyA = currentAnchor->tx - currentAnchor->rx; // Da = T5 - T4
        curr_stage = 3;
        break;

    case 3: // Await Report
        rx_status = DW3000.receivedFrameSucc();
        if (rx_status == 1)
        {
            DW3000.clearSystemStatus();
            if (DW3000.getSenderID() == currentAnchorId && DW3000.ds_getStage() == 4)
            {
                currentAnchor->clock_offset = DW3000.getRawClockOffset();
                curr_stage = 4;
            }
            else
            {
                DW3000.standardRX();
            }
        }
        else if (rx_status == 2)
        {
            DW3000.clearSystemStatus();
            switchToNextAnchor();
            curr_stage = 0;
        }
        break;

    case 4: // Report received. Calculating results
    {
        int ranging_time = DW3000.ds_processRTInfo(
            currentAnchor->t_roundA,
            currentAnchor->t_replyA,
            DW3000.read(0x12, 0x04),
            DW3000.read(0x12, 0x08),
            currentAnchor->clock_offset);

        currentAnchor->distance = DW3000.convertToCM(ranging_time);
        currentAnchor->signal_strength = DW3000.getSignalStrength();
        currentAnchor->fp_signal_strength = DW3000.getFirstPathSignalStrength();
    }

        printAllDistances();
        switchToNextAnchor();
        curr_stage = 0;
        break;

    default:
        curr_stage = 0;
        break;
    }
}