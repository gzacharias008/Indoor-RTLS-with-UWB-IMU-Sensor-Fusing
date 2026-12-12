/*
 * Copyright (c) 2026 Georgios Zacharias
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <https://www.gnu.org/licenses/>.


 * ============================================================================
 *  UWB TAG  —  DS-TWR με DW3000  +  IMU BNO055  ->  UDP (JSON) προς το PC
 * ============================================================================
 *
 *  - Ο tag ρωτάει κυκλικά  μία-μία τις άγκυρες με Double-Sided
 *    Two-Way Ranging και στέλνει όλες τις αποστάσεις με UDP.
 *  - Ένα ξεχωριστό FreeRTOS task (πυρήνας 0) διαβάζει το BNO055 στα 100 Hz και
 *    στέλνει δικά του πακέτα στην ίδια θύρα, χωρίς να καθυστερεί το ranging.
 *
 *  Συνδεσμολογία BNO055:  SDA -> GPIO21,  SCL -> GPIO22,  VIN -> 3V3,  GND -> GND
 */

#include <SPI.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

#include "DW3000.h"

// ============================================================================
//  Παράμετροι
// ============================================================================

// ---- Δίκτυο -----------------------------------------------------------------
const char *const   kWifiSsid    = "daddy";
const char *const   kWifiPass    = "C67ED69718";
const char *const   kPcIp        = "192.168.1.3"; // ο υπολογιστής που τρέχει το Python
const int           kPcPort      = 7007;
const unsigned long kWifiRetryMs = 5000;          // ανάμεσα σε προσπάθειες επανασύνδεσης

// ---- UWB --------------------------------------------------------------------
constexpr int kTagId         = 10;
constexpr int kAnchorCount   = 4;     // πλήθος αγκυρών 
constexpr int kFirstAnchorId = 1;     // οι άγκυρες αριθμούνται 1, 2, 3, ...
constexpr int kAntennaDelay  = 16350;

// Μέγιστη αναμονή για Response / Report. Οι άγκυρες απαντούν συνήθως σε 1-2 ms.
constexpr unsigned long kReplyTimeoutMs = 10;

// Μια άγκυρα χωρίς επιτυχημένη μέτρηση για τόσο διάστημα θεωρείται χαμένη:
// δεν στέλνεται θέση με παλιά απόσταση, και όταν ξαναβρεθεί το φίλτρο ξεκινά από το μηδέν.
constexpr unsigned long kStaleMs = 500;

// ---- Φίλτρο διάμεσου --------------------------------------------------------
constexpr int   kMedianWindow = 30;
constexpr float kMinDistCm    = 0.0f;
constexpr float kMaxDistCm    = 1000.0f;

// 1 = τύπωμα αποστάσεων σε κάθε κύκλο. Στα 115200 baud ρίχνει αισθητά τον ρυθμό
// μετρήσεων, οπότε μόνο για αποσφαλμάτωση.
#define DEBUG_SERIAL 0

// ---- IMU (BNO055) -----------------------------------------------------------
constexpr int     kImuSda     = 21;
constexpr int     kImuScl     = 22;
constexpr uint8_t kBnoAddress = 0x28;   // 0x29 όταν το ADR είναι στα 3V3
constexpr int     kImuPeriodMs = 10;    // δειγματοληψία 100 Hz
constexpr int     kImuBatch    = 4;     // δείγματα ανά πακέτο UDP

// IMUPLUS: γυροσκόπιο + επιταχυνσιόμετρο, χωρίς μαγνητόμετρο.
// (Για πλήρη λειτουργία με μαγνητόμετρο: OPERATION_MODE_NDOF)
constexpr auto kImuMode = OPERATION_MODE_IMUPLUS;

// Όρια για την απόρριψη αλλοιωμένων αναγνώσεων
constexpr double kImuMaxAcc   = 40.0;   // m/s^2 — πάνω από ~4 g δεν είναι πραγματική τιμή
constexpr double kQuatNormTol = 0.05;   // ένα σωστό quaternion έχει μέτρο ~1

// ---- Πρωτόκολλο DS-TWR ---------
constexpr int kFramePoll     = 1;
constexpr int kFrameResponse = 2;
constexpr int kFrameFinal    = 3;
constexpr int kFrameReport   = 4;

// Το Report φέρνει τα Rb και Db της άγκυρας μέσα στο RX buffer (register 0x12)
constexpr int kRxBufferReg = 0x12;
constexpr int kReportRbOfs = 0x04;
constexpr int kReportDbOfs = 0x08;

// ============================================================================
//  Τύποι δεδομένων
// ============================================================================

// Κατάσταση και μετρήσεις μίας άγκυρας
struct AnchorState
{
    int id;

    // DS-TWR: χρονοσφραγίδες και διαστήματα σε μονάδες ρολογιού του DW3000
    int       t_round = 0;     // Ra = T4 - T1
    int       t_reply = 0;     // Da = T5 - T4
    long long ts_rx   = 0;
    long long ts_tx   = 0;
    int       clk_ofs = 0;     // ακατέργαστο clock offset, όπως ήρθε με το Report

    // Απόσταση σε cm
    float raw_cm = 0;                    // τελευταία μέτρηση χωρίς φίλτρο
    float hist[kMedianWindow];           // κυκλικός buffer για τον διάμεσο
    int   hist_pos  = 0;
    float median_cm = 0;                 // η τιμή που στέλνεται ως "distance"
    unsigned long last_good_ms = 0;      // millis() της τελευταίας επιτυχίας (0 = καμία)

    // Ποιότητα σήματος (dBm)
    float rssi    = 0;
    float fp_rssi = 0;                   // first path

    unsigned long fail_count = 0;        // αποτυχημένες ανταλλαγές (διαγνωστικό)
};

// Τα βήματα μίας ανταλλαγής DS-TWR από την πλευρά του tag
enum class TwrStep : uint8_t
{
    SendPoll,       // Poll προς την τρέχουσα άγκυρα          (T1)
    WaitResponse,   // αναμονή για Response                    (T4)
    SendFinal,      // αποστολή Final                          (T5)
    WaitReport,     // αναμονή για Report με Rb, Db, offset
    Compute         // υπολογισμός απόστασης και αποστολή
};

// Ένα δείγμα IMU, αντιγραμμένο από τα αντικείμενα της Adafruit
struct ImuSample
{
    uint32_t t_us;
    double qw, qx, qy, qz;   // προσανατολισμός
    double ax, ay, az;       // γραμμική επιτάχυνση (χωρίς βαρύτητα), m/s^2
};

// Κατάσταση καλιμπραρίσματος BNO055 (0..3 για καθένα)
struct ImuCal
{
    uint8_t sys = 0, gyr = 0, acc = 0, mag = 0;
};

// Το πακέτο UDP του IMU καθώς γεμίζει
struct ImuPacket
{
    char buf[640];
    int  len   = 0;
    int  count = 0;
};

// ============================================================================
//  Καθολικά αντικείμενα
// ============================================================================

Adafruit_BNO055 imuSensor(55, kBnoAddress, &Wire);
Preferences     calStore;
WiFiUDP         udpImu;          // δικό του socket: το IMU task στέλνει παράλληλα με το loop
bool            imuReady = false;

WiFiUDP udpRanging;
bool    wifiUp = false;

AnchorState anchorTable[kAnchorCount];
int         activeIdx = 0;

TwrStep       twrStep     = TwrStep::SendPoll;
unsigned long stepStartMs = 0;

// ============================================================================
//  Διαχείριση αγκυρών
// ============================================================================

AnchorState &activeAnchor()
{
    return anchorTable[activeIdx];
}

void advanceAnchor()
{
    activeIdx = (activeIdx + 1) % kAnchorCount;
}

// Αδειάζει το ιστορικό του φίλτρου. Το -1 είναι εκτός ορίων,
// άρα αυτές οι θέσεις αγνοούνται μέχρι να γεμίσουν με πραγματικές τιμές.
void resetHistory(AnchorState &a)
{
    for (float &h : a.hist)
        h = -1;
    a.hist_pos  = 0;
    a.median_cm = 0;
}

void initAnchorTable()
{
    for (int i = 0; i < kAnchorCount; i++)
    {
        anchorTable[i].id = kFirstAnchorId + i;
        resetHistory(anchorTable[i]);
    }
}

bool isRecent(const AnchorState &a)
{
    return a.last_good_ms != 0 && (millis() - a.last_good_ms) < kStaleMs;
}

// Στέλνουμε θέση μόνο όταν ΟΛΕΣ οι άγκυρες έχουν πρόσφατη, έγκυρη τιμή
bool allAnchorsReady()
{
    for (const AnchorState &a : anchorTable)
    {
        if (a.median_cm <= 0 || !isRecent(a))
            return false;
    }
    return true;
}

// Εγκατάλειψη της τρέχουσας ανταλλαγής: πομποδέκτης off, καθαρισμός flags,
// συνέχεια με την επόμενη άγκυρα.
void dropExchange(const char *phase, const char *reason)
{
    DW3000.forceTRXOff();
    DW3000.clearSystemStatus();

    AnchorState &a = activeAnchor();
    a.fail_count++;

    Serial.printf("[WARN] A%d: %s - %s\r\n", a.id, phase, reason);

    advanceAnchor();
    twrStep = TwrStep::SendPoll;
}

// ============================================================================
//  WiFi / UDP
// ============================================================================

void wifiConnect()
{
    Serial.printf("[WiFi] Connecting to \"%s\"", kWifiSsid);
    WiFi.begin(kWifiSsid, kWifiPass);

    for (int tries = 0; WiFi.status() != WL_CONNECTED && tries < 20; tries++)
    {
        delay(500);
        Serial.print(".");
    }

    if (WiFi.status() == WL_CONNECTED)
    {
        wifiUp = true;
        Serial.print("\n[WiFi] Connected, IP: ");
        Serial.println(WiFi.localIP());
    }
    else
    {
        Serial.println("\n[WiFi] Connection failed");
    }
}

// Επανασύνδεση μόνο ανάμεσα σε ανταλλαγές, ποτέ στη μέση μίας
void wifiKeepAlive()
{
    static unsigned long lastAttemptMs = 0;

    if (wifiUp || millis() - lastAttemptMs <= kWifiRetryMs)
        return;

    lastAttemptMs = millis();
    wifiConnect();
}

// Ένα αντικείμενο JSON για μία άγκυρα: "A<id>":{...}
void appendAnchorJson(String &out, const AnchorState &a)
{
    out += "\"A" + String(a.id) + "\":{";
    out += "\"distance\":" + String(a.median_cm, 2) + ",";
    out += "\"raw\":" + String(a.raw_cm, 2) + ",";
    out += "\"rssi\":" + String(a.rssi, 2) + ",";
    out += "\"fp_rssi\":" + String(a.fp_rssi, 2) + ",";
    out += "\"round_time\":" + String(a.t_round) + ",";
    out += "\"reply_time\":" + String(a.t_reply) + ",";
    out += "\"clock_offset\":" + String((double)DW3000.getClockOffset(a.clk_ofs), 6);
    out += "}";
}

// Πακέτο ranging προς το PC. Εκτός από τις αποστάσεις περιέχει:
//   "upd": την άγκυρα που μόλις μετρήθηκε
//   "t"  : micros() του tag, το ίδιο ρολόι με τα πακέτα IMU
// (scripts που δεν τα χρειάζονται απλώς τα αγνοούν)
void publishRanging(int justMeasuredId)
{
    if (!wifiUp || WiFi.status() != WL_CONNECTED)
    {
        wifiUp = false;   // θα ξαναδοκιμάσει το wifiKeepAlive()
        return;
    }

    String msg = "{\"tag_id\":" + String(kTagId) +
                 ",\"upd\":" + String(justMeasuredId) +
                 ",\"t\":" + String((unsigned long)micros()) +
                 ",\"anchors\":{";

    for (int i = 0; i < kAnchorCount; i++)
    {
        if (i > 0)
            msg += ",";
        appendAnchorJson(msg, anchorTable[i]);
    }
    msg += "}}\n";

    udpRanging.beginPacket(kPcIp, kPcPort);
    udpRanging.print(msg);
    udpRanging.endPacket();

#if DEBUG_SERIAL
    Serial.println("[UDP] sent:");
    Serial.println(msg);
#endif
}

// ============================================================================
//  Φίλτρο διάμεσου
// ============================================================================

bool inRange(float d)
{
    return d >= kMinDistCm && d <= kMaxDistCm;
}

// Διάμεσος των n πρώτων τιμών του v (n <= kMedianWindow), με insertion sort
float medianOf(const float *v, int n)
{
    float s[kMedianWindow];
    for (int i = 0; i < n; i++)
    {
        float x = v[i];
        int j = i - 1;
        while (j >= 0 && s[j] > x)
        {
            s[j + 1] = s[j];
            j--;
        }
        s[j + 1] = x;
    }
    return (n % 2 == 0) ? (s[n / 2 - 1] + s[n / 2]) / 2.0 : s[n / 2];
}

// Προσθέτει την τελευταία μέτρηση στο ιστορικό και ξαναβγάζει τον διάμεσο,
// λαμβάνοντας υπόψη μόνο τις τιμές μέσα στα όρια.
void pushSample(AnchorState &a)
{
    a.hist[a.hist_pos] = a.raw_cm;
    a.hist_pos = (a.hist_pos + 1) % kMedianWindow;

    float valid[kMedianWindow];
    int n = 0;
    for (float h : a.hist)
    {
        if (inRange(h))
            valid[n++] = h;
    }

    a.median_cm = (n > 0) ? medianOf(valid, n) : 0;
}

void dumpDistances()
{
    Serial.print("Distances - ");
    for (int i = 0; i < kAnchorCount; i++)
    {
        const AnchorState &a = anchorTable[i];
        if (i > 0)
            Serial.print(" | ");

        Serial.print("A");
        Serial.print(a.id);
        Serial.print(": ");
        if (a.median_cm > 0)
        {
            DW3000.printDouble(a.median_cm, 100, false);
            Serial.print(" cm");
        }
        else
        {
            Serial.print("INVALID");
        }
    }
    Serial.println();
}

// ============================================================================
//  IMU
// ============================================================================

// Το καλιμπράρισμα κρατιέται στη flash (NVS), στο ίδιο namespace/key
// με το bno055_test.ino, ώστε να διαβάζονται τα ήδη αποθηκευμένα offsets.
bool imuLoadOffsets()
{
    uint8_t raw[NUM_BNO055_OFFSET_REGISTERS];
    calStore.begin("bno055", true);
    size_t got = calStore.getBytes("offsets", raw, sizeof(raw));
    calStore.end();

    if (got != sizeof(raw))
        return false;

    imuSensor.setSensorOffsets(raw);
    return true;
}

void imuStoreOffsets()
{
    // Σε IMUPLUS "πλήρες" σημαίνει A = 3 και G = 3 (το M δεν χρησιμοποιείται)
    if (!imuSensor.isFullyCalibrated())
    {
        Serial.println("[IMU] Not fully calibrated yet (IMUPLUS: A=3 and G=3) - nothing saved.");
        return;
    }

    uint8_t raw[NUM_BNO055_OFFSET_REGISTERS];
    if (!imuSensor.getSensorOffsets(raw))
        return;

    calStore.begin("bno055", false);
    calStore.putBytes("offsets", raw, sizeof(raw));
    calStore.end();
    Serial.println("[IMU] Calibration stored.");
}

bool imuInit()
{
    Wire.begin(kImuSda, kImuScl);
    Wire.setClock(100000);   // το BNO055 κάνει clock stretching -> μένουμε στα 100 kHz
    Wire.setTimeOut(20);     // ένα "κολλημένο" I2C δεν πρέπει να παγώσει το task

    if (!imuSensor.begin(kImuMode))
    {
        Serial.println("[IMU] BNO055 not detected - continuing with UWB only.");
        return false;
    }
    delay(100);
    imuSensor.setExtCrystalUse(true);

    if (imuLoadOffsets())
        Serial.println("[IMU] Stored calibration applied.");
    else
        Serial.println("[IMU] No stored calibration (send 's' once A=3 and G=3).");

    return true;
}

// Απόρριψη αναγνώσεων που χάλασαν στο I2C: quaternion με μέτρο μακριά από 1,
// παράλογη επιτάχυνση ή NaN.
bool imuSampleOk(const ImuSample &s)
{
    double qn = sqrt(s.qw * s.qw + s.qx * s.qx + s.qy * s.qy + s.qz * s.qz);
    double an = sqrt(s.ax * s.ax + s.ay * s.ay + s.az * s.az);

    bool bad = fabs(qn - 1.0) > kQuatNormTol || an > kImuMaxAcc || isnan(qn) || isnan(an);
    return !bad;
}

void imuAppend(ImuPacket &p, const ImuSample &s)
{
    if (p.count == 0)
        p.len = snprintf(p.buf, sizeof(p.buf), "{\"tag_id\":%d,\"imu\":[", kTagId);

    p.len += snprintf(p.buf + p.len, sizeof(p.buf) - p.len,
                      "%s[%lu,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f]",
                      p.count ? "," : "", (unsigned long)s.t_us,
                      s.qw, s.qx, s.qy, s.qz, s.ax, s.ay, s.az);
    p.count++;
}

void imuFlush(ImuPacket &p, const ImuCal &cal, unsigned long rejected)
{
    p.len += snprintf(p.buf + p.len, sizeof(p.buf) - p.len,
                      "],\"cal\":[%u,%u,%u,%u],\"bad\":%lu}\n",
                      cal.sys, cal.gyr, cal.acc, cal.mag, rejected);

    if (wifiUp && p.len > 0 && p.len < (int)sizeof(p.buf))
    {
        udpImu.beginPacket(kPcIp, kPcPort);
        udpImu.write((const uint8_t *)p.buf, p.len);
        udpImu.endPacket();
    }
    p.count = 0;
}

// Task στον πυρήνα 0. Έτσι οι αναγνώσεις I2C δεν καθυστερούν το UWB loop
// (πυρήνας 1), που περιμένει απαντήσεις με όριο μόλις 10 ms.
//
// Ένα πακέτο κάθε kImuBatch * kImuPeriodMs = 40 ms:
//   {"tag_id":10,"imu":[[t_us,qw,qx,qy,qz,ax,ay,az],...],"cal":[S,G,A,M],"bad":N}
//   t_us : micros(), ίδιο ρολόι με το "t" των πακέτων UWB
//   q    : προσανατολισμός (quaternion)
//   a    : γραμμική επιτάχυνση χωρίς βαρύτητα, m/s^2, στους άξονες του αισθητήρα
//   cal  : καλιμπράρισμα System / Gyro / Accel / Mag
//   bad  : πόσα δείγματα απορρίφθηκαν συνολικά από την εκκίνηση
void imuWorker(void *arg)
{
    (void)arg;

    ImuPacket pkt;
    ImuCal    cal;
    unsigned long calReadMs  = 0;
    unsigned long calPrintMs = 0;
    unsigned long rejected   = 0;
    TickType_t    wake       = xTaskGetTickCount();

    for (;;)
    {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(kImuPeriodMs));

        // 's' από το Serial Monitor -> αποθήκευση καλιμπραρίσματος
        if (Serial.available() && Serial.read() == 's')
            imuStoreOffsets();

        ImuSample s;
        s.t_us = micros();
        imu::Quaternion q  = imuSensor.getQuat();
        imu::Vector<3>  la = imuSensor.getVector(Adafruit_BNO055::VECTOR_LINEARACCEL);
        s.qw = q.w();  s.qx = q.x();  s.qy = q.y();  s.qz = q.z();
        s.ax = la.x(); s.ay = la.y(); s.az = la.z();

        if (!imuSampleOk(s))
        {
            rejected++;
            continue;
        }

        // Μέχρι να φτάσουν A = 3 και G = 3, υπενθύμιση στο Serial κάθε 2 s
        if (millis() - calPrintMs > 2000 && !(cal.acc == 3 && cal.gyr == 3))
        {
            calPrintMs = millis();
            Serial.printf("[IMU] cal S G A M = %u %u %u %u  (IMUPLUS: wait for A=3, G=3, then send 's')\n",
                          cal.sys, cal.gyr, cal.acc, cal.mag);
        }

        imuAppend(pkt, s);

        if (pkt.count >= kImuBatch)
        {
            // Το καλιμπράρισμα αλλάζει αργά: μία ανάγνωση ανά δευτερόλεπτο φτάνει
            if (millis() - calReadMs > 1000)
            {
                imuSensor.getCalibration(&cal.sys, &cal.gyr, &cal.acc, &cal.mag);
                calReadMs = millis();
            }
            imuFlush(pkt, cal, rejected);
        }
    }
}

// ============================================================================
//  Βήματα DS-TWR
// ============================================================================

// Poll προς την τρέχουσα άγκυρα· κρατάμε το T1
void stepSendPoll()
{
    AnchorState &a = activeAnchor();
    a.t_round = 0;
    a.t_reply = 0;

    DW3000.setDestinationID(a.id);
    DW3000.ds_sendFrame(kFramePoll);
    a.ts_tx = DW3000.readTXTimestamp();          // T1

    stepStartMs = millis();
    twrStep = TwrStep::WaitResponse;
}

// Κοινή αναμονή για Response και Report.
// true μόνο όταν ήρθε σωστό frame, από την άγκυρα που ρωτήσαμε, στο σωστό στάδιο.
bool awaitFrame(int wantedStage, const char *phase)
{
    const int rx = DW3000.receivedFrameSucc();   // 0: τίποτα ακόμη, 2: σφάλμα RX, αλλιώς OK

    if (rx == 0)
    {
        if (millis() - stepStartMs > kReplyTimeoutMs)
            dropExchange(phase, "timeout");
        return false;
    }

    DW3000.clearSystemStatus();

    if (rx == 2)
    {
        dropExchange(phase, "RX error");
        return false;
    }
    if (DW3000.getSenderID() != activeAnchor().id)
    {
        DW3000.standardRX();                     // απάντησε άλλη άγκυρα: συνεχίζουμε να ακούμε
        return false;
    }
    if (DW3000.ds_isErrorFrame())
    {
        dropExchange(phase, "error frame");
        return false;
    }
    if (DW3000.ds_getStage() != wantedStage)
    {
        dropExchange(phase, "unexpected stage");
        return false;
    }
    return true;
}

// Ήρθε το Response (T4)· στέλνουμε Final και κρατάμε το T5
void stepSendFinal()
{
    AnchorState &a = activeAnchor();

    a.ts_rx = DW3000.readRXTimestamp();          // T4
    DW3000.ds_sendFrame(kFrameFinal);
    a.t_round = a.ts_rx - a.ts_tx;               // Ra = T4 - T1
    a.ts_tx   = DW3000.readTXTimestamp();        // T5
    a.t_reply = a.ts_tx - a.ts_rx;               // Da = T5 - T4

    stepStartMs = millis();
    twrStep = TwrStep::WaitReport;
}

// Έχουμε Ra, Da (tag) και Rb, Db (άγκυρα): υπολογισμός απόστασης
void stepCompute()
{
    AnchorState &a = activeAnchor();

    int rt = DW3000.ds_processRTInfo(a.t_round,                                 // Ra
                                     a.t_reply,                                 // Da
                                     DW3000.read(kRxBufferReg, kReportRbOfs),   // Rb
                                     DW3000.read(kRxBufferReg, kReportDbOfs),   // Db
                                     a.clk_ofs);

    a.raw_cm  = DW3000.convertToCM(rt);
    a.rssi    = DW3000.getSignalStrength();
    a.fp_rssi = DW3000.getFirstPathSignalStrength();

    if (rt != -1)
    {
        // Αν η άγκυρα είχε χαθεί, ο διάμεσος ξεκινά καθαρός, ώστε να μην
        // ανακατευτούν τιμές από την παλιά και τη νέα θέση.
        if (!isRecent(a))
            resetHistory(a);
        a.last_good_ms = millis();

        pushSample(a);
    }

#if DEBUG_SERIAL
    dumpDistances();
#endif

    if (allAnchorsReady())
        publishRanging(a.id);

    advanceAnchor();
    twrStep = TwrStep::SendPoll;
}

// ============================================================================
//  Εκκίνηση
// ============================================================================

void haltForever()
{
    while (true)
    {
    }
}

void uwbInit()
{
    DW3000.begin();
    DW3000.hardReset();
    delay(200);

    if (!DW3000.checkSPI())
    {
        Serial.println("[ERROR] No SPI communication with the DW3000!");
        haltForever();
    }

    while (!DW3000.checkForIDLE())
    {
        Serial.println("[ERROR] DW3000 not in IDLE (after hard reset)");
        delay(1000);
    }

    DW3000.softReset();
    delay(200);

    if (!DW3000.checkForIDLE())
    {
        Serial.println("[ERROR] DW3000 not in IDLE (after soft reset)");
        haltForever();
    }

    DW3000.init();
    DW3000.setupGPIO();
    DW3000.setTXAntennaDelay(kAntennaDelay);
    DW3000.setSenderID(kTagId);

    Serial.printf("[UWB] Tag %d ready - ranging with %d anchors\r\n", kTagId, kAnchorCount);
    Serial.print("[UWB] TX antenna delay: ");
    Serial.println(DW3000.getTXAntennaDelay());

    DW3000.configureAsTX();
    DW3000.clearSystemStatus();
}

void setup()
{
    Serial.begin(115200);

    initAnchorTable();
    Serial.printf("[INIT] %d anchors, IDs %d..%d\r\n",
                  kAnchorCount, kFirstAnchorId, kFirstAnchorId + kAnchorCount - 1);

    wifiConnect();
    uwbInit();

    // Το IMU ξεκινά τελευταίο, σε δικό του task στον πυρήνα 0
    imuReady = imuInit();
    if (imuReady)
        xTaskCreatePinnedToCore(imuWorker, "imu", 6144, NULL, 1, NULL, 0);
}

// ============================================================================
//  Κύριος βρόχος: ένα βήμα της μηχανής καταστάσεων ανά κλήση
// ============================================================================

void loop()
{
    if (twrStep == TwrStep::SendPoll)
        wifiKeepAlive();

    switch (twrStep)
    {
    case TwrStep::SendPoll:
        stepSendPoll();
        break;

    case TwrStep::WaitResponse:
        if (awaitFrame(kFrameResponse, "Response"))
            twrStep = TwrStep::SendFinal;
        break;

    case TwrStep::SendFinal:
        stepSendFinal();
        break;

    case TwrStep::WaitReport:
        if (awaitFrame(kFrameReport, "Report"))
        {
            activeAnchor().clk_ofs = DW3000.getRawClockOffset();
            twrStep = TwrStep::Compute;
        }
        break;

    case TwrStep::Compute:
        stepCompute();
        break;

    default:
        Serial.printf("[WARN] Unknown step %d - back to Poll\r\n", (int)twrStep);
        twrStep = TwrStep::SendPoll;
        break;
    }
}
