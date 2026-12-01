#if WIFI_ENABLED && WEB_RC_ENABLED

#include <WiFiUdp.h>
#include <math.h>

static WiFiUDP sparcUdp;
static const uint16_t SPARC_UDP_PORT = 4210;
static uint16_t sparcTelemSeq = 0;
static unsigned long sparcLastTelemMs = 0;

static bool sparcMotorTestActive = false;
static unsigned long sparcLastTestMs = 0;
static float sparcTestMotors[4] = {0, 0, 0, 0};

static uint8_t sparcXor8(const uint8_t *buf, int len) {
    uint8_t c = 0;
    for (int i = 0; i < len; i++) c ^= buf[i];
    return c;
}

void setupSparcBridge() {
    sparcUdp.begin(SPARC_UDP_PORT);
    print("SPARC UDP Bridge (WebRC STAB + Brushed Test) listening on port 4210\n");
}

void applySparcMotorTest() {
    if (sparcMotorTestActive) {
        if (millis() - sparcLastTestMs > 500) {
            sparcMotorTestActive = false;
            for (int i = 0; i < 4; i++) motors[i] = 0.0f;
        } else {
            for (int i = 0; i < 4; i++) motors[i] = sparcTestMotors[i];
        }
    }
}

void loopSparcBridge() {
    extern bool imuOK;
    int pktLen = sparcUdp.parsePacket();
    if (pktLen == 14) {
        uint8_t pkt[14];
        sparcUdp.read(pkt, 14);
        if (pkt[0] == 0xA5 && pkt[1] == 0x5A && sparcXor8(pkt, 13) == pkt[13]) {
            uint16_t seq   = pkt[2] | (pkt[3] << 8);
            uint8_t  flags = pkt[4];
            uint16_t ch0   = pkt[5] | (pkt[6] << 8);
            int16_t  ch1   = (int16_t)(pkt[7]  | (pkt[8]  << 8));
            int16_t  ch2   = (int16_t)(pkt[9]  | (pkt[10] << 8));
            int16_t  ch3   = (int16_t)(pkt[11] | (pkt[12] << 8));

            bool wantArm  = (flags & 0x01) != 0;
            bool wantTest = (flags & 0x20) != 0;

            if (wantTest) {
                armed = false;
                sparcMotorTestActive = true;
                sparcLastTestMs = millis();
                sparcTestMotors[3] = constrain(ch0 / 1000.0f, 0.0f, 0.85f); // M1 = FL
                sparcTestMotors[0] = constrain(ch1 / 1000.0f, 0.0f, 0.85f); // M2 = RL
                sparcTestMotors[1] = constrain(ch2 / 1000.0f, 0.0f, 0.85f); // M3 = RR
                sparcTestMotors[2] = constrain(ch3 / 1000.0f, 0.0f, 0.85f); // M4 = FR
                webRCLastUpdate = millis();
                webRCUpdated = true;
            } else {
                sparcMotorTestActive = false;
                for (int i = 0; i < 4; i++) sparcTestMotors[i] = 0.0f;

                if (wantArm) {
                    mode  = imuOK ? STAB : RAW; // Có IMU thì bay tự cân bằng STAB giống Web RC
                    armed = true;
                } else {
                    armed = false;
                }

                // Quy đổi sang đúng thang [-100, +100] của setWebRCInput()
                float wThr   = constrain((ch0 / 5.0f) - 100.0f, -100.0f, 100.0f);
                float wRoll  = constrain(ch1 / 5.0f, -100.0f, 100.0f);
                float wPitch = constrain(ch2 / 5.0f, -100.0f, 100.0f);
                float wYaw   = constrain(ch3 / 5.0f, -100.0f, 100.0f);
                setWebRCInput(wRoll, wPitch, wYaw, wantArm ? wThr : -100.0f, 0);
            }

            uint8_t ack[6];
            ack[0] = 0xB5;
            ack[1] = 0x5B;
            ack[2] = seq & 0xFF;
            ack[3] = (seq >> 8) & 0xFF;
            ack[4] = (armed ? 0x01 : 0x00) | (sparcMotorTestActive ? 0x20 : 0x00) | (1 << 2);
            ack[5] = sparcXor8(ack, 5);
            sparcUdp.beginPacket(sparcUdp.remoteIP(), sparcUdp.remotePort());
            sparcUdp.write(ack, 6);
            sparcUdp.endPacket();

            unsigned long nowMs = millis();
            if (nowMs - sparcLastTelemMs >= 20) {
                sparcLastTelemMs = nowMs;
                float qw = attitude.w, qx = attitude.x, qy = attitude.y, qz = attitude.z;
                float rRad = atan2f(2.0f * (qw * qx + qy * qz), 1.0f - 2.0f * (qx * qx + qy * qy));
                float sinp = constrain(2.0f * (qw * qy - qz * qx), -1.0f, 1.0f);
                float pRad = asinf(sinp);
                float yRad = atan2f(2.0f * (qw * qz + qx * qy), 1.0f - 2.0f * (qy * qy + qz * qz));

                int16_t  rDeg  = (int16_t)(rRad * 5729.578f);
                int16_t  pDeg  = (int16_t)(pRad * 5729.578f);
                float    yDegF = fmodf(yRad * 57.29578f + 360.0f, 360.0f);
                uint16_t yDeg  = (uint16_t)(yDegF * 100.0f);

                int16_t  gp    = (int16_t)(rates.x * 572.9578f);
                int16_t  gq    = (int16_t)(rates.y * 572.9578f);
                int16_t  gr    = (int16_t)(rates.z * 572.9578f);
                uint16_t accMg = (uint16_t)(sqrtf(acc.x * acc.x + acc.y * acc.y + acc.z * acc.z) / 9.81f * 1000.0f);

                uint8_t tm[26];
                tm[0] = 0xB6; tm[1] = 0x6B;
                sparcTelemSeq++;
                tm[2] = sparcTelemSeq & 0xFF; tm[3] = (sparcTelemSeq >> 8) & 0xFF;
                tm[4] = imuOK ? 0x29 : 0x00;
                tm[5] = 0; tm[6] = 0;
                tm[7] = rDeg & 0xFF; tm[8] = (rDeg >> 8) & 0xFF;
                tm[9] = pDeg & 0xFF; tm[10] = (pDeg >> 8) & 0xFF;
                tm[11] = yDeg & 0xFF; tm[12] = (yDeg >> 8) & 0xFF;
                tm[13] = 0xFF; tm[14] = 0xFF;
                tm[15] = gp & 0xFF; tm[16] = (gp >> 8) & 0xFF;
                tm[17] = gq & 0xFF; tm[18] = (gq >> 8) & 0xFF;
                tm[19] = gr & 0xFF; tm[20] = (gr >> 8) & 0xFF;
                tm[21] = accMg & 0xFF; tm[22] = (accMg >> 8) & 0xFF;
                tm[23] = 0xC4; tm[24] = 0x09;
                tm[25] = sparcXor8(tm, 25);

                sparcUdp.beginPacket(sparcUdp.remoteIP(), sparcUdp.remotePort());
                sparcUdp.write(tm, 26);
                sparcUdp.endPacket();
            }
        }
    }
}

#endif // WIFI_ENABLED && WEB_RC_ENABLED