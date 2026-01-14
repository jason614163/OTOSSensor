#include "SparkFun_Qwiic_OTOS_Arduino_Library.h"
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <math.h>  // for sqrtf, fabsf

// ===================== Constants =====================
const int SD_CS_PIN = 4;
const unsigned long SAMPLE_PERIOD_MS = 20;  // 50 Hz
const int FLUSH_INTERVAL = 20;              // flush every 20 samples

// Wrap behavior you observed: ~ +/-393 inches (about 10 meters)
const float POS_WRAP_HALF_IN = 393.7008f;   // inches
const float POS_WRAP_SPAN_IN = 787.4016f;   // inches

// Heading wrap (degrees)
const float HEADING_WRAP_HALF_DEG = 180.0f;
const float HEADING_WRAP_SPAN_DEG = 360.0f;

// Optional “best of both worlds”: recenter sensor when stopped ~1s
#define ENABLE_RECENTER_WHEN_STOPPED 0

// Stop detection thresholds (tweak if needed)
const float STOP_DX_IN = 0.02f;     // inches per sample
const float STOP_DY_IN = 0.02f;     // inches per sample
const float STOP_DH_DEG = 0.20f;    // degrees per sample
const uint16_t STOP_SAMPLES_TO_RECENTER = 50; // 50 samples @ 50 Hz = 1 second

// ===================== Objects =====================
QwiicOTOS myOtos;
File dataFile;

// ===================== Timing =====================
unsigned long lastSampleTime = 0;
uint16_t sampleCount = 0;

// ===================== Tracking (software continuous pose) =====================
bool havePrev = false;
sfe_otos_pose2d_t prevPos;

float x_cont = 0.0f;
float y_cont = 0.0f;
float h_cont = 0.0f;

float dist_in = 0.0f;        // cumulative inches traveled

uint16_t stoppedCount = 0;

// ===================== Helpers =====================
static float unwrapDeltaPosition(float d)
{
    if (d > POS_WRAP_HALF_IN)  d -= POS_WRAP_SPAN_IN;
    if (d < -POS_WRAP_HALF_IN) d += POS_WRAP_SPAN_IN;
    return d;
}

static float unwrapDeltaHeading(float d)
{
    if (d > HEADING_WRAP_HALF_DEG)  d -= HEADING_WRAP_SPAN_DEG;
    if (d < -HEADING_WRAP_HALF_DEG) d += HEADING_WRAP_SPAN_DEG;
    return d;
}

// ===================== Setup =====================
void setup()
{
    Serial.begin(115200);
    while (!Serial);

    Serial.println("OTOS + SD Logger (50 Hz, timestamped, UNWRAPPED)");

    Wire.begin();

    // ----- OTOS Init -----
    while (!myOtos.begin())
    {
        Serial.println("OTOS not connected!");
        delay(1000);
    }
    Serial.println("OTOS connected.");

    Serial.println("Place OTOS flat and press any key to calibrate...");
    while (Serial.available()) Serial.read();
    while (!Serial.available());

    myOtos.calibrateImu();
    myOtos.resetTracking();

    // Initialize prev pose after reset
    sfe_otos_pose2d_t pos0;
    myOtos.getPosition(pos0);
    prevPos = pos0;
    havePrev = true;

    x_cont = pos0.x;
    y_cont = pos0.y;
    h_cont = pos0.h;
    dist_in = 0.0f;

    // ----- SD Init -----
    Serial.print("Initializing SD card...");
    if (!SD.begin(SD_CS_PIN))
    {
        Serial.println(" FAILED!");
        while (1);
    }
    Serial.println(" OK.");

    dataFile = SD.open("log.csv", FILE_WRITE);
    if (!dataFile)
    {
        Serial.println("Error opening log.csv");
        while (1);
    }

    // CSV header (continuous pose + distance)
    dataFile.println("time_ms,x_inches,y_inches,heading_deg,distance_inches");
    dataFile.flush();

    Serial.println("Logging started...");
}

// ===================== Loop =====================
void loop()
{
    unsigned long now = millis();

    if (now - lastSampleTime >= SAMPLE_PERIOD_MS)
    {
        lastSampleTime = now;

        sfe_otos_pose2d_t pos;
        myOtos.getPosition(pos);

        if (havePrev)
        {
            float dx = pos.x - prevPos.x;
            float dy = pos.y - prevPos.y;
            float dh = pos.h - prevPos.h;

            dx = unwrapDeltaPosition(dx);
            dy = unwrapDeltaPosition(dy);
            dh = unwrapDeltaHeading(dh);

            // Integrate pose
            x_cont += dx;
            y_cont += dy;
            h_cont += dh;

            // Integrate cumulative distance traveled (path length)
            dist_in += sqrtf((dx * dx) + (dy * dy));

#if ENABLE_RECENTER_WHEN_STOPPED
            if (fabsf(dx) <= STOP_DX_IN && fabsf(dy) <= STOP_DY_IN && fabsf(dh) <= STOP_DH_DEG)
            {
                if (stoppedCount < 65535) stoppedCount++;
            }
            else
            {
                stoppedCount = 0;
            }

            if (stoppedCount >= STOP_SAMPLES_TO_RECENTER)
            {
                sfe_otos_pose2d_t zeroPose;
                zeroPose.x = 0.0f;
                zeroPose.y = 0.0f;
                zeroPose.h = 0.0f;

                myOtos.setPosition(zeroPose);

                prevPos = zeroPose;
                stoppedCount = 0;
            }
            else
#endif
            {
                prevPos = pos;
            }
        }
        else
        {
            prevPos = pos;
            havePrev = true;
            x_cont = pos.x;
            y_cont = pos.y;
            h_cont = pos.h;
            dist_in = 0.0f;
        }

        // Write CSV row
        dataFile.print(now);
        dataFile.print(",");
        dataFile.print(x_cont, 6);
        dataFile.print(",");
        dataFile.print(y_cont, 6);
        dataFile.print(",");
        dataFile.print(h_cont, 6);
        dataFile.print(",");
        dataFile.println(dist_in, 6);

        // Optional serial output
        Serial.print(now); Serial.print(",");
        Serial.print(x_cont); Serial.print(",");
        Serial.print(y_cont); Serial.print(",");
        Serial.print(h_cont); Serial.print(",");
        Serial.println(dist_in);

        // Flush every 20 samples
        sampleCount++;
        if (sampleCount >= FLUSH_INTERVAL)
        {
            dataFile.flush();
            sampleCount = 0;
        }
    }
}
