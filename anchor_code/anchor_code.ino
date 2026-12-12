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
 */

#include <Arduino.h>
#include <SPI.h>

#include "DW3000.h"

//working code
#define ANCHOR_ID 3
#define ANTENNA_DELAY 16450      // calibrated for existing hardware

#define RESPONSE_TIMEOUT_MS 10   // max wait for the Final after we sent the Response
#define IDLE_REARM_MS 1000       // re-arm the receiver if nothing at all was heard for this long
#define MAX_RETRIES 20           // consecutive Final timeouts before a full radio re-init

unsigned long last_ranging_time = 0; // start of the current wait for the Final
unsigned long last_rx_activity = 0;  // last time the receiver produced anything (frame or error)
int retry_count = 0;

static int rx_status;

static int curr_stage = 0;

static int t_roundB = 0;
static int t_replyB = 0;

static long long rx = 0;
static long long tx = 0;


// Full radio bring-up. Used by setup() AND by resetRadio():
// a soft reset wipes every register  the whole configuration must be written again.
bool configureRadio()
{
  DW3000.hardReset();
  delay(200);

  if (!DW3000.checkSPI())
  {
    Serial.println("[ERROR] Could not establish SPI Connection to DW3000!");
    return false;
  }

  while (!DW3000.checkForIDLE())
  {
    Serial.println("[ERROR] IDLE1 FAILED");
    delay(1000);
  }

  DW3000.softReset();
  delay(200);

  if (!DW3000.checkForIDLE())
  {
    Serial.println("[ERROR] IDLE2 FAILED");
    return false;
  }

  DW3000.init();
  DW3000.setupGPIO();
  DW3000.setTXAntennaDelay(ANTENNA_DELAY);
  DW3000.setSenderID(ANCHOR_ID);

  // sets anchro to mode (RX)
  DW3000.configureAsTX();
  DW3000.clearSystemStatus();
  DW3000.standardRX();

  last_rx_activity = millis();
  return true;
}

// helper function for softreset
// registers (no PLL/PGF calibration, default antenna delay, ...).
void resetRadio()
{
  Serial.println("[INFO] Full radio re-init...");
  if (!configureRadio())
  {
    Serial.println("[ERROR] Radio re-init failed!");
  }
  curr_stage = 0;
}

// Abort whatever the receiver is doing and listen again
void rearmRX()
{
  DW3000.forceTRXOff();
  DW3000.clearSystemStatus();
  DW3000.standardRX();
}

void setup()
{
  Serial.begin(115200);

  DW3000.begin();
  if (!configureRadio())
  {
    Serial.println("[ERROR] Radio setup failed");
    while (1);
  }

  Serial.print("> ANCHOR ");
  Serial.print(ANCHOR_ID);
  Serial.println(" - Ready for ranging <");
  Serial.print("Antenna delay set to: ");
  Serial.println(DW3000.getTXAntennaDelay());
  Serial.println("[INFO] Setup finished.");
}

void loop()
{
  // new poll message for the anchro ID
  if (curr_stage != 0 &&
      DW3000.receivedFrameSucc() == 1 && DW3000.ds_getStage() == 1 && DW3000.getDestinationID() == ANCHOR_ID)
  {
    curr_stage = 0; // stage 0 below handles this Poll (status flags are still set)
    t_roundB = 0;
    t_replyB = 0;
  }

  switch (curr_stage)
  {
  case 0: // Await ranging 
    rx_status = DW3000.receivedFrameSucc();

    if (rx_status == 1)
    {
      last_rx_activity = millis();
      DW3000.clearSystemStatus();

      if (DW3000.getDestinationID() != ANCHOR_ID)
      {
        DW3000.standardRX(); // not for us, keep listening
      }
      else if (DW3000.ds_isErrorFrame())
      {
        Serial.println("[WARNING] Received error frame!");
        DW3000.standardRX();
      }
      else if (DW3000.ds_getStage() != 1)
      {
        Serial.print("[WARNING] Unexpected stage: ");
        Serial.println(DW3000.ds_getStage());
        DW3000.ds_sendErrorFrame();
        DW3000.standardRX();
      }
      else
      {
        // Reply to whoever polled us, so Response/Report carry the tag's ID as destination
        DW3000.setDestinationID(DW3000.getSenderID());
        t_roundB = 0;
        t_replyB = 0;
        curr_stage = 1; // Move to send response
      }
    }
    else if (rx_status == 2)
    {
      // FIX: after an RX error the DW3000 turns its receiver off.
    
      last_rx_activity = millis();
      DW3000.clearSystemStatus();
      DW3000.standardRX();
    }
    else if (millis() - last_rx_activity > IDLE_REARM_MS)
    {
      
      // Safety net: if nothing at all was heard for a while, make sure we are really listening.
      rearmRX();
      last_rx_activity = millis();
    }
    break;

  case 1: // Ranging received. Sending response 
    DW3000.ds_sendFrame(2);  // Sends "Response" (Stage 2)

    rx = DW3000.readRXTimestamp(); // T2 (Time Poll Arrived)
    tx = DW3000.readTXTimestamp(); // T3 (Time Response Sent)

    t_replyB = tx - rx;            // Db = T3 - T2 (int cast also handles 40-bit wrap)
    curr_stage = 2;                // Move to wait for Final
    last_ranging_time = millis();  // Start Final timeout
    break;

  case 2: // Awaiting Final 
    rx_status = DW3000.receivedFrameSucc();

    if (rx_status == 1)
    {
      last_rx_activity = millis();
      DW3000.clearSystemStatus();

      if (DW3000.getDestinationID() != ANCHOR_ID)
      {
        
        DW3000.standardRX();
      }
      else if (DW3000.ds_isErrorFrame())
      {
        Serial.println("[WARNING] Received error frame!");
        curr_stage = 0;
        DW3000.standardRX();
      }
      else if (DW3000.ds_getStage() != 3)
      {
        Serial.print("[WARNING] Unexpected stage: ");
        Serial.println(DW3000.ds_getStage());
        DW3000.ds_sendErrorFrame();
        DW3000.standardRX();
        curr_stage = 0;
      }
      else
      {
        retry_count = 0; // Reset on successful exchange
        curr_stage = 3;  // Move to calculate and report
      }
    }
    else if (rx_status == 2)
    {
      
      last_rx_activity = millis();
      DW3000.clearSystemStatus();
      DW3000.standardRX();
      curr_stage = 0;
    }
    else if (millis() - last_ranging_time > RESPONSE_TIMEOUT_MS)
    {
      if (++retry_count > MAX_RETRIES)
      {
        Serial.println("[ERROR] Too many consecutive timeouts, re-initialising radio");
        retry_count = 0;
        resetRadio();
      }
      else
      {
        rearmRX();
      }
      curr_stage = 0;
    }
    break;

  case 3: // Final received. Sending information frame 
    rx = DW3000.readRXTimestamp(); // T6 (Time Final Arrived)
    t_roundB = rx - tx;            // Rb = T6 - T3
    DW3000.ds_sendRTInfo(t_roundB, t_replyB);  // Report: Rb (bytes 4-7), Db (bytes 8-11)

    curr_stage = 0;
    DW3000.standardRX(); // mode full receiving
    break;

  default:
    Serial.print("[ERROR] Entered unknown stage (");
    Serial.print(curr_stage);
    Serial.println("). Reverting back to stage 0");

    curr_stage = 0;
    DW3000.standardRX();
    break;
  }
}
