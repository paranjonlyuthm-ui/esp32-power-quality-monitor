// Stage 35 Rev12 Rev8: LSQ-inspired 1024-point zero-padded FFT H1-H9 harmonic peaks, based on Rev6 combined firmware.
// Original o,t,b,c,d,x commands, sensors, timing and report fault names retained.
// Forward declarations for Arduino IDE automatic prototype generation.
struct Stats;
struct SimState; // Arduino auto-prototype type declaration.
struct Telemetry;

/*
 UTHM MP2 - Stage 35 Rev12: Fault-Type Classification + Noise-Safe Current (derived from Stage 33 Rev1)
 SOURCE PROVENANCE: Stage_32C_THD_Investigation_Rev1.ino.
 Stage 32E source is unavailable; this is NOT a reconstruction of Stage 32E.
 Algorithms and numerical thresholds retained from Stage 32C Rev1.
 Stage 34 Rev2 requires compilation and ESP32 hardware verification before formal testing.
 Original Stage 32C source remains unchanged.
 GPIO34 ZMPT101B (conditioned); GPIO35 ACS712-5A (conditioned).
 Target 1000 sample PAIRS/s, 256 pairs/frame; sampling core 1, reporting core 0.

 Voltage calibration: 1.02417 V / ADC RMS count (Stage 30G verification).
 Current has a PROVISIONAL fan-specific calibration from three DMM reference
 measurements (0.14, 0.15, 0.15 A); accuracy target not yet validated.
 Absolute overcurrent is EXPERIMENTAL, not a validated protection function.

 SAFETY: Start with GOTT output OFF. Energize only an independently checked,
 enclosed, protected AC test rig operated by a qualified person. Do not touch
 live wiring. Do not connect mains to ESP32 ADC. Do not defeat protective earth.
*/
#include <Arduino.h>
#include <math.h>
#include "esp_timer.h"

// Stage 35 Rev6: use credentials from the independently successful Blynk test.
// CHANGES FROM REV5: add explicit credential checks and network connection progress.
// The continuous priority-2 Core 1 sampler can starve setup() if created
// before network task creation. Keep Rev4 diagnostics and timeout.
// Sampling, RMS, ZCD, alarms and calibration math unchanged; FFT now has spectral noise-floor correction.
// Local validation defaults network OFF; flip all three ENABLED macros to 1 for IoT verification.
#define WIFI_ENABLED 0
#define BLYNK_ENABLED 0
#if BLYNK_ENABLED && !WIFI_ENABLED
#error "Blynk requires Wi-Fi"
#endif
#if WIFI_ENABLED
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
// Supply credentials locally; never publish a firmware containing real credentials.
static const char* WIFI_SSID = "REPLACE_WIFI_SSID";
static const char* WIFI_PASSWORD = "REPLACE_WIFI_PASSWORD";
#endif
#if BLYNK_ENABLED
// Install Blynk library and set these values before enabling.
#define BLYNK_TEMPLATE_ID "REPLACE_TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "MP Power Quality"
#define BLYNK_AUTH_TOKEN "REPLACE_AUTH_TOKEN"
#include <BlynkSimpleEsp32.h>
#endif

// Google Sheets: existing Apps Script doPost(e) uses {token, rows:[...]}.
// Configure locally. Do not publish URL or token. Rotate exposed token first.
#define SHEETS_ENABLED 0
#if SHEETS_ENABLED && !WIFI_ENABLED
#error "Google Sheets requires Wi-Fi"
#endif
#if SHEETS_ENABLED
static const char* SHEETS_URL="https://script.google.com/macros/s/REPLACE_DEPLOYMENT_ID/exec";
static const char* SHEETS_TOKEN="REPLACE_NEW_SHEETS_TOKEN";
static constexpr uint32_t SHEETS_INTERVAL_MS=10000;
// The report task sets this via the one-shot 'g' Serial command.
// Only sheetsTask consumes it; no sensor algorithm changes.
static volatile bool sheetsIntegrationTestRequested=false;
// HTTPS certificate validation is disabled for this bench prototype ONLY;
// move to pinned/trusted root CA validation before sensitive deployment.
#endif

static constexpr uint8_t PIN_V=34, PIN_I=35;
static constexpr uint32_t SAMPLE_HZ=1000;
static constexpr int64_t PERIOD_US=1000000LL/SAMPLE_HZ;
static constexpr size_t N=256;
static constexpr uint32_t PRINT_EVERY=4;
// Provisional constants; voltage DMM reference and current accuracy validation pending.
static constexpr double V_PER_COUNT=1.02417;
// A / noise-corrected ADC RMS signal count. Zero disables ampere claims.
static constexpr double I_AMPS_PER_SIGNAL_COUNT=0.0079; // PROVISIONAL: re-derived from clamp comparison 19 Nov 2026
static constexpr double RATED_CURRENT_A=0.150; // Measured full-speed (speed 3) fan current, UT203+ clamp; OC limit = 0.142 x 1.20 = 0.170 A. Nameplate 0.25 A not reachable by blade restriction. Chapter 3 deviation entry required.
static constexpr double OVERCURRENT_RATIO=1.20;
static constexpr double OV_TRIP_V=250.0, OV_CLEAR_V=245.0;
static constexpr uint8_t OV_CONFIRM_FRAMES=2;
static constexpr double FREQ_LOW_HZ=49.0, FREQ_HIGH_HZ=51.0;
static constexpr uint8_t FREQ_CONFIRM_FRAMES=2;
static constexpr uint8_t THD_CONFIRM_REPORTS=2;
static constexpr uint8_t OVERCURRENT_CONFIRM_FRAMES=3;
// Stage 31A observed no-load baseline roughly 6 counts. For a rough
// noise-corrected CURRENT SIGNAL INDEX only; not a physical calibration.
static constexpr double I_NOLOAD_COUNTS=6.0;
// Voltage thresholds carried forward from Stage 30I.
static constexpr double UV_TRIP_V=210.0, UV_CLEAR_V=215.0;
static constexpr uint8_t UV_CONFIRM_FRAMES=2;
// Diagnostic load indicator only, not a calibrated current fault threshold.
// Revised after Stage 31C real Speed 1 test: sustained 12.7-16.2 counts,
// while OFF is usually 5-7 counts with intermittent spikes.
// 3 consecutive 256 ms frames help reject isolated spikes.
// These thresholds are experimental for this fan only.
static constexpr double LOAD_ON_COUNTS=11.5;
static constexpr double LOAD_OFF_COUNTS=9.0;
static constexpr uint8_t LOAD_CONFIRM_FRAMES=3;
static constexpr double SUPPLY_PRESENT_V=100.0;
static constexpr bool OC_TEST_ENABLED=true;
// Experimental RELATIVE current anomaly monitoring (not amperes).
// Manual baseline: send 'b' via Serial Monitor at a steady fan speed.
// Arm with 'a'; disarm with 'd'. Re-baseline for a different speed.
static constexpr double OVER_RATIO=1.20;
static constexpr double UNDER_RATIO=0.80;
static constexpr uint8_t CURRENT_CONFIRM_FRAMES=20; // 5.12 s at 256 ms/frame
static constexpr uint8_t BASELINE_FRAMES=20;
static constexpr double MIN_BASELINE_SIGNAL=8.0; // counts, fan-specific
// Stage 32A: positive-going voltage zero crossings, sample-index interpolation.
// ZCD is an estimate at 1 kHz, NOT a calibrated frequency reference.
static constexpr double ZCD_HYST_COUNTS=8.0;
static constexpr double ZCD_MIN_PERIOD_SAMPLES=18.0; // reject false/glitch crossings
static constexpr double ZCD_MAX_PERIOD_SAMPLES=22.0; // expected 45.5-55.6 Hz
static constexpr uint8_t FREQ_AVG_PERIODS=8;
static constexpr uint32_t FREQ_STALE_SAMPLES=512; // do not use stale estimates
// Rev5: FFT harmonic-band analysis; H1-H9 at nominal 50 Hz.
// Voltage THD is INDICATIVE ONLY until verified with a reference instrument.
// 9th harmonic at 50 Hz is 450 Hz, below the 500 Hz Nyquist limit.
static constexpr double THD_INDICATIVE_LIMIT_PCT=8.0;
// HISTORICAL LSQ data, NOT a valid FFT baseline; previous test log:
// 5.963, 5.667, 7.272, 5.927, 6.128, 5.761, 6.386, 7.469, 5.454 (%).
// LSQ median = 5.963%; DO NOT apply it to a different FFT algorithm.
// Simple scalar subtraction is an EXPERIMENTAL BASELINE ESTIMATE, NOT
// actual calibrated mains THD, harmonic-by-harmonic correction, or proof of accuracy.
// Retain RAW reading for transparency. Confirmed PHYSICAL THD faults remain disabled.
static constexpr double THD_PRIOR_FAN_OFF_BASELINE_PCT=0.000; // FFT BASELINE UNCALIBRATED: LSQ median 5.963% NOT transferable
static double thdBaselineAdjusted(double rawPct) {
  return isfinite(rawPct) ? fmax(0.0,rawPct-THD_PRIOR_FAN_OFF_BASELINE_PCT) : NAN;
}
static constexpr double THD_MIN_VRMS=210.0;

// Stage 35 telemetry: the report task publishes a small immutable snapshot;
// the network task owns ALL Blynk/Wi-Fi calls, never the sampler.
struct Telemetry {
  uint32_t frame, timestampMs, missed, dropped, maxLateUs;
  float volts, amps, freq, thd;
  bool valid, present, load, uv, ov, oc, freqFault, thdIndicativeFault;
  bool armed, learning, baselineReady;
  bool injected; // TRUE only in explicit Serial simulation snapshots.
  uint8_t relativeState; // 0=NORMAL, 1=OVER, 2=UNDER
};
static Telemetry latestTelemetry={};
static portMUX_TYPE telemetryMux=portMUX_INITIALIZER_UNLOCKED;
static uint32_t telemetryUpdates=0;

// Table 4.1 (report): exactly five report-defined fault categories.
// Column C / Blynk V13: primary fault type, or "Multiple Faults".
// Column I / Blynk V14: FULL names of every simultaneously detected fault.
// Current OC threshold and THD estimate remain PROVISIONAL / INDICATIVE.
// Experimental relative-current alarms are diagnostics, not a sixth fault type.
static String detectedFaultNames(const Telemetry &t) {
  if(!t.valid) return "Not Ready";
  if(!t.present || !isfinite(t.freq)) return "Not Ready";
  if(t.missed || t.dropped) return "Not Ready";
  String names;
  auto add=[&names](const char* label) {
    if(names.length()) names += " | ";
    names += label;
  };
  if(t.uv) add("Undervoltage");
  if(t.ov) add("Overvoltage");
  if(t.oc) add("Overcurrent");
  if(t.freqFault) add("Frequency Deviation");
  if(t.injected && t.thdIndicativeFault) add("Excessive THD"); // physical THD remains indicative only
  return names.length() ? names : String("Normal");
}
static String faultType(const Telemetry &t) {
  const String names=detectedFaultNames(t);
  if(names.indexOf(" | ")>=0) return "Multiple Faults";
  return names;
}
// Retain the existing function/API name to avoid changing the JSON schema;
// the value now contains readable full names, NOT abbreviations.
static String faultCodes(const Telemetry &t) {
  return detectedFaultNames(t);
}

// Rev12: cloud-only simulation. Never changes the sampler, physical faults or raw telemetry.
// Each accepted command generates ONE separately labelled synthetic Sheets row.
// 'b' is HYBRID: requires a currently confirmed physical undervoltage; ONLY THD is injected.
// Other software cases use test-only values and do not represent measured AC inputs.
enum SimMode : uint8_t { SIM_NONE=0, SIM_OV, SIM_THD, SIM_B, SIM_C, SIM_D };
struct SimState {
  uint8_t mode;
  uint32_t seq, startedMs;
  Telemetry snapshot;
  bool pendingSheet;
};
static SimState simState={};
static portMUX_TYPE simMux=portMUX_INITIALIZER_UNLOCKED;
static constexpr uint32_t SIM_DURATION_MS=10000;
static uint32_t simSequence=0;
// THD fault limit remains STRICTLY > 8.0%.
// Each accepted new simulation for t/b/c/d increases its own injected THD:
// 8.5 -> 9.0 -> 9.5 -> 10.0 -> 10.5 -> 11.0 -> 11.5% (then stays 11.5%); fault threshold >8.0%
// Each command has an independent progression; x stops but does not reset it.
static constexpr float SIM_THD_LEVELS_PCT[]={8.5f,9.0f,9.5f,10.0f,10.5f,11.0f,11.5f};
static constexpr uint8_t SIM_THD_LEVEL_COUNT=sizeof(SIM_THD_LEVELS_PCT)/sizeof(SIM_THD_LEVELS_PCT[0]);
static uint8_t simThdNextStep[SIM_D+1]={};
static bool simulationHasInjectedThd(uint8_t mode) {
  return mode==SIM_THD || mode==SIM_B || mode==SIM_C || mode==SIM_D;
}
static const char* simTrialPrefix(uint8_t mode) {
  switch(mode) {
    case SIM_OV:return "SIM_OV";
    case SIM_THD:return "SIM_THD";
    case SIM_B:return "HYBRID_B";
    case SIM_C:return "SIM_C";
    case SIM_D:return "SIM_D";
    default:return "SIM_UNKNOWN";
  }
}
static Telemetry makeSimulationTelemetry(uint8_t mode, const Telemetry &actual, float injectedThdPct) {
  Telemetry t={};
  t.frame=actual.frame;
  t.timestampMs=millis();
  t.valid=true;t.present=true;t.load=true;t.injected=true;
  t.volts=230.0f;t.amps=0.12f;t.freq=50.0f;t.thd=2.0f; // nominal injected current must stay BELOW the 0.170 A OC limit
  if(mode==SIM_OV) t.volts=255.0f;
  if(mode==SIM_THD) t.thd=injectedThdPct;
  if(mode==SIM_B) {
    // Physical undervoltage, *synthetic* THD only; gate checked at command time.
    t.volts=actual.volts;t.amps=0.12f;t.freq=50.0f;t.thd=injectedThdPct;
  }
  if(mode==SIM_C) {t.freq=48.0f;t.thd=injectedThdPct;}
  if(mode==SIM_D) {
    // Four LOGICALLY POSSIBLE flags; UV and OV cannot be simultaneous for one Vrms.
    t.volts=200.0f;t.amps=0.35f;t.freq=48.0f;t.thd=injectedThdPct;
  }
  // Derive cloud-test fault flags from the SAME report thresholds.
  // Physical algorithm debounce and detection latency are NOT exercised here.
  t.uv=t.volts<UV_TRIP_V;
  t.ov=t.volts>OV_TRIP_V;
  t.oc=t.amps>RATED_CURRENT_A*OVERCURRENT_RATIO;
  t.freqFault=(t.freq<FREQ_LOW_HZ || t.freq>FREQ_HIGH_HZ);
  t.thdIndicativeFault=t.thd>THD_INDICATIVE_LIMIT_PCT;
  if(mode==SIM_B) t.uv=actual.uv;
  // For a THD-only and OV-only cloud check, retain nominal 0.25 A and 230V.
  return t;
}
static void startSimulation(uint8_t mode) {
  Telemetry actual;
  uint32_t updates;
  portENTER_CRITICAL(&telemetryMux);
  actual=latestTelemetry; updates=telemetryUpdates;
  portEXIT_CRITICAL(&telemetryMux);
  if(mode==SIM_B && !(updates>0 && actual.valid && actual.present &&
      isfinite(actual.freq) && actual.uv && actual.missed==0 && actual.dropped==0)) {
    Serial.println("SIM | REJECTED | Scenario B needs VERIFIED PHYSICAL undervoltage first; only THD is synthetic");
    return;
  }
  SimState prior;
  portENTER_CRITICAL(&simMux);prior=simState;portEXIT_CRITICAL(&simMux);
  if(prior.pendingSheet) {
    Serial.println("SIM | BUSY | previous synthetic row still pending Sheets delivery");
    return;
  }
  if(prior.mode!=SIM_NONE && millis()-prior.startedMs<SIM_DURATION_MS) {
    Serial.println("SIM | BUSY | send 'x' to stop current simulation or allow 10 s timeout");
    return;
  }
  float injectedThdPct=2.0f; // nominal background in overvoltage-only simulation
  if(simulationHasInjectedThd(mode)) {
    const uint8_t index=simThdNextStep[mode];
    injectedThdPct=SIM_THD_LEVELS_PCT[index];
    if(index<SIM_THD_LEVEL_COUNT-1) simThdNextStep[mode]=index+1;
  }
  SimState next={};next.mode=mode;next.seq=++simSequence;next.startedMs=millis();
  next.snapshot=makeSimulationTelemetry(mode,actual,injectedThdPct);next.pendingSheet=(SHEETS_ENABLED!=0);
  portENTER_CRITICAL(&simMux);simState=next;portEXIT_CRITICAL(&simMux);
  Serial.printf("SIM | START | %s_%03lu | 10 seconds | %s | injected_THD=%.1f%% | THD_limit=8.0%% | SOFTWARE/HYBRID NOT PHYSICAL PROOF\n",
    simTrialPrefix(mode),(unsigned long)next.seq,detectedFaultNames(next.snapshot).c_str(),(double)next.snapshot.thd);
}
static bool getActiveSimulation(SimState &out) {
  portENTER_CRITICAL(&simMux);out=simState;portEXIT_CRITICAL(&simMux);
  return out.mode!=SIM_NONE && millis()-out.startedMs<SIM_DURATION_MS;
}
static void stopSimulation() {
  portENTER_CRITICAL(&simMux);
  // Keep the mode in the queued record; expiration prevents overlay after 10s.
  simState.startedMs=millis()-SIM_DURATION_MS-1;
  portEXIT_CRITICAL(&simMux);
  Serial.println("SIM | STOP | live sensor monitoring resumed; queued Sheets event retained");
}

#if SHEETS_ENABLED
// The Sheet's Trials schema is intentionally preserved: 15 columns A:O.
// Trial, onset delay and reference values are NOT invented by firmware.
static void sheetsTask(void*) {
  Serial.println("SHEETS TASK | STARTED | explicit Apps Script redirect diagnostics");
  uint32_t lastTry=millis();
  uint32_t lastSentFrame=0;
  const bool configured=
    strncmp(SHEETS_URL,"https://script.google.com/macros/s/",35)==0 &&
    strstr(SHEETS_URL,"/exec")!=nullptr &&
    strcmp(SHEETS_TOKEN,"REPLACE_NEW_SHEETS_TOKEN")!=0 && strlen(SHEETS_TOKEN)>0;
  if(!configured) Serial.println("SHEETS CONFIG | MISSING URL or token; Sheets task idle");
  for(;;) {
    const uint32_t now=millis();
    SimState queuedSim;
    portENTER_CRITICAL(&simMux);queuedSim=simState;portEXIT_CRITICAL(&simMux);
    if(now-lastTry>=SHEETS_INTERVAL_MS || sheetsIntegrationTestRequested || (queuedSim.pendingSheet && now-lastTry>=2000)) {
      lastTry=now;
      if(!configured || WiFi.status()!=WL_CONNECTED) {
        if(!configured && sheetsIntegrationTestRequested) {
          __atomic_store_n(&sheetsIntegrationTestRequested, false, __ATOMIC_RELEASE);
          Serial.println("SHEETS | TEST BLOCKED | set Apps Script URL and token");
        } else if(configured && sheetsIntegrationTestRequested) {
          __atomic_store_n(&sheetsIntegrationTestRequested, false, __ATOMIC_RELEASE);
          Serial.println("SHEETS | TEST BLOCKED | WiFi not connected; send g again when connected");
        } else if(configured) Serial.println("SHEETS | SKIP | WiFi not connected");
      } else {
        Telemetry t;
        uint32_t updates;
        portENTER_CRITICAL(&telemetryMux);
        t=latestTelemetry;
        updates=telemetryUpdates;
        portEXIT_CRITICAL(&telemetryMux);
        // Do not log supply-OFF noise: require a stable, valid voltage waveform
        // with a usable zero-crossing frequency estimate. No fake fault trials.
        const bool testRequest = __atomic_exchange_n(&sheetsIntegrationTestRequested, false, __ATOMIC_ACQ_REL);
        const bool simRequest = !testRequest && queuedSim.pendingSheet;
        const bool ready=updates>0 && t.frame!=lastSentFrame &&
          now-t.timestampMs<3000 && t.valid && t.present &&
          t.missed==0 && t.dropped==0 && isfinite(t.freq) &&
          t.freq>=45.0f && t.freq<=55.0f;
        if(!ready && !testRequest && !simRequest) {
          Serial.println("SHEETS | SKIP | measurement not ready (no valid waveform / supply OFF)");
        } else {
          // This endpoint is a PRIVATE deployment; rotate exposed secret first.
          String body;
          body.reserve(420);
          body="{\"token\":\"";
          body+=SHEETS_TOKEN;
          if(testRequest) {
            // Clearly labelled synthetic test: NOT a real measurement/fault.
            body+="\",\"rows\":[{\"trial\":\"INTEGRATION_TEST\",\"type\":\"SYNTHETIC_TEST\",\"ms\":null,\"v\":230.1,\"i\":0.25,\"f\":50.0,\"thd\":2.1,\"codes\":\"TEST_ONLY_DELETE_ROW\",\"present\":0}]}";
            Serial.println("SHEETS | INTEGRATION_TEST | sending synthetic row (not actual sensor data)");
          } else if(simRequest) {
            // Clear the queued event before POST: avoid duplicates on uncertain HTTP outcomes.
            portENTER_CRITICAL(&simMux);
            if(simState.seq==queuedSim.seq) simState.pendingSheet=false;
            portEXIT_CRITICAL(&simMux);
            const Telemetry &fake=queuedSim.snapshot;
            const String trial=String(simTrialPrefix(queuedSim.mode))+"_"+String(queuedSim.seq);
            const String names=detectedFaultNames(fake);
            body+="\",\"rows\":[{\"trial\":\"";body+=trial;
            body+="\",\"type\":\"";body+=faultType(fake);
            body+="\",\"ms\":null,\"v\":";body+=String(fake.volts,3);
            body+=",\"i\":";body+=String(fake.amps,4);
            body+=",\"f\":";body+=String(fake.freq,3);
            body+=",\"thd\":";body+=String(fake.thd,3);
            body+=",\"codes\":\"";body+=names;
            body+="\",\"present\":0,\"notes\":\"";
            body+=(queuedSim.mode==SIM_B?"HYBRID TEST - physical UV / injected THD":"SOFTWARE SIMULATION - NOT PHYSICAL MEASUREMENT");
            body+="\"}]}";
            Serial.printf("SHEETS | SIMULATION_POST | %s | %s\n",trial.c_str(),names.c_str());
          } else {
          body+="\",\"rows\":[{\"trial\":\"\",\"type\":\"";
          body+=faultType(t);
          body+="\",\"ms\":null,\"v\":";
          body+=String(t.volts,3);
          body+=",\"i\":";
          if(isfinite(t.amps))body+=String(t.amps,4);
          else body+="null";
          body+=",\"f\":";
          body+=String(t.freq,3);
          body+=",\"thd\":";
          if(isfinite(t.thd))body+=String(t.thd,3);
          else body+="null";
          body+=",\"codes\":\"";
          body+=faultCodes(t);
          // Existing Sheets THD column receives the baseline-adjusted
          // residual estimate. Raw THD is still printed in Serial Monitor.
          body+="\",\"present\":1,\"notes\":\"PHYSICAL FFT THD INDICATIVE (NOT REFERENCE VALIDATED); LSQ-aligned FFT amplitude peaks; no scalar baseline subtraction; uncorrected FFT in Serial\"}]}";
          }

          WiFiClientSecure tls;
          tls.setInsecure(); // bench-only compromise; do not use for production secrets
          tls.setTimeout(4000);
          HTTPClient http;
          http.setTimeout(4000);
          http.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
          const char* responseHeaders[] = {"Location"};
          http.collectHeaders(responseHeaders, 1);
          if(!http.begin(tls,SHEETS_URL)) {
            Serial.println("SHEETS | ERROR | invalid endpoint URL");
          } else {
            http.addHeader("Content-Type","application/json");
            const int postStatus=http.POST(body);
            const String redirectUrl=http.header("Location");
            const String postReply=(postStatus>0)?http.getString():String("");
            http.end();
            // Google Apps Script ContentService commonly responds to POST with
            // HTTP 302 and a one-time script.googleusercontent.com response URL.
            // Never POST the payload twice and never send the token to the
            // redirect host; fetch only the response content by GET.
            int resultStatus=postStatus;
            String resultReply=postReply;
            if(postStatus==302 || postStatus==303) {
              Serial.printf("SHEETS | POST_REDIRECT | HTTP=%d | Location_present=%s\n",
                postStatus,redirectUrl.length()?"YES":"NO");
              if(redirectUrl.startsWith("https://script.googleusercontent.com/")) {
                WiFiClientSecure responseTls;
                responseTls.setInsecure(); // bench test; replace with trusted CA
                responseTls.setTimeout(7000);
                HTTPClient responseHttp;
                responseHttp.setTimeout(7000);
                responseHttp.setFollowRedirects(HTTPC_DISABLE_FOLLOW_REDIRECTS);
                if(responseHttp.begin(responseTls,redirectUrl)) {
                  resultStatus=responseHttp.GET();
                  resultReply=(resultStatus>0)?responseHttp.getString():String("");
                  responseHttp.end();
                } else {
                  resultStatus=-1;
                  resultReply="Cannot open Google response URL";
                }
              } else {
                resultStatus=-1;
                resultReply="Missing or unexpected redirect host";
              }
            }
            resultReply.trim();
            if(resultStatus==200 && resultReply.startsWith("ok ")) {
              if(!testRequest && !simRequest) lastSentFrame=t.frame;
              Serial.printf("SHEETS | SENT | frame=%lu | POST_HTTP=%d | RESPONSE_HTTP=%d | %s\n",
                (unsigned long)t.frame,postStatus,resultStatus,resultReply.c_str());
            } else {
              Serial.printf("SHEETS | NOT_CONFIRMED | frame=%lu | POST_HTTP=%d | RESPONSE_HTTP=%d | response=%s\n",
                (unsigned long)t.frame,postStatus,resultStatus,resultReply.substring(0,120).c_str());
              // Do not automatically retry POST: a lost response may follow
              // a successful sheet insertion and create duplicate trial rows.
            }
          }
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}
#endif

#if BLYNK_ENABLED
static constexpr uint32_t BLYNK_SEND_INTERVAL_MS=1100;
static constexpr uint32_t BLYNK_RECONNECT_INTERVAL_MS=10000;
static constexpr uint32_t WIFI_RECONNECT_INTERVAL_MS=10000;
static constexpr uint32_t IOT_DIAG_INTERVAL_MS=5000;
static constexpr uint32_t BLYNK_CONNECT_TIMEOUT_MS=2000;
static const char* const BLYNK_SERVER_HOST="blynk.cloud";
static constexpr uint16_t BLYNK_SERVER_PORT=80;

static void networkTask(void*) {
  uint32_t lastSend=0,lastBlynkTry=0,lastWiFiTry=0,lastSeenUpdate=0,lastDiagnostic=0;
  bool previousKnown=false;
  Telemetry previous={};
  uint32_t lastSimulationEventSeq=0;
  Serial.println("IOT TASK | STARTED | core=0 priority=1 | local acquisition independent of Wi-Fi");
  bool wifiWasConnected=false;
  bool blynkWasConnected=false;
  for(;;) {
    const uint32_t now=millis();
    if(lastDiagnostic==0 || now-lastDiagnostic>=IOT_DIAG_INTERVAL_MS) {
      lastDiagnostic=now;
      Serial.printf("IOT DIAG | WiFi_status=%d | WiFi=%s | Blynk=%s | RSSI=%d dBm\n",
        (int)WiFi.status(), WiFi.status()==WL_CONNECTED?"CONNECTED":"NOT_CONNECTED",
        Blynk.connected()?"CONNECTED":"NOT_CONNECTED",
        WiFi.status()==WL_CONNECTED?WiFi.RSSI():0);
      if(WiFi.status()==WL_CONNECTED) Serial.print("IOT DIAG | IP="),Serial.println(WiFi.localIP());
      const UBaseType_t stackMinimum=uxTaskGetStackHighWaterMark(nullptr);
      Serial.printf("IOT STACK | blynk_net minimum free=%lu bytes\n",(unsigned long)stackMinimum);
      if(stackMinimum<2048) Serial.println("IOT STACK | WARNING LOW MARGIN - STOP TEST");
    }
    const bool wifiNow=WiFi.status()==WL_CONNECTED;
    if(wifiNow!=wifiWasConnected) {
      wifiWasConnected=wifiNow;
      if(wifiNow) {
        Serial.print("IOT | WIFI CONNECTED | IP=");Serial.print(WiFi.localIP());
        Serial.printf(" | RSSI=%d dBm\n",WiFi.RSSI());
        lastBlynkTry=now-BLYNK_RECONNECT_INTERVAL_MS;
      } else Serial.printf("IOT | WIFI DISCONNECTED | status=%d\n",(int)WiFi.status());
    }
    if(blynkWasConnected && !Blynk.connected()) {
      blynkWasConnected=false;
      Serial.println("IOT | BLYNK DISCONNECTED");
    }
    if(!wifiNow) {
      if(now-lastWiFiTry>=WIFI_RECONNECT_INTERVAL_MS) {
        lastWiFiTry=now;
        if(strlen(WIFI_SSID)>0 && strcmp(WIFI_SSID,"REPLACE_WIFI_SSID")!=0) {
          static uint8_t wTry=0; if(++wTry%4==0){WiFi.disconnect(); WiFi.begin(WIFI_SSID,WIFI_PASSWORD);} else WiFi.reconnect();
          Serial.printf("IOT | WiFi reconnect requested | status=%d\n",(int)WiFi.status());
        } else Serial.println("IOT CONFIG ERROR | WiFi SSID not configured");
      }
      previousKnown=false;
    } else {
      if(!Blynk.connected() && now-lastBlynkTry>=BLYNK_RECONNECT_INTERVAL_MS) {
        lastBlynkTry=now;
        // Bounded attempt; this task runs on reporting core, not sampling core.
        if(strcmp(BLYNK_AUTH_TOKEN,"REPLACE_AUTH_TOKEN")==0 || strlen(BLYNK_AUTH_TOKEN)==0) {
          Serial.println("IOT CONFIG ERROR | Blynk auth token not configured");
        } else if(Blynk.connect(BLYNK_CONNECT_TIMEOUT_MS)) {
          blynkWasConnected=true;
          Serial.println("IOT | BLYNK CONNECTED");
        } else Serial.println("IOT | Blynk connect pending (check auth token / cloud access)");
        previousKnown=false;
      }
      if(Blynk.connected()) {
        Blynk.run();
        if(now-lastSend>=BLYNK_SEND_INTERVAL_MS) {
          lastSend=now;
          Telemetry t;
          uint32_t updates;
          portENTER_CRITICAL(&telemetryMux);
          t=latestTelemetry;
          updates=telemetryUpdates;
          portEXIT_CRITICAL(&telemetryMux);
          if(updates && updates!=lastSeenUpdate) {
            lastSeenUpdate=updates;
            SimState activeSim;
            const bool simulated=getActiveSimulation(activeSim);
            if(simulated) t=activeSim.snapshot; // Blynk view only; actual samples continue.
            const bool fresh=simulated || (now-t.timestampMs<3000);
            const bool ok=fresh && t.valid && t.present && t.missed==0 && t.dropped==0 && isfinite(t.freq);
            if(ok) {
              Blynk.virtualWrite(V0,t.volts);
              Blynk.virtualWrite(V1,isfinite(t.amps)?t.amps:0.0f);
              Blynk.virtualWrite(V2,t.freq);
              Blynk.virtualWrite(V3,isfinite(t.thd)?t.thd:0.0f);
            } else {
              // Clear stale numeric widgets. V9/V13 always explain invalidity.
              Blynk.virtualWrite(V0,0.0f);
              Blynk.virtualWrite(V1,0.0f);
              Blynk.virtualWrite(V2,0.0f);
              Blynk.virtualWrite(V3,0.0f);
            }
            Blynk.virtualWrite(V4,ok?(t.oc?"FAULT":"NORMAL"):"UNAVAILABLE");
            Blynk.virtualWrite(V5,ok?(t.uv?"FAULT":"NORMAL"):"UNAVAILABLE");
            Blynk.virtualWrite(V6,ok?(t.ov?"FAULT":"NORMAL"):"UNAVAILABLE");
            Blynk.virtualWrite(V7,ok?(isfinite(t.freq)?(t.freqFault?"FAULT":"NORMAL"):"NOT_READY"):"UNAVAILABLE");
            Blynk.virtualWrite(V8,!ok?"NOT_READY":(!t.armed?(t.learning?"LEARNING":"DISARMED"):
              (!t.load?"LOAD_OFF":(t.relativeState==1?"RELATIVE_OVER":(t.relativeState==2?"RELATIVE_UNDER":"NORMAL")))));
            const String type=fresh?faultType(t):String("Not Ready");
            // V9 existing overall-status widget; V13/V14 optional new STRING datastreams.
            Blynk.virtualWrite(V9,simulated?"SIMULATION":((!fresh || !ok)?"NOT_READY":(type=="Normal"?"NORMAL":(type=="Not Ready"?"NOT_READY":"FAULT"))));
            Blynk.virtualWrite(V13,type);
            Blynk.virtualWrite(V14,fresh?faultCodes(t):String("Not Ready"));
            Blynk.virtualWrite(V10,ok?(t.thdIndicativeFault?"INDICATIVE_ABOVE_8%":(isfinite(t.thd)?"INDICATIVE_NORMAL":"NOT_READY")):"NOT_READY");
            Blynk.virtualWrite(V11,(int)t.missed);
            Blynk.virtualWrite(V12,(int)t.dropped);
            if(previousKnown && ok && !simulated) {
              // Blynk Events must be configured with the exact event codes below.
              // Only transition logging; never spam events each reporting cycle.
              // Alert text follows report Table 4.1 style: "<Fault> Detected - <value> (<threshold>)".
              char evMsg[96];
              if(t.oc && !previous.oc) {
                snprintf(evMsg,sizeof(evMsg),"Overcurrent Detected - I: %.3f A (above %.3f A threshold)",(double)t.amps,RATED_CURRENT_A*OVERCURRENT_RATIO);
                Blynk.logEvent("overcurrent",evMsg);
              }
              if(t.uv && !previous.uv) {
                snprintf(evMsg,sizeof(evMsg),"Undervoltage Detected - V: %.1f V (below %.0f V threshold)",(double)t.volts,UV_TRIP_V);
                Blynk.logEvent("undervoltage",evMsg);
              }
              if(t.ov && !previous.ov) {
                snprintf(evMsg,sizeof(evMsg),"Overvoltage Detected - V: %.1f V (above %.0f V threshold)",(double)t.volts,OV_TRIP_V);
                Blynk.logEvent("overvoltage",evMsg);
              }
              if(t.freqFault && !previous.freqFault) {
                snprintf(evMsg,sizeof(evMsg),"Frequency Deviation Detected - f: %.2f Hz (outside %.0f-%.0f Hz)",(double)t.freq,FREQ_LOW_HZ,FREQ_HIGH_HZ);
                Blynk.logEvent("frequency_fault",evMsg);
              }
            }
            previous=t;
            previousKnown=ok && !simulated;
            if(simulated) {
              if(activeSim.seq!=lastSimulationEventSeq) {
                lastSimulationEventSeq=activeSim.seq;
                // Optional PUSH notification: configure Blynk Event code
                // 'simulation_fault' before testing. Event limits may apply.
                Blynk.logEvent("simulation_fault",
                  String("SIMULATED ")+simTrialPrefix(activeSim.mode)+" - "+detectedFaultNames(t));
              }
              Serial.printf("IOT | SIMULATION_ACTIVE | %s_%03lu | %s\n",
                simTrialPrefix(activeSim.mode),(unsigned long)activeSim.seq,detectedFaultNames(t).c_str());
            }
            Serial.printf("IOT | frame=%lu | WiFi=CONNECTED | Blynk=CONNECTED | data=%s | missed=%lu dropped=%lu\n",
              (unsigned long)t.frame,ok?"SENT":"STATUS_ONLY",(unsigned long)t.missed,(unsigned long)t.dropped);
          }
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}
#endif


// Types declared before functions for Arduino automatic prototype generation.
struct Frame { uint32_t seq; uint16_t v[N]; uint16_t i[N]; };
struct Stats { double offset, rms; uint16_t minv,maxv,rails; };

// Stage 35 Rev12 Rev8: LSQ-inspired harmonic AMPLITUDE measurement via FFT.
// Rev8/9 measured H1..H9 complex sinusoid amplitudes and excluded residual noise.
// This is still a TRUE FFT: zero-pad 256 Hann-windowed samples to 1024 points,
// identify narrow frequency-centered H1..H9 peaks, then compute sqrt(sum Ah^2)/A1.
// Unlike Rev6, it does NOT integrate 5-bin band energy as harmonic content.
// Zero padding improves interpolation of peaks; it does NOT add information.
// Physical-source THD accuracy is NOT independently verified; no PQA available.
static constexpr unsigned FFT_HARMONICS=9;
static constexpr unsigned FFT_LENGTH=1024;
static constexpr double FFT_BIN_WIDTH_HZ=(double)SAMPLE_HZ/(double)FFT_LENGTH;
static bool voltageTHD(const uint16_t *samples, double offset,
                       double vrms, double freqHz, double &thdPct,
                       double &fundamentalCounts, double &residualPct,
                       double &uncorrectedTHDPct, double &noiseFloorPower) {
  thdPct=NAN; fundamentalCounts=NAN; residualPct=NAN;
  uncorrectedTHDPct=NAN; noiseFloorPower=NAN;
  if(!isfinite(freqHz)||freqHz<45.0||freqHz>55.0||vrms<THD_MIN_VRMS)return false;
  if(FFT_HARMONICS*freqHz >= (double)SAMPLE_HZ*0.5)return false;
  static float re[FFT_LENGTH],im[FFT_LENGTH]; // static: no 8 KB stack allocation
  static double peakPower[FFT_HARMONICS];
  static double background[FFT_LENGTH/8];
  double windowSum=0.0;
  for(unsigned n=0;n<N;n++) {
    const double w=0.5-0.5*cos(2.0*PI*(double)n/(double)(N-1));
    re[n]=(float)(((double)samples[n]-offset)*w);
    im[n]=0.0f;
    windowSum+=w;
  }
  for(unsigned n=N;n<FFT_LENGTH;n++){re[n]=0.0f;im[n]=0.0f;}
  // 1024-point radix-2 Cooley-Tukey FFT.
  for(unsigned i=1,j=0;i<FFT_LENGTH;i++) {
    unsigned bit=FFT_LENGTH>>1;
    while(j&bit){j^=bit;bit>>=1;}
    j^=bit;
    if(i<j){float t=re[i];re[i]=re[j];re[j]=t;
            t=im[i];im[i]=im[j];im[j]=t;}
  }
  for(unsigned len=2;len<=FFT_LENGTH;len<<=1) {
    const float angle=(float)(-2.0*PI/(double)len);
    const float wrStep=cosf(angle),wiStep=sinf(angle);
    for(unsigned base=0;base<FFT_LENGTH;base+=len) {
      float wr=1.0f,wi=0.0f;
      for(unsigned j=0;j<len/2;j++) {
        const unsigned u=base+j,v=u+len/2;
        const float tr=wr*re[v]-wi*im[v],ti=wr*im[v]+wi*re[v];
        const float ur=re[u],ui=im[u];
        re[u]=ur+tr;im[u]=ui+ti;
        re[v]=ur-tr;im[v]=ui-ti;
        const float nextWr=wr*wrStep-wi*wiStep;
        wi=wr*wiStep+wi*wrStep;wr=nextWr;
      }
    }
  }
  // Estimate harmonic amplitudes at the measured ZCD frequency, like Rev8/9.
  // Peaks within +/-2 interpolated FFT bins compensate fractional-bin placement;
  // no sum of wide-band noise power is counted as a harmonic.
  for(unsigned h=1;h<=FFT_HARMONICS;h++) {
    const double hz=(double)h*freqHz;
    if(hz>=500.0-FFT_BIN_WIDTH_HZ)return false;
    const int expected=(int)lround(hz/FFT_BIN_WIDTH_HZ);
    int best=expected;
    double bestPower=-1;
    for(int k=expected-2;k<=expected+2;k++) {
      if(k<2||k>=(int)FFT_LENGTH/2-1)continue;
      const double p=(double)re[k]*re[k]+(double)im[k]*im[k];
      if(p>bestPower){bestPower=p;best=k;}
    }
    if(bestPower<0)return false;
    // Three-bin parabolic interpolation of LOG magnitude squared.
    const auto binPow=[&](int k)->double {
      return fmax(1e-20,(double)re[k]*re[k]+(double)im[k]*im[k]);
    };
    const double left=log(binPow(best-1)),mid=log(binPow(best)),right=log(binPow(best+1));
    const double denom=left-2.0*mid+right;
    double d=0.0;
    if(fabs(denom)>1e-12)d=fmax(-0.5,fmin(0.5,0.5*(left-right)/denom));
    const double logInterpolated=mid-0.25*(left-right)*d;
    peakPower[h-1]=exp(logInterpolated);
  }
  // Optional narrow-peak spectral noise correction: estimate background from
  // bins well away from harmonic mainlobes; never subtract a THD percentage.
  unsigned nBackground=0;
  double total=0.0,offHarmonic=0.0;
  for(int k=1;k<(int)FFT_LENGTH/2;k++) {
    const double p=(double)re[k]*re[k]+(double)im[k]*im[k];
    total+=p;
    bool near=false;
    for(unsigned h=1;h<=FFT_HARMONICS;h++) {
      const int center=(int)lround(h*freqHz/FFT_BIN_WIDTH_HZ);
      if(abs(k-center)<=13){near=true;break;}
    }
    if(!near){offHarmonic+=p;
      if(k%4==0 && nBackground<FFT_LENGTH/8)background[nBackground++]=p;
    }
  }
  if(!(total>0.0)||nBackground<12)return false;
  // Insertion sort over ~100 spaced non-harmonic bins; report task only.
  for(unsigned i=1;i<nBackground;i++) {
    const double v=background[i];int j=(int)i-1;
    while(j>=0&&background[j]>v){background[j+1]=background[j];--j;}
    background[j+1]=v;
  }
  const double med=nBackground%2?background[nBackground/2]:
    0.5*(background[nBackground/2-1]+background[nBackground/2]);
  noiseFloorPower=med/0.6931471805599453;
  double rawHarm=0.0,correctedHarm=0.0;
  for(unsigned h=1;h<FFT_HARMONICS;h++) {
    rawHarm+=peakPower[h];
    correctedHarm+=fmax(0.0,peakPower[h]-noiseFloorPower);
  }
  const double f1raw=peakPower[0];
  const double f1corrected=fmax(0.0,f1raw-noiseFloorPower);
  if(!(f1raw>1e-8)||!(f1corrected>1e-8))return false;
  uncorrectedTHDPct=100.0*sqrt(rawHarm/f1raw);
  thdPct=100.0*sqrt(correctedHarm/f1corrected);
  fundamentalCounts=2.0*sqrt(f1corrected)/windowSum/sqrt(2.0);
  // Out-of-band energy is a diagnostic and NOT an LSQ fit residual or THD.
  residualPct=100.0*sqrt(fmax(0.0,offHarmonic/total));
  return isfinite(thdPct)&&isfinite(residualPct)&&isfinite(uncorrectedTHDPct);
}

static QueueHandle_t q=nullptr;
// Rev8-WiFiStallFix: lifetime counters written by sampleTask only; reportTask works on per-frame deltas.
static volatile uint32_t missedTotal=0,droppedTotal=0,maxLate=0;

static Stats stats(const uint16_t *a) {
  Stats s={}; s.minv=4095;
  double sum=0,ss=0;
  for(size_t k=0;k<N;k++) {
    const uint16_t x=a[k]; sum+=x; ss+=(double)x*x;
    if(x<s.minv)s.minv=x;
    if(x>s.maxv)s.maxv=x;
    if(x<=10||x>=4085)s.rails++;
  }
  s.offset=sum/N;
  const double var=ss/N-s.offset*s.offset;
  s.rms=sqrt(var>0?var:0);
  return s;
}

// Wi-Fi-noise mitigation: 8 raw reads per channel per 1 ms sample, sorted, middle 4 averaged
// (trimmed mean). Rejects fast ADC spikes seen while the Wi-Fi radio is connected.
// Sampling rate and frame size are unchanged. Watch the Acquisition line: if "missed" grows, reduce to 4 reads.
static inline uint16_t adcRead8(uint8_t pin) {
  uint16_t a[8];
  for(uint8_t n=0;n<8;n++) a[n]=(uint16_t)analogRead(pin);
  for(uint8_t n=1;n<8;n++) {
    const uint16_t x=a[n]; int8_t j=(int8_t)n-1;
    while(j>=0 && a[j]>x) {a[j+1]=a[j]; j--;}
    a[j+1]=x;
  }
  return (uint16_t)(((uint32_t)a[2]+a[3]+a[4]+a[5])/4);
}
static void sampleTask(void*) {
  Frame f={}; size_t k=0; uint32_t seq=0;
  int64_t due=esp_timer_get_time()+PERIOD_US;
  for(;;) {
    const int64_t now=esp_timer_get_time();
    const int64_t remaining=due-now;
    if(remaining>200) {delayMicroseconds((uint32_t)(remaining-100));continue;}
    if(remaining>0)continue;
    const uint32_t late=(uint32_t)(now-due);
    if(late>maxLate)maxLate=late;
    if(late>=(uint32_t)PERIOD_US) {
      const uint32_t skip=late/(uint32_t)PERIOD_US;
      missedTotal+=skip; due+=(int64_t)skip*PERIOD_US;
    }
    due+=PERIOD_US;
    f.v[k]=adcRead8(PIN_V);
    f.i[k]=adcRead8(PIN_I);
    if(++k==N) {
      f.seq=++seq;
      if(xQueueSend(q,&f,0)!=pdTRUE)droppedTotal++;
      k=0;
    }
  }
}

static void reportTask(void*) {
  Frame f;
  bool uv=false, ov=false, load=false;
  bool freqFault=false, thdFault=false, ampOvercurrent=false;
  uint8_t ovBad=0,ovGood=0,freqBad=0,freqGood=0,thdBad=0,thdGood=0,ampBad=0,ampGood=0;
  uint8_t uvBad=0,uvGood=0,loadHigh=0,loadLow=0;
  bool supplyPresent=false;
  bool armed=false, baselineReady=false, learning=false;
  double baseline=0.0, baselineSum=0.0;
  uint8_t baselineN=0, overN=0, underN=0;
  enum CurrentFault {CURRENT_NORMAL, CURRENT_OVER, CURRENT_UNDER};
  CurrentFault currentFault=CURRENT_NORMAL;
  // Frequency estimator state persists across frame boundaries.
  bool zcdLowSeen=false, zcdPrevValid=false, zcdHasLast=false;
  double zcdPrev=0.0, zcdLast=0.0;
  double freqPeriods[FREQ_AVG_PERIODS]={};
  uint8_t freqCount=0, freqWrite=0;
  double freqHz=NAN;
  double lastGoodCross=NAN;
  uint32_t zcdRejected=0;
  uint32_t prevMissedTotal=0, prevDroppedTotal=0;
  uint32_t missedSincePublish=0, droppedSincePublish=0;

  for(;;) {
    if(xQueueReceive(q,&f,portMAX_DELAY)!=pdTRUE)continue;
    // Rev8-WiFiStallFix: a timing stall (e.g. at Wi-Fi connect) only invalidates the frame(s) it hit,
    // not the rest of the run. Lifetime totals are still printed in the diagnostics block.
    const uint32_t missedNow=missedTotal, droppedNow=droppedTotal;
    const uint32_t missed=missedNow-prevMissedTotal;
    const uint32_t dropped=droppedNow-prevDroppedTotal;
    prevMissedTotal=missedNow; prevDroppedTotal=droppedNow;
    missedSincePublish+=missed; droppedSincePublish+=dropped;
    const Stats v=stats(f.v), i=stats(f.i);
    const double volts=v.rms*V_PER_COUNT;
    const double signal=sqrt(fmax(0.0,i.rms*i.rms-I_NOLOAD_COUNTS*I_NOLOAD_COUNTS));
    const bool currentCalibrated=I_AMPS_PER_SIGNAL_COUNT>0.0;
    const double amps=currentCalibrated?signal*I_AMPS_PER_SIGNAL_COUNT:NAN;
    const bool valid=(v.rails==0 && i.rails==0);
    const bool present=(volts>=SUPPLY_PRESENT_V);
    // Stage 32B Rev2: stable positive-going ZCD with glitch rejection.
    // Keep accepted crossing as anchor when a premature crossing is rejected;
    // this avoids the Rev1 cycle of clearing the 8-period buffer repeatedly.
    // Frequency is only reported while a recent accepted crossing exists.
    if(!valid || !present || missed || dropped) {
      zcdLowSeen=false; zcdPrevValid=false; zcdHasLast=false;
      freqCount=0; freqWrite=0; freqHz=NAN;
      lastGoodCross=NAN;
    } else {
      const double frameStart=(double)(f.seq-1)*N;
      for(size_t j=0;j<N;j++) {
        const double x=(double)f.v[j]-v.offset;
        if(x<=-ZCD_HYST_COUNTS)zcdLowSeen=true;
        if(zcdPrevValid && zcdLowSeen && zcdPrev<0.0 && x>=0.0) {
          const double denom=x-zcdPrev;
          if(denom>0.0) {
            const double cross=frameStart+(double)j-1.0+(-zcdPrev)/denom;
            if(!zcdHasLast) {
              zcdLast=cross; zcdHasLast=true;
            } else {
              const double period=cross-zcdLast;
              if(period>=ZCD_MIN_PERIOD_SAMPLES && period<=ZCD_MAX_PERIOD_SAMPLES) {
                freqPeriods[freqWrite]=period;
                freqWrite=(freqWrite+1)%FREQ_AVG_PERIODS;
                if(freqCount<FREQ_AVG_PERIODS)freqCount++;
                zcdLast=cross; lastGoodCross=cross;
                if(freqCount==FREQ_AVG_PERIODS) {
                  // Median period rejects an occasional distorted crossing.
                  double sorted[FREQ_AVG_PERIODS];
                  for(uint8_t t=0;t<FREQ_AVG_PERIODS;t++)sorted[t]=freqPeriods[t];
                  for(uint8_t t=1;t<FREQ_AVG_PERIODS;t++) {
                    double key=sorted[t];int m=t-1;
                    while(m>=0 && sorted[m]>key){sorted[m+1]=sorted[m];m--;}
                    sorted[m+1]=key;
                  }
                  const double median=0.5*(sorted[3]+sorted[4]);
                  freqHz=SAMPLE_HZ/median;
                }
              } else if(period>ZCD_MAX_PERIOD_SAMPLES) {
                // Lost crossing: reacquire anchor, but do not erase prior
                // measurements unless they become stale.
                zcdLast=cross; zcdRejected++;
              } else {
                // False early crossing: retain the last accepted anchor.
                zcdRejected++;
              }
            }
            zcdLowSeen=false;
          }
        }
        zcdPrev=x;zcdPrevValid=true;
      }
      if(!isfinite(lastGoodCross) ||
         frameStart+N-lastGoodCross>FREQ_STALE_SAMPLES) {
        freqHz=NAN;freqCount=0;freqWrite=0;
      }
    }
    // THD calculated only on reported frames; no changes to sampling,
    // voltage/current alarm logic, or the existing ZCD estimator.
    double thdPct=NAN, fundamentalCounts=NAN, residualPct=NAN;
    double thdUncorrectedPct=NAN, fftNoisePower=NAN;
    bool thdValid=false;
    if(f.seq%PRINT_EVERY==0 && valid && present && !missed && !dropped)
      thdValid=voltageTHD(f.v,v.offset,volts,freqHz,thdPct,fundamentalCounts,residualPct,
                          thdUncorrectedPct,fftNoisePower);
    const double thdAdjustedPct=thdValid ? thdBaselineAdjusted(thdPct) : NAN;
    // Only the INDICATIVE diagnostic and cloud physical display use the
    // noise-corrected FFT narrow-harmonic peak estimate. Synthetic injection unchanged.
    // Serial commands are handled on report core only; sampler is unchanged.
    while(Serial.available()) {
      const char cmd=(char)Serial.read();
      if(cmd=='o'||cmd=='O') startSimulation(SIM_OV);
      else if(cmd=='t'||cmd=='T') startSimulation(SIM_THD);
      else if(cmd=='b'||cmd=='B') startSimulation(SIM_B);
      else if(cmd=='c'||cmd=='C') startSimulation(SIM_C);
      else if(cmd=='d'||cmd=='D') startSimulation(SIM_D);
      else if(cmd=='x'||cmd=='X') stopSimulation();
      else if(cmd=='g'||cmd=='G') {
        #if SHEETS_ENABLED
        __atomic_store_n(&sheetsIntegrationTestRequested, true, __ATOMIC_RELEASE);
        Serial.println("SHEETS | INTEGRATION_TEST_REQUESTED | synthetic connectivity row");
        #endif
      } else if(cmd=='l'||cmd=='L') {
        armed=false;baselineReady=false;learning=true;baselineSum=0;baselineN=0;
        overN=underN=0;currentFault=CURRENT_NORMAL;
        Serial.println("EVENT | BASELINE_LEARNING_STARTED | stable fan speed ~5.1 s");
      } else if(cmd=='r'||cmd=='R') {
        if(baselineReady){armed=true;overN=underN=0;currentFault=CURRENT_NORMAL;
          Serial.printf("EVENT | CURRENT_MONITOR_ARMED | baseline=%.3f counts\n",baseline);
        } else Serial.println("EVENT | ARM_REJECTED | first learn baseline with 'l'");
      } else if(cmd=='u'||cmd=='U') {
        armed=false;overN=underN=0;currentFault=CURRENT_NORMAL;
        Serial.println("EVENT | CURRENT_MONITOR_DISARMED");
      } else if(cmd=='h'||cmd=='H'||cmd=='?') {
        Serial.println("SIM: o=OV t=THD b=hybrid B c=C d=D x=stop; g=Sheets test; l=learn r=arm u=disarm; h=help. No line ending.");
      }
    }
    // Only classify physical voltage/current faults when a coherent waveform
    // has eight accepted ZCD periods. 30 V threshold alone was falsely
    // interpreting floating sensor noise as real mains and load current.
    const bool waveformReady=valid && present && missed==0 && dropped==0 &&
      freqCount==FREQ_AVG_PERIODS && isfinite(freqHz) &&
      freqHz>=45.0 && freqHz<=55.0;
    // Suppress undervoltage alarm when test supply is switched OFF.
    // This is a bench-test supply-presence heuristic, not a mains-loss detector.
    if(!waveformReady) {
      if(supplyPresent)Serial.printf("EVENT FRAME %lu | SIGNAL_NOT_READY (fault evaluation suspended)\n",(unsigned long)f.seq);
      supplyPresent=false;uv=false;ov=false;freqFault=false;thdFault=false;ampOvercurrent=false;
      uvBad=uvGood=ovBad=ovGood=freqBad=freqGood=thdBad=thdGood=ampBad=ampGood=0;
    } else if(!supplyPresent) {
      supplyPresent=true;uv=false;ov=false;freqFault=false;thdFault=false;ampOvercurrent=false;
      uvBad=uvGood=ovBad=ovGood=freqBad=freqGood=thdBad=thdGood=ampBad=ampGood=0;
      Serial.printf("EVENT FRAME %lu | SUPPLY_PRESENT | Vrms=%.2f V\n",(unsigned long)f.seq,volts);
    }
    if(waveformReady) {
      if(!uv) {
        uvBad=(volts<UV_TRIP_V)?(uint8_t)min(255,(int)uvBad+1):0;
        if(uvBad>=UV_CONFIRM_FRAMES) {
          uv=true;uvGood=0;
          Serial.printf("EVENT FRAME %lu | UNDERVOLTAGE_TRIP | Vrms=%.2f V | threshold < %.1f V\n",(unsigned long)f.seq,volts,UV_TRIP_V);
        }
      } else {
        uvGood=(volts>UV_CLEAR_V)?(uint8_t)min(255,(int)uvGood+1):0;
        if(uvGood>=UV_CONFIRM_FRAMES) {
          uv=false;uvBad=0;
          Serial.printf("EVENT FRAME %lu | UNDERVOLTAGE_CLEAR | Vrms=%.2f V | threshold > %.1f V\n",(unsigned long)f.seq,volts,UV_CLEAR_V);
        }
      }
    } else {uvBad=uvGood=0;}
    // Absolute voltage, frequency, THD and calibrated current classifications.
    // Do not classify an invalid or absent signal as a normal measurement.
    const bool measurementOK=waveformReady;
    if(measurementOK) {
      if(!ov) {
        ovBad=(volts>OV_TRIP_V)?(uint8_t)min(255,(int)ovBad+1):0;
        if(ovBad>=OV_CONFIRM_FRAMES) {ov=true;ovGood=0;
          Serial.printf("EVENT | t_ms=%lu | FRAME=%lu | OVERVOLTAGE_TRIP | Vrms=%.2f\n",(unsigned long)millis(),(unsigned long)f.seq,volts);}
      } else {
        ovGood=(volts<OV_CLEAR_V)?(uint8_t)min(255,(int)ovGood+1):0;
        if(ovGood>=OV_CONFIRM_FRAMES) {ov=false;ovBad=0;
          Serial.printf("EVENT | t_ms=%lu | FRAME=%lu | OVERVOLTAGE_CLEAR | Vrms=%.2f\n",(unsigned long)millis(),(unsigned long)f.seq,volts);}
      }
      if(isfinite(freqHz)) {
        const bool outside=freqHz<FREQ_LOW_HZ || freqHz>FREQ_HIGH_HZ;
        freqBad=outside?(uint8_t)min(255,(int)freqBad+1):0;
        freqGood=!outside?(uint8_t)min(255,(int)freqGood+1):0;
        if(!freqFault && freqBad>=FREQ_CONFIRM_FRAMES) {freqFault=true;
          Serial.printf("EVENT | t_ms=%lu | FRAME=%lu | FREQUENCY_TRIP | Hz=%.3f\n",(unsigned long)millis(),(unsigned long)f.seq,freqHz);}
        if(freqFault && freqGood>=FREQ_CONFIRM_FRAMES) {freqFault=false;
          Serial.printf("EVENT | t_ms=%lu | FRAME=%lu | FREQUENCY_CLEAR | Hz=%.3f\n",(unsigned long)millis(),(unsigned long)f.seq,freqHz);}
      } else {freqBad=freqGood=0;freqFault=false;}
      // THD is computed only every PRINT_EVERY frames (~1.024 s).
      if(thdValid) {
        const bool high=thdAdjustedPct>THD_INDICATIVE_LIMIT_PCT;
        thdBad=high?(uint8_t)min(255,(int)thdBad+1):0;
        thdGood=!high?(uint8_t)min(255,(int)thdGood+1):0;
        if(!thdFault && thdBad>=THD_CONFIRM_REPORTS) {thdFault=true;
          Serial.printf("EVENT | t_ms=%lu | FRAME=%lu | THD_FFT_INDICATIVE_TRIP | raw=%.3f%% | adjusted=%.3f%% | baseline=%.3f%%\n",(unsigned long)millis(),(unsigned long)f.seq,thdPct,thdAdjustedPct,THD_PRIOR_FAN_OFF_BASELINE_PCT);}
        if(thdFault && thdGood>=THD_CONFIRM_REPORTS) {thdFault=false;
          Serial.printf("EVENT | t_ms=%lu | FRAME=%lu | THD_FFT_INDICATIVE_CLEAR | raw=%.3f%% | adjusted=%.3f%% | baseline=%.3f%%\n",(unsigned long)millis(),(unsigned long)f.seq,thdPct,thdAdjustedPct,THD_PRIOR_FAN_OFF_BASELINE_PCT);}
      }
      // OC classification executes AFTER load-state updates below.
    } else {ovBad=ovGood=freqBad=freqGood=thdBad=thdGood=ampBad=ampGood=0;
      if(!present || !valid) {ov=false;freqFault=false;thdFault=false;ampOvercurrent=false;}}
    // Diagnostic load state: 3 consecutive frames with hysteresis.
    // No current calibration, no overcurrent diagnosis, no speed identification.
    if(waveformReady) {
      if(!load) {
        loadHigh=(i.rms>LOAD_ON_COUNTS)?(uint8_t)min(255,(int)loadHigh+1):0;
        if(loadHigh>=LOAD_CONFIRM_FRAMES){load=true;loadLow=0;
          Serial.printf("EVENT FRAME %lu | LOAD_SIGNAL_ON | I_counts=%.3f (NOT A)\n",(unsigned long)f.seq,i.rms);}
      } else {
        loadLow=(i.rms<LOAD_OFF_COUNTS)?(uint8_t)min(255,(int)loadLow+1):0;
        if(loadLow>=LOAD_CONFIRM_FRAMES){load=false;loadHigh=0;
          Serial.printf("EVENT FRAME %lu | LOAD_SIGNAL_OFF | I_counts=%.3f (NOT A)\n",(unsigned long)f.seq,i.rms);}
      }
    } else {loadHigh=loadLow=0;load=false;}
    // Experimental absolute OC: require waveform AND load in same frame.
    // Explicitly clear the latch immediately on load OFF/invalid waveform.
    if(OC_TEST_ENABLED && waveformReady && currentCalibrated && load) {
      const bool high=amps>RATED_CURRENT_A*OVERCURRENT_RATIO;
      ampBad=high?(uint8_t)min(255,(int)ampBad+1):0;
      ampGood=!high?(uint8_t)min(255,(int)ampGood+1):0;
      if(!ampOvercurrent && ampBad>=OVERCURRENT_CONFIRM_FRAMES) {
        ampOvercurrent=true;
        Serial.printf("EVENT | t_ms=%lu | FRAME=%lu | OVERCURRENT_PROVISIONAL_TRIP | Irms=%.4f A\n",
          (unsigned long)millis(),(unsigned long)f.seq,amps);
      }
      if(ampOvercurrent && ampGood>=OVERCURRENT_CONFIRM_FRAMES) {
        ampOvercurrent=false;
        Serial.printf("EVENT | t_ms=%lu | FRAME=%lu | OVERCURRENT_PROVISIONAL_CLEAR | Irms=%.4f A\n",
          (unsigned long)millis(),(unsigned long)f.seq,amps);
      }
    } else {
      if(ampOvercurrent) Serial.println("EVENT | OVERCURRENT_PROVISIONAL_RESET | load OFF or invalid waveform");
      ampOvercurrent=false; ampBad=ampGood=0;
    }
    // Learn baseline only when load is ON, voltage present and ADC valid.
    // Use noise-corrected signal index, not raw RMS counts or amperes.
    if(learning) {
      if(waveformReady && load && signal>=MIN_BASELINE_SIGNAL) {
        baselineSum+=signal;baselineN++;
        if(baselineN>=BASELINE_FRAMES) {
          baseline=baselineSum/baselineN;
          baselineReady=true;learning=false;
          Serial.printf("EVENT FRAME %lu | BASELINE_READY | signal=%.3f counts (NOT A) | OVER>%.3f UNDER<%.3f | send 'a' to arm\n",
            (unsigned long)f.seq,baseline,baseline*OVER_RATIO,baseline*UNDER_RATIO);
        }
      } else {baselineSum=0;baselineN=0;}
    }
    // Current fault states require a deliberate ARM and fixed speed baseline.
    // LOAD OFF is distinct from UNDERCURRENT; supply absent / ADC rail
    // invalidates diagnosis. Neither state represents measured amperes.
    if(armed && baselineReady && waveformReady && load) {
      const bool high=signal>baseline*OVER_RATIO;
      const bool low=signal<baseline*UNDER_RATIO;
      overN=high?(uint8_t)min(255,(int)overN+1):0;
      underN=low?(uint8_t)min(255,(int)underN+1):0;
      if(overN>=CURRENT_CONFIRM_FRAMES && currentFault!=CURRENT_OVER) {
        currentFault=CURRENT_OVER;
        Serial.printf("EVENT FRAME %lu | RELATIVE_OVERCURRENT | signal=%.3f baseline=%.3f counts (NOT A)\n",(unsigned long)f.seq,signal,baseline);
      } else if(underN>=CURRENT_CONFIRM_FRAMES && currentFault!=CURRENT_UNDER) {
        currentFault=CURRENT_UNDER;
        Serial.printf("EVENT FRAME %lu | RELATIVE_UNDERCURRENT | signal=%.3f baseline=%.3f counts (NOT A)\n",(unsigned long)f.seq,signal,baseline);
      } else if(currentFault!=CURRENT_NORMAL && !high && !low) {
        currentFault=CURRENT_NORMAL;
        Serial.printf("EVENT FRAME %lu | RELATIVE_CURRENT_NORMAL | signal=%.3f counts (NOT A)\n",(unsigned long)f.seq,signal);
      }
    } else {
      overN=underN=0;
      if(currentFault!=CURRENT_NORMAL) {
        currentFault=CURRENT_NORMAL;
        Serial.printf("EVENT FRAME %lu | CURRENT_FAULT_RESET | monitoring not applicable (OFF/supply/ADC/disarmed)\n",(unsigned long)f.seq);
      }
    }
    // Stage 35: publish telemetry only at existing reporting cadence.
    // No Wi-Fi/Blynk calls inside measurement or sampling processing.
    if(f.seq%PRINT_EVERY==0) {
      Telemetry t={};
      t.frame=f.seq;t.timestampMs=millis();
      t.missed=missedSincePublish;t.dropped=droppedSincePublish;t.maxLateUs=maxLate;
      missedSincePublish=0;droppedSincePublish=0;
      t.volts=waveformReady?(float)volts:NAN;
      t.amps=waveformReady?(load?(float)amps:0.0f):NAN;
      t.freq=(float)freqHz;t.thd=(float)thdAdjustedPct; // Physical cloud field = spectral-noise-corrected FFT THD; reference verification pending.
      t.valid=valid;t.present=waveformReady;t.load=load;t.injected=false;
      t.uv=uv;t.ov=ov;t.oc=ampOvercurrent;
      t.freqFault=freqFault;t.thdIndicativeFault=thdFault;
      t.armed=armed;t.learning=learning;t.baselineReady=baselineReady;
      t.relativeState=(uint8_t)currentFault;
      portENTER_CRITICAL(&telemetryMux);
      latestTelemetry=t;telemetryUpdates++;
      portEXIT_CRITICAL(&telemetryMux);
    }
    if(f.seq%PRINT_EVERY)continue;
    const char* voltageStatus=!valid?"INVALID_ADC":(!waveformReady?"SIGNAL_NOT_READY":(uv?"UNDERVOLTAGE":(ov?"OVERVOLTAGE":"NORMAL")));
    // Human-readable multi-line report; one frame per clearly separated block.
    Serial.println();
    Serial.println("============================================================");
    Serial.printf("FRAME: %lu    TIME: %lu ms\n",(unsigned long)f.seq,(unsigned long)millis());
    Serial.println("------------------------------------------------------------");
    Serial.println("VOLTAGE");
    Serial.printf("  Vrms              : %.2f V\n",volts);
    Serial.printf("  Status            : %s\n",voltageStatus);
    Serial.printf("  Undervoltage      : %s\n",uv?"FAULT":"NO FAULT");
    Serial.printf("  Overvoltage       : %s\n",ov?"FAULT":"NO FAULT");
    Serial.println("CURRENT");
    Serial.printf("  ADC RMS           : %.3f counts (NOT amperes)\n",i.rms);
    Serial.printf("  Signal index      : %.3f counts (NOT amperes)\n",signal);
    Serial.printf("  Load signal       : %s\n",load?"ON":"OFF");
    if(currentCalibrated) {
      if(waveformReady) Serial.printf("  Irms (PROVISIONAL): %.4f A\n",load?amps:0.0);
      else Serial.println("  Irms (PROVISIONAL): NOT READY (no verified waveform)");
      Serial.printf("  Overcurrent limit : %.3f A\n",RATED_CURRENT_A*OVERCURRENT_RATIO);
      Serial.printf("  Overcurrent (TEST): %s\n",ampOvercurrent?"FAULT":"NORMAL");
    } else {
      Serial.println("  Irms              : NOT CALIBRATED");
      Serial.println("  Overcurrent       : NOT AVAILABLE");
    }
    Serial.printf("  Relative monitor  : %s\n",armed?"ARMED":(learning?"LEARNING":"DISARMED"));
    Serial.printf("  Relative status   : %s\n",
      !armed?"NOT_ARMED":(!load?"LOAD_OFF":(currentFault==CURRENT_OVER?"RELATIVE_OVER":(currentFault==CURRENT_UNDER?"RELATIVE_UNDER":"NORMAL"))));
    Serial.printf("  Baseline          : %.3f counts (NOT amperes)\n",baseline);
    Serial.printf("  Baseline learning : %u/%u frames\n",(unsigned)baselineN,(unsigned)BASELINE_FRAMES);
    Serial.println("FREQUENCY");
    if(isfinite(freqHz)) {
      Serial.printf("  Frequency         : %.3f Hz\n",freqHz);
      Serial.printf("  Range status      : %s\n",(freqHz>=49.0 && freqHz<=51.0)?"IN_RANGE":"OUT_OF_RANGE");
    } else {
      Serial.println("  Frequency         : NOT READY");
      Serial.println("  Range status      : NOT READY");
    }
    Serial.printf("  ZCD periods       : %u/%u\n",(unsigned)freqCount,(unsigned)FREQ_AVG_PERIODS);
    Serial.printf("  Frequency fault   : %s\n",freqFault?"FAULT":"NO FAULT");
    Serial.println("VOLTAGE THD (FFT HANN-WINDOW, PHYSICAL REFERENCE NOT VERIFIED)");
    if(thdValid) {
      Serial.printf("  THD FFT UNCORRECTED   : %.3f %%\n",thdUncorrectedPct);
      Serial.printf("  THD scalar baseline : %.3f %% (zero; no THD percentage subtraction)\n",THD_PRIOR_FAN_OFF_BASELINE_PCT);
      Serial.printf("  THD FFT NOISE-CORRECTED : %.3f %% (spectral power noise-floor correction)\n",thdAdjustedPct);
      Serial.printf("  FFT noise/bin power  : %.5f (ADC-counts squared FFT units)\n",fftNoisePower);
      Serial.printf("  THD status        : %s (indicative, reference unverified)\n",thdAdjustedPct>THD_INDICATIVE_LIMIT_PCT?"ABOVE_8_PERCENT":"AT_OR_BELOW_8_PERCENT");
      Serial.printf("  FFT out-of-band    : %.3f %%\n",residualPct);
      Serial.printf("  Fundamental       : %.3f counts\n",fundamentalCounts);
    } else {
      Serial.println("  THD FFT UNCORRECTED   : NOT READY");
      Serial.println("  THD FFT NOISE-CORRECTED : NOT READY");
      Serial.println("  THD status        : NOT READY");
    }
    Serial.println("  Method            : 256 ADC samples, 1024-point zero-padded FFT, Hann, H1..H9 narrow harmonic peaks");
    Serial.printf("  Indicative fault  : %s\n",thdFault?"FAULT":"NO FAULT");
    Telemetry labelSnapshot={};
    labelSnapshot.valid=valid;labelSnapshot.present=waveformReady;
    labelSnapshot.freq=(float)freqHz;
    labelSnapshot.uv=uv;labelSnapshot.ov=ov;labelSnapshot.oc=ampOvercurrent;
    labelSnapshot.freqFault=freqFault;labelSnapshot.thdIndicativeFault=thdFault;
    labelSnapshot.armed=armed;labelSnapshot.load=load;labelSnapshot.injected=false;
    labelSnapshot.relativeState=(uint8_t)currentFault;
    labelSnapshot.missed=missed;labelSnapshot.dropped=dropped;
    Serial.printf("FAULT TYPE          : %s\n",faultType(labelSnapshot).c_str());
    Serial.printf("DETECTED FAULTS     : %s\n",faultCodes(labelSnapshot).c_str());
    Serial.println("SYSTEM DIAGNOSTICS");
    Serial.printf("  Voltage ADC       : offset %.2f, min %u, max %u, rails %u\n",v.offset,v.minv,v.maxv,v.rails);
    Serial.printf("  Current ADC       : offset %.2f, min %u, max %u, rails %u\n",i.offset,i.minv,i.maxv,i.rails);
    Serial.printf("  Acquisition       : missed %lu, dropped %lu, max late %lu us\n",
      (unsigned long)missedTotal,(unsigned long)droppedTotal,(unsigned long)maxLate);
    Serial.printf("  ZCD rejected      : %lu\n",(unsigned long)zcdRejected);
    Serial.println("  THD validation    : PENDING");
    Serial.println("============================================================");
    if(!valid)Serial.println("WARNING: ADC near rail; voltage/current state updates suspended.");
    if(missed||dropped)Serial.println("WARNING: acquisition timing/queue issue in this frame; review data validity.");
  }
}

void setup() {
  Serial.begin(115200);delay(1200);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_V,ADC_11db);
  analogSetPinAttenuation(PIN_I,ADC_11db);
  pinMode(PIN_V,INPUT);pinMode(PIN_I,INPUT);
  q=xQueueCreate(4,sizeof(Frame));
  if(!q){Serial.println("ERROR: queue allocation failed");while(true)delay(1000);}
  Serial.println("STAGE 35 REV12 REV8 - LSQ-ALIGNED FFT HARMONIC AMPLITUDES + COMBINED TESTS");
  Serial.printf("COMMUNICATION | WIFI=%d BLYNK=%d\n",WIFI_ENABLED,BLYNK_ENABLED);
  Serial.printf("CALIBRATION | V_PER_COUNT=%.6f | I_AMPS_PER_SIGNAL_COUNT=%.8f | RATED_CURRENT_A=%.3f\n",V_PER_COUNT,I_AMPS_PER_SIGNAL_COUNT,RATED_CURRENT_A);
  #if WIFI_ENABLED
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_11dBm);
  if(strlen(WIFI_SSID)==0 || strcmp(WIFI_SSID,"REPLACE_WIFI_SSID")==0) Serial.println("IOT CONFIG ERROR | Set WIFI_SSID");
  if(strlen(WIFI_PASSWORD)==0 || strcmp(WIFI_PASSWORD,"REPLACE_WIFI_PASSWORD")==0) Serial.println("IOT CONFIG WARNING | Set WIFI_PASSWORD (empty only for open Wi-Fi)");
  if(strcmp(WIFI_SSID,"REPLACE_WIFI_SSID")!=0 && strcmp(WIFI_PASSWORD,"REPLACE_WIFI_PASSWORD")!=0) WiFi.begin(WIFI_SSID,WIFI_PASSWORD);
  else Serial.println("IOT | WiFi.begin skipped until credentials are configured");
  // Non-blocking: sampling must not wait for Wi-Fi.
  #endif
  #if BLYNK_ENABLED
  if(strncmp(BLYNK_TEMPLATE_ID,"REPLACE_",8)==0) Serial.println("IOT CONFIG ERROR | Set BLYNK_TEMPLATE_ID from successful Blynk test");
  if(strncmp(BLYNK_TEMPLATE_NAME,"REPLACE_",8)==0) Serial.println("IOT CONFIG ERROR | Set BLYNK_TEMPLATE_NAME from successful Blynk test");
  if(strcmp(BLYNK_AUTH_TOKEN,"REPLACE_AUTH_TOKEN")==0) Serial.println("IOT CONFIG ERROR | Set BLYNK_AUTH_TOKEN");
  Serial.printf("IOT CONFIG | WiFi_SSID=%s | WiFi_Password=%s | Blynk_Template=%s | Blynk_Auth=%s\n",
    (strlen(WIFI_SSID)>0 && strcmp(WIFI_SSID,"REPLACE_WIFI_SSID")!=0)?"SET":"MISSING",
    strcmp(WIFI_PASSWORD,"REPLACE_WIFI_PASSWORD")!=0?"SET":"MISSING",
    strncmp(BLYNK_TEMPLATE_ID,"REPLACE_",8)!=0?"SET":"MISSING",
    (strlen(BLYNK_AUTH_TOKEN)>0 && strcmp(BLYNK_AUTH_TOKEN,"REPLACE_AUTH_TOKEN")!=0)?"SET":"MISSING");
  Blynk.config(BLYNK_AUTH_TOKEN,BLYNK_SERVER_HOST,BLYNK_SERVER_PORT);
  // The network task owns all Blynk API calls; setup does not wait for cloud access.
  #endif
  Serial.println("STATUS: STAGE 35 REV12 - PHYSICAL FIRST; SOFTWARE/HYBRID EVENTS EXPLICITLY LABELLED; VALIDATION PENDING.");
  Serial.println("GPIO34 V / GPIO35 I / 1000 sample pairs per second / N=256 / 115200 baud");
  Serial.println("Frequency: positive ZCD, glitch rejection, median of 8 accepted periods; 49-51 Hz indicative band.");
  Serial.println("THD_V: 256 ADC samples, 1024-point zero-padded Hann FFT H1-H9 amplitude peaks + spectral noise correction; LSQ-aligned method; physical THD reference pending; indicative only.");
  Serial.printf("THD SCALAR BASELINE | FFT reference pending, offset=%.3f%% | RAW retained in Serial | physical THD confirmed alarms DISABLED\n",THD_PRIOR_FAN_OFF_BASELINE_PCT);
  Serial.println("Voltage K=1.02417 V/count (DMM validation pending); UV trip <210V, clear >215V, 2 frames.");
  Serial.println("Current KK=0.0082 A/signal count PROVISIONAL; OC limit 0.180 A = 1.20 × 0.150 A measured full-speed fan current (nameplate 0.25 A; Chapter 3 deviation).");
  Serial.println("Relative current: >120% or <80% of learned baseline, 20 frames (~5.12s); separate from calibrated absolute overcurrent.");
  Serial.println("SIM COMMANDS: o=overvoltage, t=THD, b=hybrid B (physical UV required), c=C, d=D, x=stop; 10 sec auto-timeout.");
  Serial.println("SIM THD t/b/c/d: per-command 8.5 -> 9.0 -> 9.5 -> 10.0 -> 10.5 -> 11.0 -> 11.5% (then stays 11.5%); fault threshold >8.0%");
  Serial.println("OTHER COMMANDS: g=one Sheets connectivity row, l=learn baseline, r=arm, u=disarm, h=help. No line ending.");
  Serial.println("Relearn baseline after changing fan speed. LOAD_OFF is NOT undercurrent. Raw ADC counts are NOT amperes.");
  Serial.println("Absolute overcurrent is ENABLED FOR EXPERIMENTAL TESTING ONLY; current accuracy is not validated.");
  Serial.println("Start with AC OFF. Use verified enclosed/protected test rig only.");
  Serial.println("TABLE 4.1 FAULTS: Undervoltage, Overvoltage, Overcurrent, Frequency Deviation, Excessive THD; Blynk V13 primary, V14 all (STRING).");
  // Create network and reporting tasks BEFORE the busy-loop sampler on Core 1.
  // The Arduino setup()/loop task also runs on Core 1 on standard ESP32 Arduino.
  // A priority-2 sampler created too early can starve setup() and prevent
  // creation of the network task altogether (observed in Rev4 logs).
  #if BLYNK_ENABLED
  Serial.println("IOT TASK | Creating network task on core 0 at priority 1, stack=24576 bytes");
  const BaseType_t n=xTaskCreatePinnedToCore(networkTask,"blynk_net",24576,nullptr,1,nullptr,0);
  if(n!=pdPASS) { Serial.println("ERROR: Blynk task creation failed"); while(true)delay(1000); }
  Serial.println("IOT TASK | CREATED");
  #endif
  #if SHEETS_ENABLED
  Serial.println("SHEETS TASK | Creating Google Sheets task on core 0 at priority 1");
  const BaseType_t sh=xTaskCreatePinnedToCore(sheetsTask,"sheets_net",12288,nullptr,1,nullptr,0);
  if(sh!=pdPASS){Serial.println("ERROR: Sheets task creation failed");while(true)delay(1000);}
  Serial.println("SHEETS TASK | CREATED");
  #endif
  const BaseType_t a=xTaskCreatePinnedToCore(reportTask,"report",8192,nullptr,1,nullptr,0);
  if(a!=pdPASS){Serial.println("ERROR: report task creation failed");while(true)delay(1000);}
  Serial.println("SYSTEM | Report task created");
  // Create sampler LAST; do not add delays to the 1 kHz sampling loop.
  Serial.println("SYSTEM | Creating sampling task LAST");
  const BaseType_t b=xTaskCreatePinnedToCore(sampleTask,"sample",4096,nullptr,2,nullptr,1);
  if(b!=pdPASS){Serial.println("ERROR: sampling task creation failed");while(true)delay(1000);}

}
void loop(){delay(1000);}
