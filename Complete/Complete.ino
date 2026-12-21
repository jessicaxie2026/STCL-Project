// --- Configuration and Thresholds ---
#define High_threshold1 1100    // Reference laser (Big Peaks)
#define Low_threshold1 630
#define High_threshold2 650     // Slave laser (Small Peaks)
#define Low_threshold2 600

#define pin_input1 A4
#define arraysize 400
#define dpin_in 8               // Manual switch
#define dpin_out 11             // Trigger input
#define pin_output2 DAC0

const float DAC_MIN_COUNTS = 500.0f;
const float DAC_MAX_COUNTS = 1500.0f;

// --- Global Variables ---
unsigned long t01, t02, t2, start_time, tstartsweep, time_peak;
unsigned long lock_start_ms = 0;   // millis() when 's' was sent; timestamps count from here
unsigned long period = 100;
int signalarray[arraysize];
int counter;
int max1 = 0;                   // height of reference peak 1
int Range = DAC_MAX_COUNTS - DAC_MIN_COUNTS;  // control swing: output = offset +/- Range/2
float offset = (DAC_MIN_COUNTS+DAC_MAX_COUNTS)/2;          // midpoint of the output (DAC counts)
float alpha2, error2, totalT;
float error = 0.0;
int dac_output = 0;          // last value written to the DAC
bool sweep_active = false;
bool prev_trigger_state = false;
bool trigger_active_high = true;
bool running = false;           // start stopped; send 's' to run
bool pid_active = true;         // false = PID stopped, DAC holds, error still reported

// Runtime-adjustable parameters
double alpha2_ref = 0.3172;
float laser2_K_p = 0;
float laser2_K_i = 1.644;
int sign2 = 1;


float laser2_error_signal_current = 0;
float laser2_error_signal_prev = 0;
float laser2_control_signal =Range / 2;

static inline float clampDACValue(float value) {
  if (value > DAC_MAX_COUNTS) return DAC_MAX_COUNTS;
  if (value < DAC_MIN_COUNTS) return DAC_MIN_COUNTS;
  return value;
}

// Make the controller state match the current DAC value (no jump when the PID starts or resumes)
void syncControlToDAC() {
  float c = (float)dac_output - offset + (Range / 2.0f);
  if (c > Range) c = (float)Range;
  if (c < 0.0f) c = 0.0f;
  laser2_control_signal = c;
  laser2_error_signal_prev = 0;
}

// Per-sweep report: output, timestamp, peak times, lock error
void reportSweep(double lockError) {
  Serial.print("output = ");
  Serial.print(dac_output);
  Serial.print(", time_ms = ");
  Serial.print(tstartsweep - lock_start_ms);   // ms from 's' to this sweep's trigger
  Serial.print(", ");

  Serial.print(t01); Serial.print(", ");
  Serial.print(t2); Serial.print(", ");
  Serial.print(t02); Serial.print(", Lock Error: ");
  Serial.println(lockError, 6);
}

// Parses "+0.1" / "-0.1" as a shift, anything else as an absolute value
double applyValue(double current, const char *arg) {
  if (arg[0] == '+' || arg[0] == '-') return current + atof(arg);
  return atof(arg);
}

void handleCommand(char *cmd) {
  char c = tolower(cmd[0]);

  if (c == 's') {                       // start (PID on)
    syncControlToDAC();
    sweep_active = false;
    counter = 0;
    pid_active = true;
    running = true;
    lock_start_ms = millis();           // timestamps restart from zero
    Serial.println("Lock started");
  }
  else if (c == 'q') {                  // stop everything (DAC holds last value, no error output)
    running = false;
    sweep_active = false;
    counter = 0;
    Serial.println("Lock stopped");
  }
  else if (c == 'h') {                  // stop the PID only: keep measuring, DAC holds
    pid_active = false;
    Serial.print("PID stopped, DAC holding at "); Serial.println(dac_output);
  }
  else if (c == 'g') {                  // resume the PID from the current DAC value
    syncControlToDAC();
    pid_active = true;
    Serial.print("PID resumed from DAC = "); Serial.println(dac_output);
  }
  else if (c == 't') {                  // th / tl -> start trigger on HIGH / LOW
    char level = tolower(cmd[1]);
    if (level == 'h') {
      trigger_active_high = true;
    } else if (level == 'l') {
      trigger_active_high = false;
    } else {
      Serial.println("Use th for HIGH or tl for LOW trigger");
      return;
    }
    prev_trigger_state = (digitalRead(dpin_out) == (trigger_active_high ? HIGH : LOW));
    Serial.print("Trigger start level = ");
    Serial.println(trigger_active_high ? "HIGH" : "LOW");
  }
  else if (c == 'o') {                  // o2400 -> set DAC; o+10 / o-10 -> shift DAC (PID must be stopped)
    if (running && pid_active) {
      Serial.println("PID is running. Send h to stop it first.");
    } else if (cmd[1] == 0) {
      Serial.println("Use oN (absolute) or o+N / o-N (shift)");
    } else {
      double v = applyValue((double)dac_output, cmd + 1);
      dac_output = (int)clampDACValue((float)v);
      analogWrite(pin_output2, dac_output);
      Serial.print("DAC output = "); Serial.println(dac_output);
    }
  }
  else if (c == 'k') {                  // kp0.7 / ki1.0 / kp+0.1 / ki-0.1
    char which = tolower(cmd[1]);
    char *arg = cmd + 2;
    if (which == 'p') {
      laser2_K_p = applyValue(laser2_K_p, arg);
      Serial.print("Kp = "); Serial.println(laser2_K_p, 6);
    } else if (which == 'i') {
      laser2_K_i = applyValue(laser2_K_i, arg);
      Serial.print("Ki = "); Serial.println(laser2_K_i, 6);
    } else {
      Serial.println("Use kpX or kiX");
    }
  }
  else if (c == 'a') {                  // a0.52 / a+0.01 / a-0.01
    alpha2_ref = applyValue(alpha2_ref, cmd + 1);
    Serial.print("alpha2_ref = "); Serial.println(alpha2_ref, 6);
  }
  else if (c == 'd') {                  // d1 / d-1 -> set sign2; d -> flip it
    char *arg = cmd + 1;
    if (arg[0] == 0) {
      sign2 = -sign2;
    } else {
      int v = atoi(arg);
      if (v > 0) sign2 = 1;
      else if (v < 0) sign2 = -1;
      else { Serial.println("Use d1, d-1, or d to flip"); return; }
    }
    Serial.print("sign2 = "); Serial.println(sign2);
  }
  else if (c == 'f') {                  // f2000 -> DAC offset (counts)
    offset = applyValue(offset, cmd + 1);
    Serial.print("offset = "); Serial.println(offset, 1);
  }
  else if (c == 'r') {                  // reset controller to the midpoint
    laser2_control_signal = Range / 2.0;
    laser2_error_signal_prev = 0;
    dac_output = (int)clampDACValue(offset);
    analogWrite(pin_output2, dac_output);
    Serial.println("Controller reset to midpoint");
  }
  else if (c == 'p') {                  // print status
    Serial.print("running = "); Serial.print(running);
    Serial.print("  pid_active = "); Serial.print(pid_active);
    Serial.print("  output = "); Serial.print(dac_output);
    Serial.print("  alpha2_ref = "); Serial.print(alpha2_ref, 6);
    Serial.print("  Kp = "); Serial.print(laser2_K_p, 6);
    Serial.print("  Ki = "); Serial.print(laser2_K_i, 6);
    Serial.print("  sign2 = "); Serial.print(sign2);
    Serial.print("  trigger = "); Serial.print(trigger_active_high ? "HIGH" : "LOW");
    Serial.print("  offset = "); Serial.print(offset, 1);
    Serial.print("  control = "); Serial.println(laser2_control_signal, 2);
  }
  else {
    Serial.println("Unknown command");
  }
}

void setup() {
  Serial.begin(115200);
  analogWriteResolution(12);
  analogReadResolution(12);
  pinMode(dpin_in, INPUT_PULLUP);
  pinMode(dpin_out, INPUT);

  laser2_control_signal = Range / 2.0;           // start at the midpoint
  dac_output = (int)clampDACValue(offset);       // remove these two lines if you
  analogWrite(pin_output2, dac_output);          // don't want DAC output at power-up

  Serial.println("Commands: s start, q stop all, h stop PID (keep error output), g resume PID, th/tl trigger on HIGH/LOW, oN set DAC (PID stopped), kpX Kp, kiX Ki, aX alpha ref, d1/d-1/d sign, fX offset, r reset, p status");
  Serial.println("X may be absolute (kp0.7, o2400) or a shift (kp+0.1, o+10)");
}

void readSerial() {
  static char buf[24];
  static uint8_t n = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (n > 0) {
        buf[n] = 0;
        handleCommand(buf);
        n = 0;
      }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = ch;
    }
  }
}

void loop() {
  readSerial();

  if (!running) return;

  bool manual_now = (digitalRead(dpin_in) == LOW);
  bool trigger_now = (digitalRead(dpin_out) == (trigger_active_high ? HIGH : LOW));

  if (!manual_now) {
    sweep_active = false;
    counter = 0;
    prev_trigger_state = trigger_now;
    return;
  }

  if (!sweep_active) {
    if (!prev_trigger_state && trigger_now) {
      start_time = micros();
      tstartsweep = millis();
      counter = 0;
      t01 = 0;
      t2 = 0;
      t02 = 0;
      sweep_active = true;
    }
    prev_trigger_state = trigger_now;
    return;
  }

  int sample = 0;

  if (millis() - tstartsweep > period) {
    if (counter == 0) Serial.println("Missing peak: reference peak 1");
    else if (counter == 1) Serial.println("Missing peak: slave peak");
    else if (counter == 3) Serial.println("Missing peak: reference peak 2");
    else Serial.println("Missing peak: unknown peak");
    sweep_active = false;
    counter = 0;
  } else {
    sample = analogRead(pin_input1);

    // Reference peak 1
    if (counter == 0 && sample > High_threshold1) {
      time_peak = micros();
      int i = 0;
      int mx = 0;
      do {
        if (sample > mx) mx = sample;
        if (i < arraysize) signalarray[i] = sample;
        sample = analogRead(pin_input1);
        i++;
      } while (sample > Low_threshold1 && i < arraysize);
      max1 = mx;
      t01 = time_peak - start_time + peakfinder(i, micros() - time_peak);
      counter++;
    }

    // Slave peak (first of the two)
    else if (counter == 1 && sample > High_threshold2) {
      time_peak = micros();
      unsigned long current_offset = time_peak - start_time;
      if (current_offset > t01 && (current_offset - t01) < 10000) {
        int i = 0;
        do {
          if (i < arraysize) signalarray[i] = sample;
          sample = analogRead(pin_input1);
          i++;
        } while (sample > Low_threshold2 && i < arraysize);
        t2 = current_offset + peakfinder(i, micros() - time_peak);
        counter++;
      } else {
        Serial.println("Missing peak: slave peak");
        sweep_active = false;
        counter = 0;
      }
    }

    // Second slave peak (just skipped over)
    else if (counter == 2 && sample > High_threshold2) {
      int i = 0;
      do {
        sample = analogRead(pin_input1);
        i++;
      } while (sample > Low_threshold2 && i < arraysize);
      counter++;
    }

    // Reference peak 2
    else if (counter == 3 && sample > High_threshold1) {
      time_peak = micros();
      int i = 0;
      int mx = 0;
      do {
        if (sample > mx) mx = sample;
        if (i < arraysize) signalarray[i] = sample;
        sample = analogRead(pin_input1);
        i++;
      } while (sample > Low_threshold1 && i < arraysize);

      if (mx >= (max1 * 7) / 10) {          // at least 70% of reference peak 1's height
        t02 = time_peak - start_time + peakfinder(i, micros() - time_peak);
        sweep_active = false;
        counter++;
      }
      // otherwise it was a small peak, so keep waiting for the real one
    }
  }

  // End of sweep (complete or failed): compute error, update controller (if PID active), report
  if (!sweep_active) {
    double lockError = 9999.0;

    if (t01 != 0 && t2 != 0 && t02 != 0 && t2 > t01 && t2 < t02) {
      error2 = (double)t2 - t01;
      totalT = (double)t02 - t01;
      alpha2 = error2 / totalT;
      lockError = alpha2_ref - alpha2;

      if (pid_active) {
        laser2_error_signal_current = lockError;

        float delta_laser2 = (laser2_K_p * (laser2_error_signal_current - laser2_error_signal_prev)) +
                             (laser2_K_i * laser2_error_signal_current);
        laser2_control_signal += (sign2 * delta_laser2);
        if (laser2_control_signal > Range) laser2_control_signal = (float)Range;
        if (laser2_control_signal < 0.0f) laser2_control_signal = 0.0f;

        error = offset + laser2_control_signal - (Range / 2.0);
        dac_output = (int)clampDACValue(error);
        analogWrite(pin_output2, dac_output);

        laser2_error_signal_prev = laser2_error_signal_current;
      }
    }

    reportSweep(lockError);
  }

  prev_trigger_state = trigger_now;
}

// Savitzky-Golay Peak Finder
unsigned long peakfinder(int number, unsigned long duration) {
  if (number < 13) return 0;
  unsigned long dt = duration / number;
  int prev_d = 0;

  for (int j = 6; j < (number - 7); j++) {
    int current_d = int(6 * signalarray[j+6] + 5 * signalarray[j+5] + 4 * signalarray[j+4] +
                        3 * signalarray[j+3] + 2 * signalarray[j+2] + signalarray[j+1] -
                        signalarray[j-1] - 2 * signalarray[j-2] - 3 * signalarray[j-3] -
                        4 * signalarray[j-4] - 5 * signalarray[j-5] - 6 * signalarray[j-6]);

    if (current_d <= 0 && j > 6) {
      return (unsigned long)((j + (double)current_d / (prev_d - current_d)) * dt);
    }
    prev_d = current_d;
  }
  return 0;
}
