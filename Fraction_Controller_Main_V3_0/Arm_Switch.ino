// ARM SWITCH
//
// The ESP32 can now be powered (external battery) BEFORE the ESC battery is
// connected. In that case the old "hold the signal low for 2.5 s, then start
// DShot" sequence in setup() ran with no ESC listening, so the ESCs never saw it
// and never armed.
//
// Now setup() only pulls the three ESC signal lines LOW and waits. DShot does not
// start until you flip the arm switch (radio channel ARM_CHANNEL):
//
//   DISARMED  signal lines held low, no DShot, motors cannot move
//      |  switch ON + weapon stick at zero + lines have been low for 2.5 s
//      v
//   ARMING    DShot starts, sending zero throttle (AlfredoDShot holds zero ~1.2 s,
//      |      and AM32 needs ~1 s of zeros before it arms)
//      v
//   ARMED     normal driving
//
// Switch OFF at any time (for 0.2 s) goes straight back to DISARMED: DShot stops, the
// ESCs lose their signal and stop the motors. Flipping the switch ON again repeats
// the whole sequence, so it also works after you swap/reconnect the ESC battery.
//
// Typical use:  power the ESP32  ->  connect the ESC battery  ->  wait for the ESC
// startup beeps  ->  weapon stick to zero  ->  flip the arm switch ON.
//
// If the radio link drops, the arm state is left alone (the existing failsafe in
// update_motors() already forces zero throttle), so a brief link glitch does not
// make you re-arm.

void print_arm_state()   // used by print_status()
{
  Log.printf("Arming: %s%s%s\n",
             escs_running ? "ARMED" : "DISARMED",
             arm_note[0] ? " - " : "", arm_note);
}

// Drops DShot and pulls all three ESC signal lines low. This is exactly what
// AlfredoDShot::releaseBootloader() did in setup(), minus the 2.5 s delay (the delay
// is now tracked with lines_low_since so loop() keeps running and the watchdog stays fed).
void hold_escs_low()
{
  reset_esc(esc_R);
  reset_esc(esc_L);
  reset_esc(esc_W);
  AlfredoDShot::releaseBootloader(PIN_ESC_L, 0);   // 0 = pull low and return at once
  AlfredoDShot::releaseBootloader(PIN_ESC_R, 0);
  AlfredoDShot::releaseBootloader(PIN_ESC_W, 0);
  lines_low_since = millis();
  escs_running = false;
}

// Stops one ESC object and puts it back to its power-on state. end() alone would
// leave the old "EDT seen", temperature, voltage and current values in place, so
// after a re-arm the code would think EDT was still enabled (the ESC forgets it
// when it reboots) and show stale numbers. Rebuilding the object clears all of it.
void reset_esc(AlfredoDShot &e)
{
  e.end();
  e.~AlfredoDShot();
  new (&e) AlfredoDShot();
}

// Starts DShot on all three ESCs, same calls setup() used to make.
void start_escs()
{
  esc_R.begin(PIN_ESC_R, DSHOT600, true, MOTOR_POLES);
  esc_L.begin(PIN_ESC_L, DSHOT600, true, MOTOR_POLES);
  esc_W.begin(PIN_ESC_W, DSHOT600, true, MOTOR_POLES);
  escs_running = true;
  edt_sent[0] = edt_sent[1] = edt_sent[2] = 0;   // allow the EDT enable command right away
}

// Call once per loop(), after update_channels().
void update_arm_switch()
{
  if (!rc_status) return;   // no radio link: leave things as they are (see top of file)

  bool sw_on = duty[ARM_CHANNEL] > ARM_ON_ABOVE;

  if (!sw_on)
  {
    arm_note = escs_running ? "" : "switch is OFF";
    if (!escs_running) { switch_off_since = 0; return; }
    // armed: only disarm after the switch has read OFF for a moment
    if (switch_off_since == 0) switch_off_since = millis();
    if (millis() - switch_off_since >= ARM_OFF_DEBOUNCE_MS)
    {
      hold_escs_low();
      switch_off_since = 0;
      arm_note = "switch is OFF";
      Log.println("ARM SWITCH OFF -> DISARMED");
    }
    return;
  }

  switch_off_since = 0;
  if (escs_running) { arm_note = ""; return; }

  // Switch is ON but the ESCs are not started yet. Check the conditions in order.
#if REQUIRE_WEAPON_ZERO_TO_ARM
  int wep_stick = map(duty[3], -100, 100, 0, 100);   // same mapping update_motors() uses
  if (wep_stick > 5)
  {
    arm_note = "lower the weapon stick to zero";
    return;
  }
#endif
  if (millis() - lines_low_since < ESC_LOW_HOLD_MS)
  {
    arm_note = "waiting, signal lines held low";
    return;
  }

  start_escs();
  arm_note = "";
  Log.println("ARM SWITCH ON -> ARMING (DShot started)");
}
