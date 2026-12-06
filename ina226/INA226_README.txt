ES 155 – TERRAIN-AWARE ELECTRIC ASSIST BICYCLE
INA226 POWER MONITOR – FIRMWARE INTEGRATION HANDOFF
Prepared for team firmware integration | December 6, 2026

1. PURPOSE
The INA226 measures DC battery-line current through an external high-side shunt and measures load-side bus voltage. The main ESP32 can use these readings for battery-current feedback, power monitoring, and energy logging. Battery current is not necessarily equal to motor winding current under PWM operation.

2. HARDWARE AND WIRING
The standalone test was performed using a XIAO ESP32 with SDA on D7 and SCL on D10. The sensor was detected at I2C address 0x44.
For the main standard ESP32 DevKit, the intended wiring is:
  INA226 VCC -> ESP32 3V3
  INA226 GND -> ESP32 GND (common with battery negative through non-isolated buck)
  INA226 SDA -> GPIO 21 (verify against existing firmware)
  INA226 SCL -> GPIO 22 (verify against existing firmware)
  INA226 ALERT -> unused
  INA226 IN+ -> small shunt sense screw on fused battery-positive side
  INA226 IN- -> small shunt sense screw on load/controller-positive side
  INA226 VBUS -> load/controller-positive side of shunt

High-current path: battery positive -> fuse -> external shunt -> motor controller(s) positive. Battery negative returns directly to the controllers. Never route motor current through ESP32 ground pins. Use the small shunt screws for Kelvin sensing and large screws for power cables. Verify that the module's onboard shunt is not connected in parallel with the external shunt. If total battery energy is required, the buck converter positive feed must also be downstream of the shunt; otherwise its consumption is excluded. Retain the team's existing safety switches and protection circuitry.

3. CALIBRATION CONSTANTS (KEEP THESE)
  INA_ADDR = 0x44
  R_SHUNT = 0.00209517 ohm (effective calibrated resistance, 2.09517 milliohm)
  SHUNT_OFFSET = -0.00000947 V (-9.47 microvolt)
  BUS_GAIN = 1.0
  BUS_OFFSET = 0.0 V

The effective resistance is an empirical calibration constant, not a verified physical shunt nameplate rating. Do not substitute the original assumed 0.0015 ohm value or apply the default calibration of a library intended for an onboard shunt. The bus voltage has not been independently calibrated; unity gain and zero offset retain the factory-scaled measurement.

4. REGISTER READS AND EQUATIONS
Only Wire.h is needed. I2C registers are 16-bit, MSB first.
  Configuration register: 0x00
  Shunt voltage register: 0x01 (signed int16_t)
  Bus voltage register: 0x02 (unsigned uint16_t)
  Manufacturer ID: 0xFE, expected 0x5449
  Device ID: 0xFF, expected (value & 0xFFF0) == 0x2260

  rawShuntVoltage = (int16_t)rawShunt * 2.5e-6; // V
  rawBusVoltage = rawBus * 0.00125;             // V
  current_A = (rawShuntVoltage - SHUNT_OFFSET) / R_SHUNT;
  voltage_V = rawBusVoltage * BUS_GAIN + BUS_OFFSET;
  power_W = voltage_V * current_A;
  energy_Wh += power_W * dt_seconds / 3600.0;

SHUNT_OFFSET is negative, so subtracting it adds 9.47 microvolt. Do not correct the offset twice. Software calculates current and power directly from voltage registers; no INA226 current-register calibration is needed for this approach. Preserve signed readings for diagnostics. Energy is load-side energy; battery-terminal energy would additionally include shunt and upstream losses.

5. TESTING AND RESULTS
Initial calibration used a current-limited bench supply and resistive load, with nominal reference levels of 0, 0.25, 0.50, 0.75, and 1.00 A. A gain/offset fit was used to obtain the constants above. A subsequent verification used 0, 0.20, 0.40, 0.60, 0.80, and 1.00 A. Approximate steady-state mean readings:
  Reference A     INA226 A
  0.00           -0.0002
  0.20            0.2003
  0.40            0.3995
  0.60            0.6003
  0.80            0.8007
  1.00            1.0001

These results show good low-current repeatability and agreement with the nominal bench supply reference. One 0.82904 A reading occurred during the 0.8-to-1 A transition and should not be counted as a steady-state error. The reference current values are inferred from the agreed test sequence; independent reference instrument accuracy was not established. High-current accuracy and bus-voltage accuracy at battery voltage have not yet been verified. Do not claim full-range validation.

6. IMPORTANT SAMPLING CONFIGURATION
The verified standalone sketch used configuration 0x4527 (16-sample averaging, 1.1 ms bus and shunt conversions, continuous mode). This gives a fresh averaged measurement approximately every 35.2 ms, or 28 Hz, not 100 Hz. The sketch printed every 500 ms for bench testing. Do not carry that blocking delay into the integrated firmware.
If the existing current-control loop requires ~100 Hz fresh sensor data, a possible configuration is 0x4327 (4-sample averaging, 1.1 ms each conversion; nominal update interval 8.8 ms). This faster setting has not been tested and must be validated for noise, offset, timing, and controller stability before using it for closed-loop motor control. Do not treat repeated reads of the same conversion as fresh independent data.

7. INSTRUCTIONS FOR CLAUDE / FIRMWARE INTEGRATION
- Inspect the existing project firmware before editing. Preserve existing control logic, sensor drivers, BLE, safety interlocks, and logging.
- Reuse the existing I2C bus and its actual SDA/SCL assignments; do not blindly call Wire.begin again or change its clock speed. Ensure 0x44 does not conflict with another device. Coordinate shared bus access if tasks run concurrently.
- Extract INA226 initialization and register reads from the accompanying standalone sketch into the existing firmware structure. Do not copy its setup(), loop(), blocking delays, or infinite error loops into the main application.
- Preserve the calibrated equations and constants above. Expose battery voltage (V), battery current (A), power (W), energy (Wh), timestamp, and measurement validity to the existing application. Use elapsed monotonic time for energy integration and do not integrate across invalid/stale samples or long gaps.
- Check I2C read/write success and sensor identity. Track stale data/conversion freshness, handle missing sensor and communication faults, and reject invalid measurements. If current feedback is required for safe operation, inhibit/ramp assist to a safe state on sensor failure using the existing safety architecture. Do not silently replace failed feedback with zero current.
- Use a sampling configuration compatible with the existing controller and logging rates. Validate any changes to conversion timing/averaging; account for measurement delay. Keep serial logging nonblocking or rate limited.
- Do not reinterpret battery current as motor phase/winding current. Review any current limits, control gains, and energy calculations that assume motor current.
- Provide a concise summary of changed files, pins, sampling rates, data fields, and error handling so the team can review the implementation. Do not invent hardware details or claim an untested integration works.

8. BEFORE FULL-POWER OPERATION
Verify physical shunt current/mV rating, module wiring, secure insulated high-current terminals, appropriate fused wiring, and battery maximum charged voltage including transients (INA226 operating bus limit 36 V). Check VBUS against a multimeter at operating voltage with no low-ohm load attached. Test progressively higher current in a controlled setup with suitable rated equipment; do not extrapolate the 0–1 A calibration into a claim of full-current accuracy. Check noise with motor controllers operating and verify safety shutdown behavior. The standalone code is a bench-tested starting point, not a validated final motor controller.
