# Astro Pi EDL

Mars entry simulation and Sense HAT drop recording. The main program is
`src/edl_flight_computer/run.py`.

## Install and run

From the repository root in PowerShell:

```powershell
python -m venv .venv
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
.\.venv\Scripts\Activate.ps1
python -m pip install -e .
python -m edl_flight_computer.run earth
python -m edl_flight_computer.run mars
```

Skip creating `.venv` if it already exists. For Raspberry Pi installation and
calibration, see [Pi setup](docs/raspberry_pi_setup.md).

## Code layout

`run.py` selects a mission and imports only its entry point. With no argument it
starts Earth recording. It holds the settings for both missions and passes them
to their separate execution modules:

```sh
python -m edl_flight_computer.run earth
python -m edl_flight_computer.run mars
```

You can also launch either mission directly with
`python -m edl_flight_computer.earth.drop` or
`python -m edl_flight_computer.mars.sim`. Earth runs headless on real hardware
and opens sensor controls when using the emulator. Mars opens its
mission, plot, and optional emulator windows. Use **Stop and close** in the Mars
mission window to save and close the group.

Mission-specific code lives in `earth/` and `mars/`. Shared components live
in `shared/`; the package root contains only `run.py` and `__init__.py`.

```text
src/edl_flight_computer/
    run.py
    __init__.py
    earth/
        drop.py, ekf.py
    mars/
        sim.py, model.py, state.py, led_grid.py, status_window.py, plot_window.py
    shared/
        hardware.py, sensors.py, telemetry.py, phases.py,
        downlink.py, ground_station.py, live_plot.py, landing_email.py
```

The old flat module paths have been replaced by these package paths. The
`edl_flight_computer.run earth` and `edl_flight_computer.run mars` launch commands
remain unchanged.

| File | Responsibility |
| --- | --- |
| `run.py` | Earth/Mars configuration and launcher; defaults to Earth |
| `earth/drop.py` | Earth recording loop, release and landing detection |
| `earth/ekf.py` | Earth's vertical displacement/velocity estimator |
| `mars/sim.py` | Mars flight loop and desktop mission lifecycle |
| `mars/model.py` | Mars simulation's atmosphere, flight equations, Euler integration, and peak tracking |
| `mars/state.py` | Mars mission state and playback clock |
| `shared/phases.py` | Common mission phase names |
| `mars/status_window.py` | Mars mission readouts, speed buttons, and display updates |
| `mars/plot_window.py` | Mars plots, their separate process, and PNG saving |
| `mars/led_grid.py` | Altitude/time LED trail and event colors |
| `shared/sensors.py` / `shared/hardware.py` | Sensor polling and real-board/emulator connection |
| `shared/telemetry.py` | CSV output |
| `shared/downlink.py` | UDP telemetry and event packets to the ground station |
| `shared/ground_station.py` | Laptop ground station: events, link status, packet log, live plots |
| `shared/landing_email.py` | Landing report messages and SMTP delivery from the laptop |
| `shared/gmail_email.py` | Gmail API delivery from the laptop over HTTPS |
| `shared/live_plot.py` | Ground station's telemetry plots (visualization only) |

## Ground station downlink

Both missions send periodic **telemetry** snapshots and critical **events** to a
ground station laptop over UDP. Mars events are entry interface, confirmed peak
velocity, heating, and deceleration, parachute deployment, heat shield jettison,
backshell/chute separation, terminal and powered descent, skycrane lowering,
the landing warning, rover touchdown (landing or impact), and early stop. Earth events
are recording start, calibration complete, release, confirmed landing (with
flight time), and stop. Each event is also printed in the flight terminal.

Configure the shared `GROUND_STATION` dictionary in `run.py`:

| Setting | Meaning |
| --- | --- |
| `enabled` | `False` creates no socket |
| `host` | Laptop's Wi-Fi IPv4 address for Pi runs; `127.0.0.1` (the default) for a ground station on the same computer, e.g. the Mars simulator or emulator runs |
| `port` | UDP port, default 8765; must match the receiver |

Telemetry rates are `MARS_SETTINGS['telemetry_hz']` (10 Hz real time, independent
of playback speed) and `EARTH_SETTINGS['telemetry_hz']` (20 Hz). Events are sent
immediately and repeated three times, 0.25 s apart, with the same `event_id`; the
ground station shows the first copy. Every packet is one JSON object:

```json
{"v": 1, "type": "event", "mission": "mars", "run": "run_20261117_...", "seq": 42,
 "time_s": 512.3, "event_id": 4, "event": "landing", "message": "...", "data": {...}}
```

Telemetry packets have `"type": "telemetry"` and carry the full CSV row (Mars) or
plot snapshot (Earth) in `data`. `run` is the flight CSV's file name, and `seq`
counts every datagram so the receiver can report packet loss. Network errors never
stop the flight loop. The Pi's CSV remains the authoritative record.

Start a ground station on the laptop before the run:

```sh
python -m edl_flight_computer.shared.ground_station
```

The ground station listens on UDP port 8765 by default. Use `--port` to
override it. The terminal prints events as they arrive, with a landing banner, and a
once-per-second status line showing key telemetry, packet loss, and `NO SIGNAL`
after two silent seconds. A plot window (`shared/live_plot.py`) shows the
telemetry: Earth sensor and vertical EKF panels for drops, and altitude, speed,
heat flux, load factor, and board pressure/temperature for Mars. The laptop saves a PNG when it
receives a run-ending event, switches to another run, or closes the plot window.
The PNG shows the telemetry retained in the live plot. It is saved next to the
packet log as `ground_<timestamp>_plot_<number>_<run>.png` by default.
The station uses the landing event or a `landed` telemetry sample to confirm
landing. It briefly waits for the landing event and final sample if needed,
then saves the available plot in the background while the window stays open.
The ground station appends events and telemetry to `logs/ground_<timestamp>.jsonl`.
The Earth log stores the slim telemetry snapshot at up to 10 Hz, plus the final
received sample and one record per event. Snapshots include phase, sensors,
EKF displacement and velocity with uncertainty, IMU magnitudes, and active faults.
The landing event carries the elapsed time from release through confirmation.
Thinning creates sequence gaps in the Earth JSONL; the live link-loss display
uses the incoming packets before thinning.
`--log PATH` sets the location and filename prefix for both outputs.
`--no-log` disables the packet log. `--no-plot` runs without a plot window or PNGs.

### Ground station landing email

On the downlink PC, edit `LANDING_EMAIL` near the top of
`src/edl_flight_computer/run.py`. Use your email address or an alias your SMTP
server allows. Include your own address in the recipient list if you want a copy.

```python
LANDING_EMAIL = {
    'sender': 'you@example.com',
    'recipients': ['you@example.com', 'teammate@example.com'],
}
```

#### Gmail API over HTTPS

1. Install the optional Gmail dependencies on the Windows downlink PC with
   `python -m pip install -e ".[gmail]"`.
2. In Google Cloud, enable the **Gmail API**. In **Google Auth Platform**,
   configure an **External** app in **Testing** and add your personal Gmail
   address as a test user. In **Data Access**, add the `gmail.send` scope.
   Create a **Desktop app** OAuth client and download its JSON file.
   [Google's desktop setup guide](https://developers.google.com/workspace/gmail/api/quickstart/python)
3. Keep the JSON outside the repository. In `LANDING_EMAIL`, set
   `gmail_client_file` to its path and `sender` to the Gmail test account.
   For example, use `'C:/Users/you/Downloads/gmail-client.json'`.
4. Run `python -m edl_flight_computer.shared.ground_station --check-email` and
   approve Gmail sending in your browser. The check sends no email. It stores
   the authorization in Windows Credential Manager. Google expires Testing
   authorizations after seven days, so repeat the check before the demo.
   [Google's token lifetime guidance](https://developers.google.com/identity/protocols/oauth2#expiration)

#### Gmail SMTP

Leave `gmail_client_file` blank to use Gmail SMTP. Set these environment
variables on the downlink PC and use a Google app password.

| Variable | Value |
|---|---|
| `EDL_SMTP_HOST` | `smtp.gmail.com` |
| `EDL_SMTP_PORT` | Defaults to `587` with STARTTLS. Port `465` uses implicit TLS. |
| `EDL_SMTP_USER`, `EDL_SMTP_PASSWORD` | Set both if the SMTP server requires authentication. Keep credentials out of the repository. |

To verify the mail connection and sign-in before the demo, run this from the
PowerShell window where you set the SMTP variables. The check sends no email
and does not start the UDP receiver.

```powershell
python -m edl_flight_computer.shared.ground_station --check-email
```

#### Run the ground station

Start the ground station after setting up Gmail:

```powershell
python -m edl_flight_computer.shared.ground_station
```

When the ground station receives a confirmed landing for either Earth or Mars,
it saves the PNG and sends one email for that run. Earth emails include flight
time through confirmation (including settling) and estimated vertical
displacement from release. Mars emails include simulated touchdown time and,
when available, touchdown speed and distance from the landing target. The Pi
keeps its full-rate Earth flight CSV. The ground station prints the send result,
and the PNG remains on disk if delivery fails. Runs without a receiving ground
station generate no email.

## Fault detection

Each mission range-checks raw sensor readings against `fault_limits` in `run.py`,
which maps a channel to its nominal `(low, high)` range (`None` = no limit). A
reading outside its range for 0.5 s sends a `fault` event; back in range for
0.5 s sends `fault_cleared`. Active faults are listed in every telemetry
packet's `faults` field and on the ground station status line. Both missions
check temperature (overtemp), humidity, and pressure (`ENVIRONMENT_LIMITS`).
Mars can also check gyro rotation if you enable the thresholds in `run.py`.
Checks use real time at every sensor poll. With the emulator, trigger a fault by moving a
sensor slider out of range. Tune the temperature limit to the packaged board's
idle reading: Pi CPU heat raises it.

`peak_tracker` remembers the highest heating, strongest braking acceleration, and speed seen so
far. It reports a peak once the signal stays 1% below that maximum for one
simulated second. It also keeps the time and altitude where the maximum occurred.

## Configure the run

Edit the two settings dictionaries in `run.py`. Direct module launches also use
these same defaults:

| Run | Settings |
| --- | --- |
| Mars simulation | `MARS_SETTINGS`: entry conditions, vehicle and parachute parameters, update rate, playback speed |
| Live Earth drop | `EARTH_SETTINGS`: detector thresholds, pressure corrections, hardware and laptop streaming |

Earth uses the connected Sense HAT or automatically falls back to the emulator.
Real hardware opens no windows. Emulator fallback opens its sensor controls and
LED display using the same board instance as the recorder. A vertical EKF estimates displacement and
velocity from sensors; the configured Earth flight trajectory is not run. See
the recording and laptop plotting instructions below.

Mars uses the connected Sense HAT or falls back to the emulator. It uses the flight
equations and records both model values and board readings; the EKF is not run.
The mission window opens automatically; when the
emulator is selected, its controls and live LED display open beside it. Closing
the mission window stops the run and closes the windows. A separate process
renders the live flight plots so rendering does not block the mission
display or emulator. The Mars windows and saved plots always use dark mode.

Each Mars run saves its files in `logs/run_YYYYMMDD_HHMMSS_microseconds/`.
The images are saved when the mission finishes or you choose **Stop and close**.

- `run_<timestamp>.csv` with the flight and sensor data
- `run_<timestamp>.png` with the full-flight plots
- `run_<timestamp>_descent_detail.png` with the plots zoomed into descent
- `run_<timestamp>_time.png` with the flight variables plotted against simulated time
- `run_<timestamp>_trajectory.png` with the 3D trajectory and longitude/latitude ground track
- `final_mission_window.png` with the final mission readouts
- `final_emulator.png` with the final emulator display when the emulator is open

`MARS_SETTINGS['updates_per_sim_second'] = 3.0` in `run.py` sets the flight-state, display,
and plot resolution per simulated second. The real update rate is this value
multiplied by `time_scale`: 3 Hz at 1x and 30 Hz at 10x. Every published state
is plotted and logged. Sensors are still
polled independently at up to 200 Hz. Euler integration uses internal steps no larger
than 0.02 simulated seconds. `time_scale` defaults
to 10 for Mars, so the current case reaches touchdown after about 37 real
seconds (about 371 simulated seconds). Set it to 1 for real time. The Earth recorder
uses real elapsed time and is independent of these playback settings.
Select **1x**, **2x**, **5x**, **10x**, or **50x** beside mission time during a run.
The default remains **10x**. State, mission-display, and plot refresh rates target
3, 6, 15, 30, or 150 Hz
respectively. Mission time accumulates
continuously across speed changes instead of being rescaled retroactively.
Mars CSV columns are ordered as `time_s`, phase, calculated values, then raw
sensor values. `time_s` is simulated mission time. Playback speed and sensor
poll timestamps stay internal. Speed is air-relative, and altitude changes at
`V * sin(FPA)`. The CSV and UDP telemetry include latitude, longitude, downrange,
and crossrange. Downrange and crossrange are measured along and across the
great circle defined by the entry point and heading.

`acceleration_m_s2` is the ground-relative speed derivative, `dV/dt`: negative when
slowing and positive when speeding up. It is along the flight path, rather than
vertical. `g_load` is that signed acceleration divided by local gravity.
Downward motion is represented by negative `vertical_velocity_m_s`; accelerating
downward in free fall increases speed, so `dV/dt` is positive in that case.
`vertical_acceleration_m_s2` is the derivative of vertical velocity, positive
upward. The simulation also publishes `mach` and
`equilibrium_speed_m_s`, which is populated during descending flight under canopy.
The Mars CSV and downlink also report vehicle Cd, canopy Cd, total effective Cd and Cl, and
vehicle, canopy, and total drag. Canopy Cd is blank while stowed.
Total Cd uses the vehicle reference area: `(vehicle Cd * vehicle area + canopy Cd * canopy area) / vehicle area`,
with zero canopy drag area while stowed or released. Total Cl is the vehicle Cl
during entry and zero after chute deployment.

The **Altitude plots** tab shows downrange, velocity magnitude, along-path
acceleration, flight-path angle, dynamic pressure, atmospheric density, total
drag, convective heating, and total Cd and Cl. The drag plot preserves both sides
of the deployment jump. Use **Descent detail** to zoom in on the descent.
The **Time plots** tab shows altitude, downrange, crossrange, bank angle, airspeed,
along-path acceleration, dynamic pressure, drag, and aerodynamic lift against
simulated mission time in seconds.
The **Trajectory and ground track** tab pairs the 3D path with latitude and
longitude, marking chute deployment and ground contact. A dashed red circle
shows the 1 km radius around the configured landing target, with a close-up
of the target area.

Bank steering and wind are on by default. Both have an `enabled` flag in `run.py`.
The heading controller banks toward a waypoint during entry. The waypoint uses
the landing target latitude and adds `waypoint_east_offset_deg` to its longitude.
Set the same `wind['seed']` for guided and unguided runs to compare their ground tracks.
If the seed is `None`, the simulation generates one and saves it in
`wind_seed.txt` next to the run CSV. The CSV records both wind components,
ground speed, and commanded bank angle.
The landing demo defaults to seed `40` so the tuned approach is repeatable.
Other winds can produce misses, which are reported at touchdown.

Peak heating and entry peak deceleration are detected during
the run. A peak is confirmed after the signal stays at least 1% below its
observed maximum for one simulated second. The first confirmed entry deceleration
peak emits one `peak_acceleration` event. Both peak events report the airspeed
sampled at the peak.
The 8x8 LED display maps
mission time left to right and altitude top to bottom. A dim cyan trail shows
the trajectory. The current position blinks white over the trail and event markers.
Persistent event markers are red
for entry peak deceleration, orange for peak heating,
blue for parachute deployment, yellow for near-terminal descent, coral for shield
jettison, cyan for backshell separation, pink for engine ignition, and teal for
entry interface. Markers use the
event or peak's simulated time and altitude. Shared cells
cycle through event colors every 0.6 real seconds instead of overwriting them.
The time axis starts at 0–400 simulated seconds, or 50 seconds per column,
and doubles if needed. The nominal 120 km entry gives 15 km per row.
The altitude range expands if exceeded. The mission
window keeps the mission readouts; grid-axis details are comments in `mars/led_grid.py`. The grid continues cycling after landing
until the window is closed. The bottom-right cell `(7, 7)` turns solid green
for a soft landing or red for an impact, overriding the trajectory/event color.
The white position marker turns off at ground contact.
Stopping or cancelling before ground contact does not turn it green.
LEDs clear when the application closes or a new
run starts. The
terminal reports the maximum's time and altitude when the peak is confirmed. The CSV
records the calculated values and phase; peak events appear in the terminal, the
LED display, and the ground station downlink. A later, higher heating
maximum rearms detection. Peaks awaiting a sustained decrease remain unconfirmed.

Mars defaults to a guided approach to the 49.02° N, 188.15° E landing site.
The initial speed and flight-path angle are inertial. See the
[EDL architecture and entry conditions](docs/mars_edl_model.md) for the
step-by-step model, force balances, and workbook sizing.
`MARS_SETTINGS['parachute']` configures the
17 m canopy and the optional canopy equilibrium check. The deployment
event fires at the Mach 1.8 crossing.
The terminal prints events as `[time] [altitude] EVENT name: value unit`. For
`parachute_deploy`, the terminal prints Mach and the estimated canopy opening
load. The estimate multiplies steady canopy drag at deployment by the configured
opening factor of 1.4. The UDP event includes the factor and load, speed,
Mach, dynamic pressure, along-path acceleration, and vehicle and canopy drag.
The CSV records the factor and load at the deployment crossing.

The model computes Mach from `V / sqrt(gamma * R * T)` using air-relative speed.
It uses the pure CO₂ gas constant of 188.9 J/(kg·K) for density and sound
speed, and derives `gamma = cp / (cp - R)` from a temperature-dependent CO₂
heat capacity. The current atmosphere is isothermal at 214 K, which gives
a sound speed of about 232.3 m/s. [NASA/TM–2019-220019, Eq. 7](https://ntrs.nasa.gov/api/citations/20190001449/downloads/20190001449.pdf#page=12)

The canopy adds full drag at deployment using the NASA MSL DGB Mach-dependent
Cd table in `run.py`. Dynamic pressure is logged at the crossing.
The flight model sums the vehicle and canopy drag areas and assumes zero
effective lift under canopy. The `near_terminal_descent` event fires after airspeed
stays within 7% of local equilibrium speed and the magnitude of vertical acceleration
stays at or below 0.25 m/s² for one simulated second. The event reports
both speeds, altitude, flight-path angle, and vertical acceleration.

`MARS_SETTINGS['retro_prop']` configures the shield
jettison, backshell and chute separation, and powered descent. Engines ignite
at the 2,100 m backshell separation crossing after the heat shield and TPS
have been released. Shield release is triggered 20 simulated seconds after the
chute opens. The run uses 400.0 kg of propellant, 225 s Isp, and a 22.075 kN thrust cap. The lander first
steers toward the landing site while braking, then descends nearly vertically against
a speed target over flat terrain. Near the ground, it stops trying to cover
horizontal distance and prioritizes a soft touchdown. `retro_prop['landing_target']`
sets the coordinates and a 1 km acceptance radius. The terminal reports the
touchdown distance to the target, and the CSV records the distance in flight.
Below 40 m the descent stage brakes toward a 20 m hover and uses thrust to cancel
horizontal drift. It starts lowering when its ground speed is at most 0.05 m/s
and its altitude is within 0.025 m of the hover height. The rover descends at
0.75 m/s for about 26.7 simulated seconds. The second-from-right LED on the bottom
row `(6, 7)` is amber until the rover is 7.5 m above the surface. The bottom-right LED
`(7, 7)` then flashes green for the last ten simulated seconds and turns solid green
at a soft rover touchdown.
At 1× playback this corresponds to ten seconds of simulation time and about ten
seconds on the hardware. The run ends at rover touchdown with the descent stage
still hovering. Flyaway and tether dynamics are outside the modeled sequence.
Telemetry and the CSV include stage altitude and speed, rover altitude and
vertical velocity, the lowering timer, thrust, and remaining propellant.

## Headless Earth recording

Configure `EARTH_SETTINGS` in `run.py` and run:

```sh
python -m edl_flight_computer.run
```

Keep the package stationary for two seconds of accelerometer/gyro calibration.
Recording starts immediately, including calibration and waiting, and continues
until release followed by five continuous seconds of settling. The flight timer
starts on confirmed release. Renewed movement resets the settling timer; being
stationary before release never ends the run. Ctrl+C closes the CSV without
reporting landing.

When the emulator is selected, its window opens automatically. Recording runs
in a worker thread so sliders, CSV replay, and the LED display stay responsive.
Closing the window stops recording and closes the CSV. After a confirmed landing,
the window stays open to show the final green LED until you close it. Mars also
opens the emulator controls whenever it uses simulated hardware.

Earth uses the same target rates on the Pi and desktop emulator. Configure them
in `EARTH_SETTINGS` in `run.py`:

| Setting | Target rate | Purpose |
| --- | --- | --- |
| `poll_hz` | 250 Hz | Check sensors and update detection/EKF |
| `csv_hz` | 120 Hz | Write CSV snapshots |
| `telemetry_hz` | 20 Hz | Send ground station telemetry snapshots |

The loop sleeps between monotonic deadlines. Faster hardware does not produce
unlimited duplicate CSV rows. Missed deadlines are skipped; no catch-up samples
are invented. Rates are targets, subject to Pi processing, storage, and Linux
scheduling. The final landing/stop row is written immediately outside the regular
CSV schedule when necessary.

Sensor groups retain their configured nominal rates (IMU 119 Hz, pressure 25 Hz,
magnetometer 20 Hz, humidity 12.5 Hz). Slower readings repeat between updates.
EKF updates use actual elapsed time between fresh IMU polls. Poll timestamps,
freshness/status flags, timing diagnostics, and the release timer are available
in live laptop snapshots. The Earth CSV and JSONL omit those diagnostics.

Each Earth run creates `logs/drop_<timestamp>/drop_<timestamp>.csv`. The desktop
emulator saves `final_emulator.png` in the same folder. CSV columns are ordered
as recording time (`time_s`), phase, calculated values, then raw sensor readings.
Calculated values are EKF displacement, vertical velocity, acceleration bias,
displacement/velocity uncertainty, acceleration magnitude, and corrected gyro
magnitude. Raw values include all accelerometer, gyro, magnetometer, pressure,
temperature, and humidity channels. CSV row intervals can be calculated from
consecutive `time_s` values. No simulated trajectory or heating is presented as an Earth
measurement. Writes are buffered and flushed
every 0.25 seconds and when the file closes. Sampling throughput depends on the Pi
and storage; row frequency does not increase the hardware sample rate.

`EARTH_SETTINGS['detection']` in `run.py` contains the initial tuning values: release below
70% of calibrated acceleration magnitude for 0.025 seconds; settling within
0.10 g of the calibrated magnitude, per-axis acceleration standard deviation
below 0.03 g over 0.25 seconds, and bias-corrected gyro magnitude below 0.10 rad/s.
Settling must hold for five seconds; failed reads or IMU gaps above 0.1 seconds
reset that evidence. The internal flight timer includes the confirmation interval;
phase changes in the CSV mark release and confirmed landing.

Validate these thresholds with the packaged Pi. Five seconds of sufficiently
smooth parachute descent can resemble rest to the IMU. Pressure is recorded but
does not control landing detection. The bottom-right green LED flashes on release
as a descent warning, then stays solid after confirmed landing and recording
ends. This Earth warning is not a measured ten-second touchdown prediction.
A `landing` event is sent to the ground station at confirmation.

### Earth EKF estimates

`EKF` in `earth/ekf.py` estimates vertical displacement from release,
upward vertical velocity (negative during descent), and vertical accelerometer
bias. Position and speed start at zero; no drop height is configured. A negative
displacement means the Pi has moved below its starting point, rather than its
height above the floor. Stationary calibration initializes board vertical direction,
gyro bias, and acceleration bias. Gyro-propagated orientation projects all
accelerometer axes onto vertical before removing gravity.

Fresh IMU polls drive prediction with their actual elapsed time. Fresh pressure
polls provide nonlinear barometric corrections relative to pre-release pressure.
The vented-drop pressure model uses 2 Pa nominal measurement noise based on
stationary portions of the recorded drops. During descent the estimate assumes
one-way downward motion, so displacement can decrease or hold. The curve can be
nonlinear as the payload accelerates and slows.
Set `EARTH_SETTINGS['ekf_use_pressure'] = False` for a sealed box: trapped pressure is not an
ambient altitude measurement. With pressure disabled, in-flight estimates drift
as IMU errors accumulate. Sensor gaps coast with increased uncertainty rather
than integrating stale accelerations.

`ekf_displacement_m`, `ekf_vertical_velocity_m_s`, `ekf_accel_bias_m_s2`, and the
displacement and velocity standard deviations are included in every CSV row and
live laptop snapshot. Estimates begin after calibration. Once the IMU detector
starts its settling timer, the EKF holds position and uses repeated zero-velocity
observations with a nominal 0.03 m/s standard deviation. The resulting velocity
estimate approaches zero. If motion resumes, inertial prediction resumes from the
held state. The detector confirms landing after five continuous seconds of quiet
IMU readings, and the log retains the EKF's estimate at that time. Displacement and
velocity accuracy require comparison with an independent reference.

## Real-time plots on a laptop

Install this package on the laptop, connect both devices to the same Wi-Fi, and
start the ground station on the laptop:

```sh
python -m edl_flight_computer.shared.ground_station
```

Allow Python's UDP traffic on the laptop's private-network firewall. In the Pi's
`run.py`, set `GROUND_STATION['host']` to the laptop's local Wi-Fi IPv4 address
and keep `port = 8765` (or match the receiver's port). See
[Ground station downlink](#ground-station-downlink). For requirement 10, use the
[Ground station landing email](#ground-station-landing-email) setup.

The laptop plots acceleration, gyro, magnetometer, pressure, both temperatures,
humidity, EKF displacement, and EKF vertical velocity. The plot title shows phase
and flight time, and the terminal prints downlinked events. Plot snapshots are
sent at 20 Hz. To copy the Pi's full-rate CSV after a drop, run this on the laptop
with SSH enabled on the Pi. Replace `PI_USER`, `PI_HOST`, and `DROP_RUN` with your
login, Pi hostname or IP address, and run folder name. Adjust the repo path if needed.

```sh
scp PI_USER@PI_HOST:~/Projects/astro-pi-edl/logs/DROP_RUN/DROP_RUN.csv .
```

The plots retain the most recent 16,000
snapshots (over 13 minutes at 20 Hz) and break the line where snapshots are missing. Packet loss or closing the laptop
does not stop Pi recording. All rendering happens on the laptop; the Pi creates
no mission plots or PNGs. Real-hardware Earth runs remain headless; emulator
fallback opens only the sensor-control window locally.
