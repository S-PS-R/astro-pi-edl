"""Live plots of downlinked telemetry, drawn by the ground station.

This module only visualizes telemetry packets handed to it; receiving,
logging, and event display live in ground_station.py.
"""

from collections import deque
from .appearance import DARK_PLOT_STYLE, TRACE_COLORS

# Panels per mission: (title, telemetry keys)
PANELS = {
    'earth': (
        ('Acceleration (g)', ('accel_x', 'accel_y', 'accel_z')),
        ('Gyroscope (rad/s)', ('gyro_x', 'gyro_y', 'gyro_z')),
        ('Magnetic field (µT)', ('mag_x', 'mag_y', 'mag_z')),
        ('Pressure (hPa)', ('pressure',)),
        ('Temperature (°C)', ('temperature_pressure', 'temperature_humidity')),
        ('Humidity (%)', ('humidity',)),
        ('EKF displacement from release (m)', ('ekf_displacement_m',)),
        ('EKF vertical velocity (m/s)', ('ekf_vertical_velocity_m_s',)),
    ),
    'mars': (
        ('Stage and rover altitude (m)', ('altitude_m', 'rover_altitude_m')),
        ('Stage speed (m/s)', ('velocity_m_s', 'ground_speed_m_s')),
        ('Convective heat flux (kW/m²)', ('heating_kw_m2',)),
        ('Load factor (g)', ('g_load',)),
        ('Board pressure (hPa)', ('pressure',)),
        ('Board temperature (°C)', ('temperature_pressure', 'temperature_humidity')),
    ),
}
TIME_LABELS = {'earth': 'Recording time (s)', 'mars': 'Mission time (s)'}


def sensor_group(name):
    if name.startswith(('accel_', 'gyro_')):
        return 'imu'
    if name.startswith('mag_'):
        return 'mag'
    if name in ('pressure', 'temperature_pressure'):
        return 'pressure'
    if name in ('humidity', 'temperature_humidity'):
        return 'humidity'
    return None


class SnapshotBuffer:
    """Bounded plot history for one run, independent of the flight CSV."""

    def __init__(self, maxlen=16000):
        self.rows = deque(maxlen=maxlen)
        self.latest = None
        self.typical_dt = None

    def ingest(self, time_s, row):
        if self.latest is not None:
            dt = time_s - self.latest[0]
            if dt <= 0:
                return False
            # Break the line where snapshots went missing
            if self.typical_dt is not None and dt > 3.0 * self.typical_dt:
                self.rows.append((time_s - 1e-3, None))
            else:
                self.typical_dt = dt if self.typical_dt is None else 0.9 * self.typical_dt + 0.1 * dt
        self.latest = (time_s, row)
        self.rows.append(self.latest)
        return True


class TelemetryPlot:
    def __init__(self, figure):
        self.figure = figure
        self.run = None
        self.mission = None
        self.history = SnapshotBuffer()
        self.landing = None
        self.axes = []
        self.dirty = False

    def _build(self, mission):
        from matplotlib import rc_context

        # Mission-specific panels
        self.figure.clear()
        self.axes = []
        panels = PANELS.get(mission, ())
        columns = 2
        rows = (len(panels) + columns - 1) // columns
        with rc_context(DARK_PLOT_STYLE):
            for index, (title, channels) in enumerate(panels):
                axis = self.figure.add_subplot(rows, columns, index + 1)
                axis.set_title(title)
                axis.set_xlabel(TIME_LABELS.get(mission, 'Time (s)'))
                axis.grid(alpha=0.5)
                traces = [(name, axis.plot([], [], label=name, color=color)[0])
                          for name, color in zip(channels, TRACE_COLORS)]
                if len(channels) > 1:
                    axis.legend(loc='upper left', fontsize='small')
                self.axes.append((axis, traces))
        self.mission = mission

    def add(self, packet, *, before_reset=None):
        """Add one telemetry packet; a new run clears the history."""
        try:
            run, mission, time_s, data = packet['run'], packet['mission'], float(packet['time_s']), packet['data']
        except (KeyError, TypeError, ValueError):
            return
        if run != self.run:
            if before_reset is not None:
                before_reset()
            self.run = run
            self.history = SnapshotBuffer()
            self.landing = None
            if mission != self.mission:
                self._build(mission)
        self.dirty |= self.history.ingest(time_s, data)

    def confirm_landing(self, landing):
        if landing is not self.landing:
            self.landing = landing
            self.dirty = True

    def draw(self):
        latest_sample = self.history.latest
        mission = self.mission
        if not self.dirty or latest_sample is None or mission is None:
            return False
        self.dirty = False
        rows = list(self.history.rows)
        times = [time_s for time_s, _ in rows]
        nan = float('nan')
        for axis, traces in self.axes:
            for name, line in traces:
                group = sensor_group(name)
                status_key = f'{group}_status' if group is not None else None
                values = []
                for _, row in rows:
                    # Earth snapshots flag failed sensor groups
                    if row is None or (status_key is not None and row.get(status_key, 'ok') != 'ok'):
                        values.append(nan)
                        continue
                    value = row.get(name)
                    values.append(nan if value is None else value)
                line.set_data(times, values)
            axis.relim()
            axis.autoscale_view()

        # Title
        time_s, latest = latest_sample
        phase = 'landed' if self.landing is not None else latest.get('phase', '?')
        if mission == 'earth':
            flight = latest.get('flight_elapsed_s')
            if self.landing is not None:
                flight_field = 'flight_time_s' if self.landing['type'] == 'event' else 'flight_elapsed_s'
                flight = self.landing.get('data', {}).get(flight_field, flight)
            detail = 'waiting for release' if flight is None else f'flight {flight:.2f} s'
        else:
            if self.landing is not None:
                time_s = self.landing['time_s']
            detail = f'T+{time_s:.1f} s'
        self.figure.suptitle(f'{mission.upper()} — {self.run} — {phase} — {detail}',
                            color=DARK_PLOT_STYLE['text.color'])
        return True


def save_png(path, run, mission, rows, landing):
    """Render a snapshot in the background process with no GUI backend."""
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    figure = Figure(figsize=(12, 8), layout='constrained', facecolor=DARK_PLOT_STYLE['figure.facecolor'])
    FigureCanvasAgg(figure)
    plot = TelemetryPlot(figure)
    plot.run = run
    plot._build(mission)
    plot.history.rows.extend(rows)
    plot.history.latest = rows[-1]
    plot.confirm_landing(landing)
    plot.dirty = True
    plot.draw()
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=150)
