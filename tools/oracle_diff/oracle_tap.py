# Differential-validation tap module for upstream klippy batch runs.
#
# This file is validation TOOLING: it is copied into the upstream
# klippy/extras/ directory at harness runtime (never into the shipped
# tree) and observes the real, unmodified upstream planner behavior
# black-box. It contains no copied upstream code.
#
# Config: [oracle_tap] output: /path/to/tap.csv

class OracleTap:
    def __init__(self, config):
        self.output = config.get('output')
        self.printer = config.get_printer()
        self.lines = []
        self.printer.register_event_handler("klippy:connect",
                                            self._hook)
    def _hook(self):
        toolhead = self.printer.lookup_object('toolhead')
        self._patch_trapq(toolhead, 'xyz')
        # Patch every extruder-like extra axis: they share the
        # process_move/trapq_append structure of kinematics/extruder.
        for obj_name in ('extruder', 'extruder1', 'extruder2'):
            try:
                ext = self.printer.lookup_object(obj_name, None)
            except Exception:
                ext = None
            if ext is not None and hasattr(ext, 'trapq_append'):
                self._patch_trapq(ext, 'ext')
    def _patch_trapq(self, obj, tag):
        orig = obj.trapq_append
        lines = self.lines
        def wrapped(trapq, print_time, accel_t, cruise_t, decel_t,
                    x0, y0, z0, xr, yr, zr, start_v, cruise_v, accel):
            if tag == 'xyz':
                lines.append("xyz,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,"
                             "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g" % (
                                 print_time, accel_t, cruise_t, decel_t,
                                 x0, y0, z0, xr, yr, zr,
                                 start_v, cruise_v, accel))
            else:
                # extruder: x0 is the e position, xr is always 1.0,
                # yr is the can_pressure_advance flag; velocities and
                # accel are pre-scaled by axis_r upstream.
                lines.append("ext,%.9g,%.9g,%.9g,%.9g,%.9g,%d,"
                             "%.9g,%.9g,%.9g" % (
                                 print_time, accel_t, cruise_t, decel_t,
                                 x0, 1 if yr else 0,
                                 start_v, cruise_v, accel))
            return orig(trapq, print_time, accel_t, cruise_t, decel_t,
                        x0, y0, z0, xr, yr, zr, start_v, cruise_v, accel)
        obj.trapq_append = wrapped
    def finalize(self):
        with open(self.output, 'w') as f:
            f.write('\n'.join(self.lines) + '\n')

def load_config(config):
    tap = OracleTap(config)
    # Write the file at exit: hook printer 'klippy:disconnect' — hmm,
    # batch mode exits via reactor end; simplest robust approach: also
    # write whenever lines are flushed at finalize invoked from atexit.
    import atexit
    atexit.register(tap.finalize)
    return tap
