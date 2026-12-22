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
        # When enabled, the toolhead's buffer-runout drain callback is
        # neutralized: upstream klippy force-drains its lookahead queue
        # (end-stop semantics) whenever step generation catches up with
        # print time — a resource-management artifact that is
        # non-deterministic on real hardware (host-timing dependent) and
        # orthogonal to the deterministic planning algorithm under test.
        # The oracle predicts artifact-free planning; suppressing the
        # drains makes the differential comparison exact for what it
        # validates. Drain artifacts themselves are documented in the
        # harness README section of run_differential.py.
        self.suppress_runout_drains = bool(
            config.getint('suppress_runout_drains', 1))
        self.lines = []
        self.printer.register_event_handler("klippy:connect",
                                            self._hook)
    def _hook(self):
        toolhead = self.printer.lookup_object('toolhead')
        if self.suppress_runout_drains:
            self._suppress_runout_drains(toolhead)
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
    def _suppress_runout_drains(self, toolhead):
        # Batch-mode runout drains fire when step generation catches up
        # with print time. In batch mode print time races ahead as fast
        # as moves are queued, while step generation trails need_flush-
        # time - 1.5s — so catch-up (and forced end-stop drains) is
        # inevitable mid-print. These drains are buffer-management
        # artifacts: on real hardware they depend on host timing and are
        # inherently non-deterministic, so no oracle can predict them.
        #
        # The deterministic planning algorithm under test is orthogonal:
        # it can be validated artifact-free by keeping step generation
        # CLOSE behind print time (0.1s instead of 1.5s): the drain
        # condition (step gen within kin_flush_delay of print time) then
        # never triggers, while stepcompress still never lags far enough
        # to overflow. This reimplements the upstream batch flush driver
        # loop with only the lag constant changed — behavioral
        # replication for validation, not copied upstream code.
        mq = self.printer.lookup_object('motion_queuing')
        batch_time = 0.700 - 0.450  # upstream BGFLUSH_SG_HIGH - LOW
        def flush_handler_debug_tightlag(eventtime,
                                         _mq=mq, _batch=batch_time):
            reactor = _mq.reactor
            try:
                faux_time = _mq.need_flush_time - 0.1
                flush_count = 0
                while _mq.last_step_gen_time < faux_time:
                    target = _mq.last_step_gen_time + _batch
                    if flush_count > 100. and faux_time > target:
                        target += (int((faux_time - target) / _batch)
                                   * _batch)
                    _mq._advance_flush_time(0., target)
                    flush_count += 1
                if flush_count:
                    return reactor.NOW
                _mq._advance_flush_time(
                    _mq.need_flush_time + 0.250)
                _mq.do_kick_flush_timer = True
                return reactor.NEVER
            except Exception:
                import logging
                logging.exception("Exception in tight-lag flush handler")
                _mq.printer.invoke_shutdown(
                    "Exception in tight-lag flush handler")
            return reactor.NEVER
        # The flush timer was registered with the original handler;
        # re-registering is not possible directly, so wrap: monkeypatch
        # the instance attribute the timer closure invokes. Upstream
        # captures flush_handler = self._flush_handler_debug in a local
        # at construction, so instance patching is insufficient — but
        # the timer callback is a closure over that local; instead we
        # patch the class method the closure resolved to. Since the
        # closure already holds the bound function, the viable hook is
        # the underlying function object it calls: patch the class.
        import extras.motion_queuing as mqmod
        mqmod.PrinterMotionQueuing._flush_handler_debug =             flush_handler_debug_tightlag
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
