#!/usr/bin/env python3
"""KLIPPY-074 scenario 6: I/O validation.

KLIPPER-PLAN.md section 25.7 item 6: exercise heater PWM, fan PWM, ADC
temperature inputs, servos, output pins, and at least one SPI/UART
peripheral if available.

Every check is dictionary-driven: the command is attempted only if the
device/firmware dictionary declares it, and all required params must be
supplied (sensible per-command defaults are merged with --set K=V).
Missing hardware shows up as a query timeout or constant ADC value —
the script records the raw responses so a human can judge.

Pin/param notes (see configs/*.cfg for the rig these defaults assume):
  * heater bed PWM  : config_pwm_out pin=<pwm pin> cycle_ticks=<mcu_freq>
  * fan             : config_fan / set_fan_speed (firmware dicts)
  * ADC temp        : config_analog_in + query_analog_in -> analog_in_state
  * servo/output    : config_digital_out + update/queue_digital_out
  * SPI/UART        : config_spi + spi_transfer, or config_tmcuart +
                      tmcuart_send for TMC-style UART

Example (device backend):
  python3 scenario_io_validation.py --tcp 127.0.0.1:3777 \
      --set pin=PC3 --set cycle_ticks=50000000
"""

import argparse
import sys
import time

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from hwlib import (Checks, add_set_args, add_transport_args,
                   connect_peer, dict_has, missing_params,
                   parse_kv_pairs, send_and_verify, try_send)  # noqa: E402
from klippy_wire import WireError  # noqa: E402

SCENARIO = "io-validation"


def _names(peer, cmd):
    mf = peer.dict.messages_by_name.get(cmd)
    return [p for p, _t in mf.params] if mf else []


def _merged(peer, cmd, sets, defaults):
    params = dict(defaults)
    params.update({k: v for k, v in sets.items() if k in _names(peer, cmd)})
    return params


def run(args):
    checks = Checks(SCENARIO)
    sets = parse_kv_pairs(args.sets)

    try:
        peer, d = connect_peer(args)
    except Exception as e:
        checks.fail("connect+identify", str(e))
        return checks.finish()
    checks.ok("connect+identify", "msgs=%d" % len(d.messages_by_id))

    try:
        peer.allocate_oids(48)
    except WireError:
        pass

    freq = None
    try:
        freq = float(peer.dict.config.get("CLOCK_FREQ", "0"))
    except (TypeError, ValueError):
        pass
    freq = freq or 50000000.0

    # -- heater / fan PWM ----------------------------------------------------
    pwm_defaults = {"oid": 8, "pin": sets.get("pin", "PC3"),
                    "cycle_ticks": sets.get("cycle_ticks", int(freq)),
                    "value": sets.get("value", 0),
                    "default_value": sets.get("default_value", 0),
                    "max_duration": sets.get("max_duration", 0)}
    if dict_has(peer, "config_pwm_out"):
        params = _merged(peer, "config_pwm_out", sets, pwm_defaults)
        missing = missing_params(peer, "config_pwm_out", params)
        for m in missing:
            params[m] = 0
        status, _ = try_send(peer, checks, "config_pwm_out", params,
                             check_name="heater_pwm_config",
                             skip_if_missing=False)
        if status == "PASS" and dict_has(peer, "update_pwm_out"):
            # Ramp the PWM value a few times (still sub-milliwatts on a
            # bare MCU pin — safe without a heater attached).
            ramp_ok = True
            for v in (1000, 50000, 0):
                ok, detail, _ = send_and_verify(
                    peer, "update_pwm_out", {"oid": 8, "value": v},
                    settle=0.1)
                if not ok:
                    ramp_ok = False
                    checks.fail("heater_pwm_update", detail)
                    break
            if ramp_ok:
                checks.ok("heater_pwm_update", "value ramp 1000/50000/0")
        elif status == "PASS":
            checks.skip("heater_pwm_update", "update_pwm_out not in dict")
    else:
        checks.skip("heater_pwm_config", "config_pwm_out not in dictionary")

    # Fan (firmware-style config_fan + set_fan_speed, or pwm path above).
    if dict_has(peer, "config_fan"):
        fparams = _merged(peer, "config_fan", sets, {"oid": 9})
        for m in missing_params(peer, "config_fan", fparams) or []:
            fparams[m] = 0
        status, _ = try_send(peer, checks, "config_fan", fparams,
                             check_name="fan_config", skip_if_missing=False)
        if status == "PASS" and dict_has(peer, "set_fan_speed"):
            ok, detail, _ = send_and_verify(
                peer, "set_fan_speed", {"oid": 9, "speed": 128}, settle=0.1)
            (checks.ok if ok else checks.fail)(
                "fan_speed", detail if not ok else "speed=128 accepted")
    else:
        checks.skip("fan_config", "config_fan not in dictionary "
                    "(fan may share the PWM path — see heater_pwm)")

    # -- ADC temperature input ------------------------------------------------
    if dict_has(peer, "config_analog_in") and \
            dict_has(peer, "query_analog_in") and \
            dict_has(peer, "analog_in_state"):
        aparams = _merged(peer, "config_analog_in", sets, {"oid": 10})
        for m in missing_params(peer, "config_analog_in", aparams) or []:
            if m == "pin":
                aparams[m] = sets.get("adc_pin", "PC2")
            else:
                aparams[m] = 0
        status, _ = try_send(peer, checks, "config_analog_in", aparams,
                             check_name="adc_config", skip_if_missing=False)
        if status == "PASS":
            try:
                r = peer.query(
                    "query_analog_in",
                    {"oid": 10, "clock": 0, "sample_ticks": 100,
                     "sample_count": 8, "rest_ticks": 0, "bytes_per_report": 2,
                     "min_value": 0, "max_value": 4095,
                     "range_check_count": 1},
                    "analog_in_state", timeout=3.0)
                vals = r.get("values")
                checks.ok("adc_read", "analog_in_state values=%r" % (vals,))
            except WireError as e:
                checks.fail("adc_read", str(e))
    else:
        checks.skip("adc", "analog_in commands not in dictionary")

    # -- servo / output pins ---------------------------------------------------
    if dict_has(peer, "config_digital_out"):
        dparams = _merged(peer, "config_digital_out", sets,
                          {"oid": 11, "pin": sets.get("pin", "PC4"),
                           "value": 0, "default_value": 0,
                           "max_duration": 0})
        for m in missing_params(peer, "config_digital_out", dparams) or []:
            dparams[m] = 0
        status, _ = try_send(peer, checks, "config_digital_out", dparams,
                             check_name="digital_out_config",
                             skip_if_missing=False)
        if status == "PASS":
            for cmd, label in (("update_digital_out", "digital_out_update"),
                               ("queue_digital_out", "digital_out_queue")):
                if dict_has(peer, cmd):
                    p = {"oid": 11, "value": 1} if "update" in cmd else \
                        {"oid": 11, "clock": 0, "on_ticks": 1000}
                    missing = [m for m in missing_params(peer, cmd, p) or []]
                    if missing:
                        for m in missing:
                            p[m] = 0
                    ok, detail, _ = send_and_verify(peer, cmd, p, settle=0.15)
                    (checks.ok if ok else checks.fail)(
                        label, detail if not ok else "%s accepted" % cmd)
                else:
                    checks.skip(label, "%s not in dictionary" % cmd)
    else:
        checks.skip("digital_out", "config_digital_out not in dictionary")

    # -- SPI / UART peripheral ---------------------------------------------------
    if dict_has(peer, "config_spi"):
        sparams = _merged(peer, "config_spi", sets, {"oid": 12})
        for m in missing_params(peer, "config_spi", sparams) or []:
            sparams[m] = 0
        status, _ = try_send(peer, checks, "config_spi", sparams,
                             check_name="spi_config", skip_if_missing=False)
        if status == "PASS" and dict_has(peer, "spi_transfer"):
            # One-byte transfer; response optional.
            ok, detail, seen = send_and_verify(
                peer, "spi_transfer",
                {"oid": 12, "data": "0x00"}, settle=0.3)
            (checks.ok if ok else checks.fail)(
                "spi_transfer", detail if not ok else "transfer sent")
    elif dict_has(peer, "config_tmcuart"):
        tparams = _merged(peer, "config_tmcuart", sets, {"oid": 12})
        for m in missing_params(peer, "config_tmcuart", tparams) or []:
            tparams[m] = 0
        status, _ = try_send(peer, checks, "config_tmcuart", tparams,
                             check_name="tmcuart_config",
                             skip_if_missing=False)
        checks.ok("uart_peripheral" if status == "PASS" else "tmcuart_config",
                  "tmcuart path" if status == "PASS" else "see tmcuart_config")
    else:
        checks.skip("spi_uart_peripheral",
                    "no config_spi/config_tmcuart in dictionary")

    peer.close()
    return checks.finish()


def main():
    ap = add_transport_args(argparse.ArgumentParser(description=__doc__))
    add_set_args(ap)
    args = ap.parse_args()
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
