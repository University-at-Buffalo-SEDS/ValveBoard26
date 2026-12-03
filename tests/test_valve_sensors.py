"""Valve Board sensor reporting: U6 no-load zero, VALVE_SIGNALS cadence, and
the reporting-only contract.

The pure module (Core/Inc/valve_sensors.h) is compiled on the host as is.
Host logic evidence only: no MCU timing, LTC2990 or flash hardware.
"""
import json
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include "valve_sensors.h"
/* ltc2990.h bench fit and shunt scaling. */
#define APV (1.0f / (0.02f * (10000.0f / 81500.0f)))
#define GAIN 0.58047616f
#define OFFSET (-1.4267476f)
static valve_zero_result_t feed(valve_current_zero_capture_t *c, valve_current_zero_t *z,
                                const float *diff, unsigned n, uint8_t idle, uint8_t pilot_off)
{
 valve_zero_result_t r = VALVE_ZERO_PENDING;
 for (unsigned i = 0; i < n && r == VALVE_ZERO_PENDING; ++i)
  r = valve_current_zero_capture_step(c, diff[i], 14.8f, idle, pilot_off, z);
 return r;
}
int main(void){
 valve_current_zero_capture_t c; valve_current_zero_t z = {0};
 /* Idle capture: the mean of the next four conversions, VBATT averaged too. */
 const float good[] = {0.0120f, 0.0122f, 0.0121f, 0.0123f};
 valve_current_zero_capture_begin(&c);
 assert(valve_current_zero_capture_step(&c, good[0], 14.8f, 1, 1, &z) == VALVE_ZERO_PENDING && !z.valid);
 assert(feed(&c, &z, good + 1, 3, 1, 1) == VALVE_ZERO_CAPTURED && !c.active);
 assert(z.valid && fabsf(z.zero_v - 0.01215f) < 1e-6f && fabsf(z.vbatt_v - 14.8f) < 1e-5f);
 /* An inactive capture never changes the zero. */
 valve_current_zero_t before = z;
 assert(valve_current_zero_capture_step(&c, 0.03f, 14.8f, 1, 1, &z) == VALVE_ZERO_PENDING);
 assert(z.zero_v == before.zero_v);
 /* Refusals end the capture and keep the old zero. */
 valve_current_zero_capture_begin(&c);
 assert(valve_current_zero_capture_step(&c, 0.01f, 14.8f, 0, 1, &z) == VALVE_ZERO_REFUSED_NOT_IDLE && !c.active);
 valve_current_zero_capture_begin(&c);
 assert(feed(&c, &z, good, 2, 1, 1) == VALVE_ZERO_PENDING);
 assert(valve_current_zero_capture_step(&c, 0.012f, 14.8f, 1, 0, &z) == VALVE_ZERO_REFUSED_PILOT_ON);
 const float unstable[] = {0.0120f, 0.0120f, 0.0135f};
 valve_current_zero_capture_begin(&c);
 assert(feed(&c, &z, unstable, 3, 1, 1) == VALVE_ZERO_REFUSED_UNSTABLE);
 const float big[] = {0.060f, 0.060f, 0.060f, 0.060f};
 valve_current_zero_capture_begin(&c);
 assert(feed(&c, &z, big, 4, 1, 1) == VALVE_ZERO_REFUSED_OUT_OF_RANGE);
 const float missing[] = {NAN, NAN, NAN, NAN};
 valve_current_zero_capture_begin(&c);
 assert(feed(&c, &z, missing, 3, 1, 1) == VALVE_ZERO_PENDING);
 assert(valve_current_zero_capture_step(&c, NAN, 14.8f, 1, 1, &z) == VALVE_ZERO_REFUSED_NO_READING);
 /* A failed conversion between good ones only delays the capture. */
 const float gap[] = {0.0120f, NAN, 0.0120f, 0.0121f, 0.0122f};
 valve_current_zero_capture_begin(&c);
 assert(feed(&c, &z, gap, 5, 1, 1) == VALVE_ZERO_CAPTURED);
 /* No VBATT reading: the zero is kept, its VBATT is NaN. */
 valve_current_zero_capture_begin(&c);
 for (int i = 0; i < 3; ++i) assert(valve_current_zero_capture_step(&c, -0.002f, NAN, 1, 1, &z) == VALVE_ZERO_PENDING);
 assert(valve_current_zero_capture_step(&c, -0.002f, NAN, 1, 1, &z) == VALVE_ZERO_CAPTURED && isnan(z.vbatt_v));
 assert(z.valid && fabsf(z.zero_v + 0.002f) < 1e-7f);
 printf("capture ok\n");

 /* Record round trip, then corrupt records are refused. */
 uint8_t rec[VALVE_CURRENT_ZERO_RECORD_BYTES];
 valve_current_zero_t a = {.zero_v = 0.0153f, .vbatt_v = 15.2f, .valid = 1}, b = {0};
 valve_current_zero_encode(&a, rec);
 assert(rec[0] == 'V' && rec[1] == 'C' && rec[2] == 'Z' && rec[3] == '1');
 assert(valve_current_zero_decode(&b, rec, sizeof rec) == 0 && b.valid && b.zero_v == a.zero_v && b.vbatt_v == a.vbatt_v);
 b.valid = 0;
 assert(valve_current_zero_decode(&b, rec, sizeof rec - 1U) == -1 && !b.valid);
 rec[0] ^= 1U; assert(valve_current_zero_decode(&b, rec, sizeof rec) == -1 && !b.valid); rec[0] ^= 1U;
 a.zero_v = 0.2f; valve_current_zero_encode(&a, rec); assert(valve_current_zero_decode(&b, rec, sizeof rec) == -1);
 a.zero_v = NAN; valve_current_zero_encode(&a, rec); assert(valve_current_zero_decode(&b, rec, sizeof rec) == -1);
 a.zero_v = 0.01f; a.vbatt_v = -3.0f; valve_current_zero_encode(&a, rec); assert(valve_current_zero_decode(&b, rec, sizeof rec) == -1);
 a.vbatt_v = NAN; valve_current_zero_encode(&a, rec); assert(valve_current_zero_decode(&b, rec, sizeof rec) == 0 && isnan(b.vbatt_v));

 /* Without a zero the existing fit is bit-identical: raw A x gain + offset. */
 const float diff = 0.0042f;
 assert(valve_current_amps(diff, NULL, APV, GAIN, OFFSET) == (diff * APV) * GAIN + OFFSET);
 valve_current_zero_t none = {0};
 assert(valve_current_amps(diff, &none, APV, GAIN, OFFSET) == (diff * APV) * GAIN + OFFSET);
 /* With a zero: the idle differential reads 0 A, the fit offset is gone. */
 valve_current_zero_t zero = {.zero_v = 0.0153f, .vbatt_v = 15.0f, .valid = 1};
 assert(valve_current_amps(0.0153f, &zero, APV, GAIN, OFFSET) == 0.0f);
 /* 1 A through the 20 mOhm shunt: 20 mV x 10/81.5 at the pins. */
 const float one_amp_v = 0.02f * (10000.0f / 81500.0f);
 assert(fabsf(valve_current_amps(0.0153f + one_amp_v, &zero, APV, 1.0f, OFFSET) - 1.0f) < 1e-4f);
 assert(isnan(valve_current_amps(NAN, &zero, APV, GAIN, OFFSET)));
 /* The ~15 mV shunt-referred divider error is 0.75 A before the zero. */
 assert(fabsf(0.015f * (10000.0f / 81500.0f) * APV - 0.75f) < 1e-4f);
 printf("current ok\n");

 /* VALVE_SIGNALS: first sample, any change, and once a second. */
 valve_signals_t s = {0};
 assert(valve_signals_due(&s, 0x00U, 5U));
 valve_signals_mark_sent(&s, 0x01U, 5U);
 assert(!valve_signals_due(&s, 0x01U, 20U) && !valve_signals_due(&s, 0x01U, 1004U));
 assert(valve_signals_due(&s, 0x11U, 25U));
 assert(valve_signals_due(&s, 0x01U, 1005U));
 /* A refused publication is not marked: the change is offered again. */
 assert(valve_signals_due(&s, 0x11U, 26U));
 valve_signals_mark_sent(&s, 0x01U, UINT32_MAX - 10U);
 assert(!valve_signals_due(&s, 0x01U, 500U) && valve_signals_due(&s, 0x01U, 990U));
 float v[VALVE_SIGNALS_COUNT];
 valve_signals_values(0x15U, v);
 assert(v[0] == 1.0f && v[1] == 0.0f && v[2] == 1.0f && v[3] == 0.0f && v[4] == 1.0f);
 assert(valve_centi(12.346f) == 1235 && valve_centi(-0.004f) == 0 && valve_centi(-1.006f) == -101);
 assert(valve_centi(NAN) == 0 && valve_centi(1e30f) == 2000000000L);
 printf("signals ok\n");
 return 0;
}
'''


def source(path):
    return (ROOT / path).read_text(encoding='utf-8')


class ValveSensorLogic(unittest.TestCase):
    def test_pure_module(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            (p / 'test.c').write_text(HARNESS)
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            '-fno-sanitize-recover=all', '-I', str(ROOT / 'Core/Inc'), str(p / 'test.c'),
                            '-lm', '-o', str(p / 'test')], check=True)
            out = subprocess.run([str(p / 'test')], check=True, capture_output=True, text=True).stdout
            self.assertIn('signals ok', out)


class ReportingOnlyContract(unittest.TestCase):
    def test_glue_reads_outputs_and_never_drives_them(self):
        glue = source('Core/Src/valve_sensors.c')
        for forbidden in ('solenoidOn', 'solenoidOff', 'servo', 'HAL_GPIO_WritePin', 'thread_comm_request',
                          'thread_comm_admit', 'ODR =', 'ODR|=', 'ODR &=', 'BSRR', 'telemetry_broadcast_abort',
                          'ACTUATOR_COMMAND', 'VALVE_COMMAND'):
            self.assertNotIn(forbidden, glue, forbidden)
        self.assertIn('Solenoid_GPIO_Port->ODR & Solenoid_Pin', glue)
        # The zero is applied only after it is stored and read back.
        self.assertLess(glue.index('persistent_store_set(VALVE_CURRENT_ZERO_KEY'), glue.index('g_zero = check;'))

    def test_zero_command_is_a_flag_after_the_stale_check(self):
        handler = source('Core/Src/telemetry.c')
        body = handler[handler.index('SedsResult Valve_Command_handler'):handler.index('SedsResult Abort_handler')]
        stale = body.index('board_recovery_command_is_stale(pkt)')
        zero = body.index('CMD_CURRENT_ZERO')
        self.assertLess(stale, zero)
        self.assertLess(zero, body.index('thread_comm_admit_network('))
        block = body[zero:body.index('return SEDS_OK;', zero)]
        self.assertIn('thread_comm_note_current_zero_request();', block)
        self.assertNotIn('thread_comm_admit', block)
        self.assertNotIn('abort', block)
        self.assertIn('thread_comm_take_current_zero_request()', source('Core/Src/valve_sensors.c'))
        self.assertIn('CMD_CURRENT_ZERO = 17', source('Core/Inc/board_commands.h'))

    def test_schema_types(self):
        schema = json.loads(source('config/sedsnet.json'))
        types = {t['name']: t for t in schema['types']}
        header = source('Core/Inc/valve_sensors.h')
        for name, count_macro in (('VALVE_POWER_RAILS', 'VALVE_POWER_RAILS_COUNT'),
                                  ('VALVE_SIGNALS', 'VALVE_SIGNALS_COUNT')):
            t = types[name]
            count = int(re.search(rf'{count_macro} = (\d+)', header).group(1))
            self.assertEqual(t['element'], {'kind': 'Static', 'data_type': 'Float32', 'count': count})
            self.assertEqual(t['endpoints'], ['ActuatorGroundStation'])
            self.assertEqual(t['reliable'], 'Unordered')
            self.assertNotIn('id', t)
            self.assertIn(f'SEDS_DT_{name} ', source('Core/Inc/sedsnet_config.h'))

    def test_umbilical_inputs_are_plain_inputs(self):
        ioc = source('Valve_Board26.ioc')
        main = source('Core/Src/main.c')
        for pin, label in (('PB12', 'DUMP_SIGNAL'), ('PC6', 'NO_SIGNAL'), ('PC7', 'PILOT_SIGNAL')):
            self.assertIn(f'{pin}.GPIO_Label={label}\n', ioc)
            self.assertIn(f'{pin}.Signal=GPIO_Input\n', ioc)
            self.assertRegex(ioc, rf'Mcu\.Pin\d+={pin}\n')
        self.assertIn('Mcu.PinsNb=29', ioc)
        self.assertEqual(len(re.findall(r'^Mcu\.Pin\d+=', ioc, re.M)), 29)
        for block in ('GPIO_InitStruct.Pin = DUMP_SIGNAL_Pin;', 'GPIO_InitStruct.Pin = NO_SIGNAL_Pin|PILOT_SIGNAL_Pin;'):
            tail = main[main.index(block):]
            tail = tail[:tail.index('HAL_GPIO_Init(')]
            self.assertIn('GPIO_MODE_INPUT', tail)
            self.assertIn('GPIO_NOPULL', tail)
        # The Hall channel (ADC2 IN6, PC0) stays unsampled: it is saturated as built.
        self.assertNotIn('hadc2', source('Core/Src/valve_sensors.c'))
        self.assertNotRegex(main, r'HAL_ADC_Start\w*\(&hadc2')


if __name__ == '__main__':
    unittest.main()
