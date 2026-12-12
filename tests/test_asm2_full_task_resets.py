"""Pure reset-bank/source provenance tests; no simulator or policy execution."""
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

from rm27_asm2.asset import ROOT
from rm27_asm2.contact_task import load_contact_spec
from rm27_asm2.flight import load_profile
from rm27_asm2.full_task_resets import (
    BASE, SCHEMA, SOURCE_IDS, TIMES, FixedStageSampler, _source_rows,
    build_reset_bank, verify_source_pins, write_reset_bank,
)


class ResetBankTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bank = build_reset_bank()
        cls.source = ROOT/BASE/'low-normal-speed-v1'
        cls.initial = json.loads((cls.source/'manifest.json').read_text())['initial_snapshot']
        with np.load(cls.source/'candidate/trajectory.npz', allow_pickle=False) as a:
            cls.arrays = {k:a[k] for k in a.files}
        cls.contacts = json.loads((cls.source/'candidate/contacts.json').read_text())
        cls.outcome = json.loads((cls.source/'candidate/outcome.json').read_text())
        cls.profile, cls.spec = load_profile(), load_contact_spec()

    def rows(self, *, arrays=None, contacts=None, initial=None, outcome=None):
        return _source_rows('nominal', self.initial if initial is None else initial,
            self.arrays if arrays is None else arrays, self.contacts if contacts is None else contacts,
            self.outcome if outcome is None else outcome, {'test_fixture': True},
            profile=self.profile, spec=self.spec)

    def test_exact63_actual_states_keep_full_physical_and_source_identity(self):
        bank = self.bank
        self.assertEqual(bank['counts'], dict(rows=63, source_trajectories=7,
            independent_source_families=1, heldout=0, normal_entry_rows=7, later_contact_free_rows=56))
        self.assertEqual(len({r['reset_id'] for r in bank['rows']}), 63)
        self.assertEqual(TIMES, (0., .1, .2, .3, .4, .5, .55, .575, .595))
        self.assertIn('unobserved0-to-.5s gap', bank['selection_rationale'])
        for source in SOURCE_IDS:
            rows = [r for r in bank['rows'] if r['source_id'] == source]
            self.assertEqual(tuple(r['source_time_s'] for r in rows), TIMES)
            self.assertTrue(all(r['split'] == 'development_only' for r in rows))
        for r in bank['rows']:
            s = r['snapshot']; self.assertEqual(s['tick'] % 50, 0)
            self.assertEqual(len(s['integration']), 46)
            np.testing.assert_array_equal(s['integration'][1:14], s['state13'])
            np.testing.assert_array_equal(s['integration'][14:18], s['actual_motors'])
            np.testing.assert_array_equal(s['integration'][24:28], s['held_targets'])
            self.assertEqual(s['remaining_horizon_s'], 3-r['source_time_s'])
            self.assertLessEqual(r['predecessor_apply_time_s'], r['recorded_time_s'])
            self.assertEqual(r['source_provenance']['fixed_a_continuation_label'], 'NOT_ASSIGNED')
            self.assertEqual(r['source_provenance']['teacher_actions'], 'NOT_SUPPLIED')
        nominal = [r for r in bank['rows'] if r['source_id'] == 'nominal']
        for r in nominal:
            i = r['source_tick']
            np.testing.assert_array_equal(r['snapshot']['integration'], self.arrays['integration_states'][i])
            if i:
                j = i//50-1
                np.testing.assert_array_equal(r['snapshot']['predecessor_ctbr'], self.arrays['ctbr_Tpqr'][j])
                self.assertEqual(r['predecessor_apply_time_s'], self.arrays['command_apply_time_s'][j])
        self.assertNotEqual(nominal[1]['snapshot']['integration'][18:24], [0.]*6)  # Preserve solver memory.
        verify_source_pins(bank)

    def test_missing_channels_and_inconsistent46D_are_rejected(self):
        for key in ('states','motor_thrust_N','motor_targets_N','integration_states','command_apply_time_s'):
            a = dict(self.arrays); a.pop(key)
            with self.subTest(key=key), self.assertRaises(ValueError): self.rows(arrays=a)
        a = dict(self.arrays); a['integration_states'] = a['integration_states'].copy()
        a['integration_states'][5000, 24] += .01
        with self.assertRaisesRegex(ValueError, 'channels disagree'): self.rows(arrays=a)

    def test_contact_or_manifold_at_selected_boundary_is_rejected(self):
        a = dict(self.arrays); a['metric_signed_contact'] = a['metric_signed_contact'].copy()
        a['metric_signed_contact'][4000] = True
        with self.assertRaisesRegex(ValueError, 'already signed'): self.rows(arrays=a)
        events = copy.deepcopy(self.contacts)
        events.insert(0, dict(tick=5000, records=[dict(distance_m=.001,normal_force_N=0.)]))
        with self.assertRaisesRegex(ValueError, 'contact manifold'): self.rows(contacts=events)
        events[0]['tick'] = 3500; events[0]['records'][0]['distance_m'] = -.001
        with self.assertRaisesRegex(ValueError, 'physical contact'): self.rows(contacts=events)

    def test_actuator_limits_and_clock_or_model_changes_are_rejected(self):
        a = dict(self.arrays); a['motor_thrust_N'] = a['motor_thrust_N'].copy()
        a['integration_states'] = a['integration_states'].copy()
        a['motor_thrust_N'][5750, 0] = 2*self.profile.max_rotor_thrust_N
        a['integration_states'][5750, 14] = a['motor_thrust_N'][5750, 0]
        with self.assertRaisesRegex(ValueError, 'actuator limits'): self.rows(arrays=a)
        a = dict(self.arrays); a['command_apply_time_s'] = a['command_apply_time_s'].copy()
        a['command_apply_time_s'][99] = .501
        with self.assertRaisesRegex(ValueError, 'clock'): self.rows(arrays=a)
        initial = copy.deepcopy(self.initial); initial['mask'] = 16382
        with self.assertRaisesRegex(ValueError, 'identity'): self.rows(initial=initial)

    def test_qualified_source_evidence_cannot_be_forged_or_relabelled(self):
        out = copy.deepcopy(self.outcome); out['contact']['qualified'] = False
        with self.assertRaisesRegex(ValueError, 'qualified-contact'): self.rows(outcome=out)
        out = copy.deepcopy(self.outcome); out['contact']['first_touch']['tick'] = 5950
        with self.assertRaisesRegex(ValueError, 'before native'): self.rows(outcome=out)

    def test_fixed_stage_probabilities_and_balanced_source_weights(self):
        s = FixedStageSampler(self.bank)
        for frame, expected in ((0,{.575:.5,.595:.5}),(32767,{.575:.5,.595:.5}),
            (32768,{.2:.175,.3:.175,.4:.175,.5:.175,.575:.15,.595:.15}),
            (65536,{0.:.5,.1:.15,.2:.1,.3:.075,.4:.075,.5:.025,.55:.025,.575:.025,.595:.025}),
            (98303,{0.:.5,.1:.15,.2:.1,.3:.075,.4:.075,.5:.025,.55:.025,.575:.025,.595:.025})):
            probability = s.probabilities(frame)
            self.assertAlmostEqual(float(probability.sum()), 1.)
            for t in TIMES:
                values = probability[[r['source_time_s']==t for r in self.bank['rows']]]
                np.testing.assert_allclose(values, np.full(7,expected.get(t,0.)/7),atol=0,rtol=0)
        for bad in (-1,98304,32768.0):
            with self.assertRaises(ValueError): s.probabilities(bad)

    def test_sampler_rng_restore_matches_future_ids_and_rejects_counter_rollback(self):
        a = FixedStageSampler(self.bank); a.sample(0); a.sample(32768)
        saved = a.state_dict()
        expected = [a.sample(32768+i)['reset_id'] for i in range(25)]
        b = FixedStageSampler(self.bank); b.load_state_dict(saved)
        self.assertEqual([b.sample(32768+i)['reset_id'] for i in range(25)], expected)
        with self.assertRaises(ValueError): b.sample(0)
        invalid = copy.deepcopy(saved); invalid['bank_identity']='other-bank'
        with self.assertRaises(ValueError): b.load_state_dict(invalid)
        row = a.sample(65536); row['snapshot']['state13'][0] = 123.
        self.assertFalse(any(r['snapshot']['state13'][0]==123. for r in a.bank['rows']))

    def test_source_hash_mismatch_rejected_and_manifest_write_once(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/'source'; path.write_text('recorded')
            bank = dict(schema=SCHEMA, source_pins={'source':hashlib.sha256(path.read_bytes()).hexdigest()})
            verify_source_pins(bank,d);path.write_text('changed')
            with self.assertRaisesRegex(ValueError,'content changed'):verify_source_pins(bank,d)
            output = Path(d)/'reset-bank.json'
            write_reset_bank(self.bank,output)
            self.assertEqual(json.loads(output.read_text())['counts']['rows'],63)
            with self.assertRaises(FileExistsError):write_reset_bank(self.bank,output)

    def test_build_is_offline_without_simulator_imports(self):
        code='''
import importlib.abc,sys
class Deny(importlib.abc.MetaPathFinder):
 def find_spec(self,fullname,path=None,target=None):
  if fullname.split('.')[0] in ('mujoco','omni','isaacsim','isaaclab','pxr'):
   raise AssertionError(fullname)
sys.meta_path.insert(0,Deny())
from rm27_asm2.full_task_resets import build_reset_bank
assert build_reset_bank()['counts']['rows']==63
'''
        p=subprocess.run([sys.executable,'-c',code],capture_output=True,text=True)
        self.assertEqual(p.returncode,0,p.stdout+p.stderr)


if __name__=='__main__':unittest.main()
