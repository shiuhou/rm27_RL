"""Fixed-reward tests from CPU fixtures and existing physical archives only."""
import copy
import json
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

from rm27_asm2.asset import ROOT
from rm27_asm2.contact_task import load_contact_spec
from rm27_asm2.full_task_reward import FullTaskReward, WEIGHTS, consume_transition, score_saved_records, continuous_recovery_error, reward_metrics


RECOVERY = json.loads((ROOT/'configs/rm27_asm2_normal_entry.json').read_text())['recovery']
BASE = ROOT/'.agents/runs/n1-r9-normal-entry/derived-entry'


def native(qualified=True, tick=1, loaded_tick=None):
    return dict(qualified=qualified, reason='QUALIFIED' if qualified else 'FORBIDDEN_AIRFRAME_FIRST_TOUCH',
        first_touch=dict(tick=tick), first_loaded=dict(tick=tick if loaded_tick is None else loaded_tick) if qualified else None)


def window(request, *, n=50, first=None, body=False, terminal=False, complete=False,
           recovered=False, hard=None, signed=False, loaded=False, start=None, metrics=None, truncated=False):
    start = request*50 if start is None else start
    m = dict(tilt_deg=np.zeros(n+1), body_rate_norm_rad_s=np.zeros(n+1),
             speed_norm_m_s=np.zeros(n+1), inside_airspace=np.ones(n+1, bool)) if metrics is None else metrics
    sign, load, bd = np.zeros(n, bool), np.zeros(n, bool), np.zeros(n, bool)
    if signed: sign[:] = True
    if loaded: load[:] = True
    if body: bd[:] = True; load[:] = True
    if first is not None and first.get('first_touch') is not None:
        tick = first['first_touch']['tick']
        if start < tick <= start+n:
            sign[tick-start-1] = True
            if first['qualified']: load[tick-start-1] = True
    return dict(request_index=request, start_tick=start, end_tick=start+n, raw_action=np.zeros(4),
        metrics=m, signed_contact=sign, loaded_contact=load, body_loaded_contact=bd, native_result=first,
        terminated=terminal, truncated=truncated, complete_horizon=complete,
        recovery_pass=recovered, hard_failure=hard)


def archived_result(folder, episode_id):
    with np.load(folder/'trajectory.npz', allow_pickle=False) as d:
        arrays = dict(d)
    contacts = json.loads((folder/'contacts.json').read_text())
    outcome_path = folder/'outcome.json'
    raw_actions = None
    if not outcome_path.exists():
        outcome_path = folder.parent/'outcome.json'
        with np.load(folder/'actor-commands.npz', allow_pickle=False) as d:
            raw_actions = d['raw_action']
    outcome = json.loads(outcome_path.read_text())
    return score_saved_records(arrays, contacts, outcome, spec=load_contact_spec(),
        recovery_limits=RECOVERY, episode_id=episode_id, raw_actions=raw_actions)


def archive_diagnostics():
    results = {}
    results['qualified-but-body-loaded'] = archived_result(BASE/'recovery-pd-witness/episode', 'old-body-negative')
    results['low-normal-nominal'] = archived_result(BASE/'low-normal-speed-v1/candidate', 'low-normal-nominal')
    for case in json.loads((BASE/'entry-neighbors-v1/manifest.json').read_text())['cases']:
        case_id = case['id']
        results[case_id] = archived_result(BASE/'entry-neighbors-v1'/case_id/'native', case_id)
    results['untrained-native-body-and-exit'] = archived_result(
        ROOT/'.agents/runs/n1-r9-normal-entry/native-actor-episode-v1/episode', 'untrained-native')
    hover = FullTaskReward(RECOVERY, episode_id='synthetic-no-contact-hover')
    hover_rewards = []
    for i in range(600):
        hover_rewards.append(hover.step(**window(i, terminal=i==599, complete=i==599))['reward'])
    results['synthetic-no-contact-hover'] = dict(total_reward=float(sum(hover_rewards)),
        discounted_return=float(np.sum(np.power(.995,np.arange(600))*hover_rewards)),
        components=hover.totals, evidence_kind='SYNTHETIC_REWARD_NEGATIVE_NOT_PHYSICS')
    abort = FullTaskReward(RECOVERY, episode_id='synthetic-immediate-abort')
    results['synthetic-immediate-abort'] = abort.step(**window(0, terminal=True, hard='FLIGHT_VOLUME_EXIT'))
    return results


class FullTaskRewardTests(unittest.TestCase):
    def ledger(self, episode_id='fixture'):
        return FullTaskReward(RECOVERY, episode_id=episode_id)

    def test_native_event_and_terminal_bonus_are_once_not_per_collection_chunk(self):
        ledger = self.ledger()
        first = ledger.step(**window(0, first=native()))
        self.assertEqual(first['components']['qualified_once'], 4.)
        for i in range(1, 64): ledger.step(**window(i, first=native()))
        saved = json.loads(json.dumps(ledger.state_dict()))
        resumed = self.ledger(); resumed.load_state_dict(saved)
        r = resumed.step(**window(64, first=native(), terminal=True, complete=True, recovered=True))
        self.assertEqual(r['components']['qualified_once'], 0.)
        self.assertEqual(r['components']['full_task_terminal'], 12.)
        self.assertTrue(r['full_task_terminal'])
        with self.assertRaises(ValueError): resumed.step(**window(65, first=native()))
        with self.assertRaises(ValueError): ledger.step(**window(63, first=native()))

    def test_body_load_latches_and_blocks_later_stabilization_and_success(self):
        ledger = self.ledger()
        ledger.step(**window(0, first=native(), body=True))
        result = ledger.step(**window(1, first=native(), terminal=True, complete=True, recovered=True))
        self.assertTrue(result['body_loaded_ever'])
        self.assertEqual(result['components']['stable_free'], 0.)
        self.assertEqual(result['components']['full_task_terminal'], 0.)
        self.assertEqual(result['components']['failed_terminal'], -4.)
        self.assertEqual(ledger.totals['body_load_once'], -4.)
        self.assertEqual(ledger.totals['body_load_occupancy'], -.1)

    def test_delayed_native_load_can_resolve_across_a_control_boundary(self):
        ledger = self.ledger()
        a = window(0); a['signed_contact'][-1] = True
        ledger.step(**a)
        b = window(1, first=native(tick=50, loaded_tick=51))
        b['loaded_contact'][0] = True
        result = ledger.step(**b)
        self.assertEqual(result['components']['qualified_once'], 4.)
        self.assertEqual(ledger.qualified_tick, 51)

    def test_no_contact_hover_and_designated_dwelling_cannot_get_full_bonus(self):
        hover, dwell = self.ledger('hover'), self.ledger('dwell')
        for i in range(600):
            hover.step(**window(i, terminal=i==599, complete=i==599))
            dwell.step(**window(i, first=native(), signed=True, loaded=True,
                                terminal=i==599, complete=i==599))
        self.assertAlmostEqual(sum(hover.totals.values()), -4.6)
        self.assertEqual(hover.totals['stable_free'], 0.)
        self.assertEqual(dwell.totals['stable_free'], 0.)
        self.assertEqual(dwell.totals['full_task_terminal'], 0.)
        self.assertEqual(dwell.totals['failed_terminal'], -4.)

    def test_hard_failure_does_not_win_by_shortening_failed_episode(self):
        early = self.ledger('abort').step(**window(0, terminal=True, hard='FLIGHT_VOLUME_EXIT'))
        timeout = self.ledger('timeout')
        for i in range(600): timeout.step(**window(i, terminal=i==599, complete=i==599))
        self.assertLess(early['reward'], sum(timeout.totals.values()))
        self.assertEqual(early['components']['hard_failure_terminal'], -8.)
        allocation = self.ledger('allocator').step(**window(0, n=0, terminal=True, hard='ALLOCATION_SATURATION'))
        self.assertEqual(allocation['reward'], -12.)
        self.assertEqual(allocation['components']['living'], 0.)

    def test_partial_control_and_external_truncation_use_duration_without_task_bonus(self):
        r = self.ledger().step(**window(0, n=25, truncated=True))
        self.assertAlmostEqual(r['reward'], -.0005)
        self.assertEqual(r['components']['failed_terminal'], 0.)
        self.assertEqual(r['components']['full_task_terminal'], 0.)
        self.assertTrue(r['ledger_closed'])

    def test_missing_evidence_future_labels_and_cross_episode_restore_rejected(self):
        ledger = self.ledger()
        a = window(0); a['loaded_contact'] = np.zeros(49, bool)
        with self.assertRaises(ValueError): ledger.step(**a)
        before = ledger.state_dict()
        a = window(0, first=native(loaded_tick=100))
        with self.assertRaises(ValueError): ledger.step(**a)
        self.assertEqual(ledger.state_dict(), before)
        a = window(0); a['native_result'] = native(tick=99)
        with self.assertRaises(ValueError): ledger.step(**a)
        self.assertEqual(ledger.state_dict(), before)
        with self.assertRaises(ValueError): self.ledger('other').load_state_dict(before)

    def test_wrapper_refuses_retrospective_reward_from_later_scorer_state(self):
        episode = SimpleNamespace(missing_contact_evidence_ticks=[], transitions=[{}, {}])
        with self.assertRaisesRegex(ValueError, 'current transition'):
            consume_transition(episode, 0, self.ledger())
        episode.missing_contact_evidence_ticks = [1]
        with self.assertRaisesRegex(ValueError, 'missing native'):
            consume_transition(episode, 1, self.ledger())

    def test_actual_saved_positive_and_negative_reward_ordering(self):
        d = archive_diagnostics()
        positives = ['low-normal-nominal', 'distance_minus', 'distance_plus', 'height_minus',
                     'height_plus', 'speed_minus', 'speed_plus']
        negatives = ['qualified-but-body-loaded', 'untrained-native-body-and-exit', 'synthetic-no-contact-hover']
        self.assertTrue(all(d[k]['full_task_terminal'] for k in positives))
        self.assertFalse(d['qualified-but-body-loaded']['full_task_terminal'])
        self.assertTrue(d['qualified-but-body-loaded']['body_loaded_ever'])
        self.assertLess(max(d[k]['total_reward'] for k in negatives), min(d[k]['total_reward'] for k in positives))
        self.assertLess(max(d[k]['discounted_return'] for k in negatives), min(d[k]['discounted_return'] for k in positives))
        self.assertEqual(d['qualified-but-body-loaded']['components']['qualified_once'], 4.)
        self.assertEqual(d['qualified-but-body-loaded']['components']['body_load_once'], -4.)


class ContinuousRecoveryRewardTests(unittest.TestCase):
    """Causal reward tests; synthetic samples are not aircraft capability."""
    def data(self, i=0, *, tilt=0., rate=0., vz=0., vxy=0., **kwargs):
        data = window(i, **kwargs)
        n = data['end_tick'] - data['start_tick'] + 1
        data['metrics'] = dict(tilt_deg=np.full(n, tilt),
            body_rate_norm_rad_s=np.full(n, rate), speed_norm_m_s=np.full(n, np.hypot(vz, vxy)),
            world_vertical_velocity_m_s=np.full(n, vz), world_horizontal_speed_m_s=np.full(n, vxy),
            inside_airspace=np.ones(n, bool))
        return data

    def ledger(self, profile='reflex_continuous_v1'):
        return FullTaskReward(RECOVERY, episode_id='candidate-test', recovery_profile=profile)

    def test_units_sign_velocity_evenness_and_continuous_deadzone_removal(self):
        self.assertEqual(float(continuous_recovery_error(0., 0., 0., 0.)), 0.)
        self.assertAlmostEqual(float(continuous_recovery_error(180., 0., 0., 0.)),
                               3*np.pi/(1+3*np.pi))
        self.assertAlmostEqual(float(continuous_recovery_error(0., 10., 0., 0.)), .5)
        self.assertAlmostEqual(float(continuous_recovery_error(0., 0., .5, 0.)), .75/1.75)
        self.assertAlmostEqual(float(continuous_recovery_error(0., 0., 0., .5)), .5/1.5)
        self.assertEqual(float(continuous_recovery_error(10., .2, -.4, .3)),
                         float(continuous_recovery_error(10., .2, .4, .3)))
        mild = self.data(tilt=10., rate=.2, vz=.1, vxy=.2, first=native())
        old = self.ledger('baseline').step(**mild)
        new = self.ledger().step(**mild)
        self.assertEqual(old['components']['stabilization_excess'], 0.)
        self.assertLess(new['components']['stabilization_excess'], 0.)
        self.assertGreater(new['components']['stabilization_excess'], -.01)
        for key in WEIGHTS:
            if key != 'stabilization_excess':
                self.assertEqual(old['components'][key], new['components'][key])

    def test_exact_interval_scaling_qualification_tick_and_no_future_label(self):
        ledger = self.ledger()
        q = native(tick=26)
        result = ledger.step(**self.data(tilt=30., first=q))
        expected = -.01 * (np.pi/2)/(1+np.pi/2) * 25/50
        self.assertAlmostEqual(result['components']['stabilization_excess'], expected)
        self.assertEqual(result['components']['qualified_once'], 4.)
        state = ledger.state_dict()
        other = self.ledger(); other.load_state_dict(state)
        part = other.step(**self.data(1, n=25, tilt=30., first=q, truncated=True))
        self.assertAlmostEqual(part['components']['stabilization_excess'], expected)
        self.assertEqual(part['components']['qualified_once'], 0.)
        self.assertEqual(part['components']['failed_terminal'], 0.)
        ledger = self.ledger(); before = ledger.state_dict()
        with self.assertRaises(ValueError):
            ledger.step(**self.data(first=native(tick=1, loaded_tick=51)))
        self.assertEqual(ledger.state_dict(), before)

    def test_native_gating_body_latch_and_profile_bound_restore(self):
        for first in (None, native(False)):
            r = self.ledger().step(**self.data(tilt=40., first=first))
            self.assertEqual(r['components']['stabilization_excess'], 0.)
        ledger = self.ledger()
        d = self.data(tilt=40., first=native())
        d['body_loaded_contact'][-1] = d['loaded_contact'][-1] = True
        r = ledger.step(**d)
        self.assertEqual(r['components']['stabilization_excess'], 0.)
        self.assertEqual(r['components']['body_load_once'], -4.)
        r = ledger.step(**self.data(1, tilt=40., first=native()))
        self.assertEqual(r['components']['stabilization_excess'], 0.)
        with self.assertRaises(ValueError):
            self.ledger('baseline').load_state_dict(ledger.state_dict())
        with self.assertRaises(ValueError): self.ledger('unknown')

    def test_missing_velocity_is_rejected_without_state_mutation(self):
        ledger = self.ledger(); before = ledger.state_dict()
        for key in ('world_vertical_velocity_m_s', 'world_horizontal_speed_m_s'):
            d = self.data(first=native()); del d['metrics'][key]
            with self.assertRaises(ValueError): ledger.step(**d)
        d = self.data(vz=.5); d['metrics']['speed_norm_m_s'][:] = 0.
        with self.assertRaises(ValueError): ledger.step(**d)
        self.assertEqual(ledger.state_dict(), before)

    def test_world_vertical_and_horizontal_mapping_not_board_normal(self):
        x = np.zeros((2,13)); x[:,3] = 1.; x[:,7:10] = [3.,4.,-2.]
        spec = load_contact_spec()
        m = reward_metrics(x, spec, 'reflex_continuous_v1')
        np.testing.assert_array_equal(m['world_vertical_velocity_m_s'], [-2.,-2.])
        np.testing.assert_array_equal(m['world_horizontal_speed_m_s'], [5.,5.])
        np.testing.assert_array_equal(m['tilt_deg'], [0.,0.])
        x[:,3] = np.cos(np.pi/4); x[:,5] = np.sin(np.pi/4)
        np.testing.assert_allclose(reward_metrics(x, spec, 'reflex_continuous_v1')['tilt_deg'], [90.,90.])

    def test_default_and_disabled_candidate_are_exact_baseline_including_restore(self):
        old = FullTaskReward(RECOVERY, episode_id='candidate-test')
        disabled = self.ledger('baseline')
        for i in range(3):
            args = self.data(i, tilt=40., first=native(), terminal=i==2, hard='FLIGHT_VOLUME_EXIT' if i==2 else None)
            self.assertEqual(old.step(**args), disabled.step(**args))
            self.assertEqual(old.state_dict(), disabled.state_dict())

    def test_synthetic_success_beats_dwell_exit_and_immediate_abort(self):
        scores = {}
        for name in ('clean', 'pad-dwell', 'timeout', 'body', 'exit', 'immediate-abort'):
            ledger = self.ledger(); rewards = []
            count = 1 if name == 'immediate-abort' else 600
            for i in range(count):
                end = i == count-1
                q = None if name in ('timeout','immediate-abort') else native()
                data = self.data(i, first=q, signed=name=='pad-dwell', loaded=name=='pad-dwell',
                    body=name=='body', terminal=end, complete=end and count==600,
                    recovered=end and name in ('clean','body'),
                    hard='FLIGHT_VOLUME_EXIT' if end and name in ('exit','immediate-abort') else None)
                rewards.append(ledger.step(**data)['reward'])
            scores[name] = (sum(rewards), np.power(.995,np.arange(count))@rewards)
        for dimension in (0,1):
            for name in scores:
                if name != 'clean': self.assertGreater(scores['clean'][dimension], scores[name][dimension])
            self.assertGreater(scores['timeout'][dimension], scores['immediate-abort'][dimension])
        # This bound only rules out escaping THIS recovery cost by loading the body.
        self.assertLess(abs(WEIGHTS['stabilization_excess'])/(1-.995), abs(WEIGHTS['body_load_once']))

    def test_saved_allocation_refusal_is_own_zero_physics_terminal_decision(self):
        folder = ROOT/'.agents/runs/n1-r9-normal-entry/full-task-pilot-v1/late-mean-pair-v1/cases/nominal/final'
        with np.load(folder/'trajectory.npz', allow_pickle=False) as f: arrays = dict(f)
        with np.load(folder/'actor-commands.npz', allow_pickle=False) as f: actions = f['raw_action']
        transitions = json.loads((folder/'transitions.json').read_text())
        outcome = json.loads((folder/'outcome.json').read_text())
        args = dict(arrays=arrays, contacts=json.loads((folder/'contacts.json').read_text()), outcome=outcome,
            spec=load_contact_spec(), recovery_limits=RECOVERY, episode_id='saved-refusal', raw_actions=actions,
            transitions=transitions, include_records=True)
        result = score_saved_records(**args, recovery_profile='reflex_continuous_v1')
        self.assertEqual(result['controls'], len(transitions))
        last = result['records'][-1]
        self.assertEqual(last['start_tick'], last['end_tick'])
        self.assertEqual(last['reward'], -12.)
        self.assertEqual(result['records'][-2]['components']['failed_terminal'], 0.)
        self.assertEqual(result['records'][-2]['components']['hard_failure_terminal'], 0.)
        broken = copy.deepcopy(transitions); broken[-1]['start_tick'] -= 1
        with self.assertRaises(ValueError): score_saved_records(**(args | dict(transitions=broken)))


class BalancedPotentialLedgerTests(unittest.TestCase):
    def ledger(self):
        return FullTaskReward(RECOVERY, episode_id='v2-ledger', approach_profile='balanced_potential_v2')

    def row(self, index, a, b, **kwargs):
        result = window(index, **kwargs)
        result['metrics']['approach_potential'] = np.linspace(a, b, result['end_tick']-result['start_tick']+1)
        return result

    def test_calibrated_weight_partial_terminal_truncation_and_baseline_terms(self):
        weight = self.ledger().weights['approach_potential']
        self.assertGreater(weight, 0.); self.assertLessEqual(weight, 1.)
        for n in (25, 50):
            args = self.row(0,.2,.3,n=n)
            old = FullTaskReward(RECOVERY,episode_id='v2-ledger').step(**args)
            new = self.ledger().step(**args)
            for key in WEIGHTS: self.assertEqual(old['components'][key],new['components'][key])
            self.assertAlmostEqual(new['components']['approach_potential'],weight*(.995*.3-.2))
        for n in (0,1,50):
            result=self.ledger().step(**self.row(0,.4,.9,n=n,terminal=True,hard='EXIT'))
            self.assertAlmostEqual(result['components']['approach_potential'],-weight*.4)
        truncated=self.ledger().step(**self.row(0,.4,.9,truncated=True))
        self.assertAlmostEqual(truncated['components']['approach_potential'],weight*(.995*.9-.4))
        self.assertEqual(truncated['components']['full_task_terminal'],0.)
        self.assertEqual(truncated['components']['failed_terminal'],0.)

    def test_causal_signed_gate_once_restore_and_parameter_identity(self):
        ledger=self.ledger(); weight=ledger.weights['approach_potential']
        args=self.row(0,.4,.8);args['signed_contact'][-1]=True
        self.assertAlmostEqual(ledger.step(**args)['components']['approach_potential'],-weight*.4)
        saved=json.loads(json.dumps(ledger.state_dict()))
        other=self.ledger();other.load_state_dict(saved)
        args=self.row(1,.8,.9,first=native(tick=50,loaded_tick=51))
        self.assertEqual(ledger.step(**args),other.step(**args))
        self.assertEqual(other.totals['qualified_once'],4.)
        self.assertEqual(other.step(**self.row(2,.9,1.,signed=True))['components']['approach_potential'],0.)
        broken=copy.deepcopy(saved);broken['approach_parameters_sha256']='0'*64
        with self.assertRaises(ValueError): self.ledger().load_state_dict(broken)
        before=self.ledger();state=before.state_dict()
        with self.assertRaises(ValueError): before.step(**self.row(0,.4,.8,first=native(tick=51)))
        self.assertEqual(before.state_dict(),state)

    def test_v2_geometry_uses_episode_parameters_without_hot_reload(self):
        from unittest.mock import patch
        ledger=self.ledger()
        bank=json.loads((ROOT/'.agents/runs/n1-r9-normal-entry/full-task-pilot-v1/reset-bank.json').read_text())
        states=np.asarray([bank['rows'][0]['snapshot']['state13']])
        spec=load_contact_spec()
        expected=reward_metrics(states,spec,approach_profile='balanced_potential_v2',
            approach_parameters=ledger.approach_parameters)
        with patch('rm27_asm2.full_task_approach_v2.get_parameters',side_effect=AssertionError('NO_HOT_RELOAD')):
            actual=reward_metrics(states,spec,approach_profile='balanced_potential_v2',
                approach_parameters=ledger.approach_parameters)
        for key in expected: np.testing.assert_array_equal(expected[key],actual[key])

    def test_counterexamples_same_start_keep_discounted_objective_ordering(self):
        scores={}
        for name in ('clean','delayed-clean','pad-dwell','retreat','illegal','body','exit','abort'):
            old=FullTaskReward(RECOVERY,episode_id='v2-ledger');new=self.ledger()
            aa=[];bb=[]
            count=1 if name=='abort' else 600
            contact_tick=10001 if name=='delayed-clean' else 1
            for i in range(count):
                end=i==count-1
                touch=None if name in ('retreat','abort') or (i+1)*50<contact_tick else native(name!='illegal',tick=contact_tick)
                a=.4 if i==0 else .9 if name not in ('retreat','pad-dwell') else .2
                b=.9 if name not in ('retreat','pad-dwell') else .2
                args=self.row(i,a,b,first=touch,signed=name=='pad-dwell',loaded=name=='pad-dwell',
                    body=name=='body',terminal=end,complete=end and count==600,
                    recovered=end and name in ('clean','delayed-clean','body'),
                    hard='EXIT' if end and name in ('exit','abort') else None)
                aa.append(old.step(**args)['reward']);bb.append(new.step(**args)['reward'])
            ga=float(np.power(.995,np.arange(count))@aa);gb=float(np.power(.995,np.arange(count))@bb)
            self.assertAlmostEqual(gb-ga,-.4*new.weights['approach_potential'],places=11)
            scores[name]=gb
        for name in scores:
            if name!='clean': self.assertGreater(scores['clean'],scores[name])
        self.assertGreater(scores['delayed-clean'],scores['abort'])


class ApproachPotentialTests(unittest.TestCase):
    def candidate(self, name='potential-fixture'):
        return FullTaskReward(RECOVERY, episode_id=name, approach_profile='joint_potential_v1')

    def row(self, index, a, b, **kwargs):
        row = window(index, **kwargs)
        row['metrics']['approach_potential'] = np.linspace(a, b, row['end_tick']-row['start_tick']+1)
        return row

    def test_progress_dwell_retreat_and_partial_control_scale(self):
        for n in (25, 50):
            self.assertAlmostEqual(self.candidate().step(**self.row(0,.2,.3,n=n))['components']['approach_potential'], .995*.3-.2)
        self.assertLess(self.candidate().step(**self.row(0,.2,.2))['components']['approach_potential'], 0.)
        self.assertLess(self.candidate().step(**self.row(0,.3,.2))['components']['approach_potential'], 0.)

    def test_true_terminal_correction_including_zero_step_failure(self):
        for n in (0, 1, 50):
            r=self.candidate().step(**self.row(0,.4,.9,n=n,terminal=True,hard='FLIGHT_VOLUME_EXIT'))
            self.assertEqual(r['components']['approach_potential'], -.4)
        truncated = self.candidate().step(**self.row(0,.4,.9,truncated=True))
        self.assertAlmostEqual(truncated['components']['approach_potential'], .995*.9-.4)
        self.assertEqual(truncated['components']['full_task_terminal'],0.)
        self.assertEqual(truncated['components']['failed_terminal'],0.)

    def test_touch_gate_latches_before_pending_load_and_survives_restore(self):
        ledger=self.candidate()
        first=self.row(0,.4,.8); first['signed_contact'][-1]=True
        self.assertEqual(ledger.step(**first)['components']['approach_potential'],-.4)
        saved=json.loads(json.dumps(ledger.state_dict()))
        restored=self.candidate(); restored.load_state_dict(saved)
        r=restored.step(**self.row(1,.8,.9,first=native(tick=50,loaded_tick=51)))
        self.assertEqual(r['components']['approach_potential'],0.)
        self.assertEqual(r['components']['qualified_once'],4.)
        self.assertEqual(restored.step(**self.row(2,.9,1.,signed=True))['components']['approach_potential'],0.)
        with self.assertRaises(ValueError): FullTaskReward(RECOVERY,episode_id='potential-fixture').load_state_dict(saved)

    def test_same_start_discounted_ranking_cannot_be_hacked_by_touch_dwell_or_abort(self):
        scores={}
        for case in ('clean','recontact','body','timeout','dwell','abort'):
            a=FullTaskReward(RECOVERY,episode_id=case); b=self.candidate(case)
            scores[case]=[0.,0.]
            steps=1 if case=='abort' else 10
            for i in range(steps):
                touch=case in ('clean','recontact','body') and i>=2
                row=self.row(i,.2+i*.03,.2+(i+1)*.03,first=native(tick=101) if touch else None,
                    body=case=='body' and i==4,signed=case=='recontact' and i==5,
                    terminal=i==steps-1,complete=case!='abort' and i==steps-1,
                    recovered=case=='clean' and i==steps-1,hard='SPEED_LIMIT' if case=='abort' else None)
                for j,ledger in enumerate((a,b)): scores[case][j]+=.995**i*ledger.step(**row)['reward']
            self.assertAlmostEqual(scores[case][1]-scores[case][0],-.2,places=12)
        for j in (0,1):
            self.assertGreater(scores['clean'][j],max(v[j] for k,v in scores.items() if k!='clean'))

    def test_disabled_exact_and_bad_discount_or_missing_current_metrics_rejected(self):
        a=FullTaskReward(RECOVERY,episode_id='fixture')
        b=FullTaskReward(RECOVERY,episode_id='fixture',approach_profile='disabled')
        row=window(0,first=native(),terminal=True,complete=True,recovered=True)
        self.assertEqual(a.step(**row),b.step(**row)); self.assertEqual(a.state_dict(),b.state_dict())
        with self.assertRaises(ValueError): self.candidate().step(**window(0))
        with self.assertRaises(ValueError): FullTaskReward(RECOVERY,episode_id='bad',approach_profile='joint_potential_v1',shaping_gamma=.99)
        with self.assertRaises(ValueError): FullTaskReward(RECOVERY,episode_id='bad',approach_profile='joint_potential_v1',recovery_profile='reflex_continuous_v1')
        for phi in (np.full(51,np.nan), np.full(51,1.1), np.ones(52)):
            row=window(0); row['metrics']['approach_potential']=phi
            with self.assertRaises(ValueError): self.candidate().step(**row)

    def aligned(self, gap=.03, approach=.1):
        spec=load_contact_spec(); normal=spec.target_normal
        w=np.sqrt((1+normal[2])/2)
        q=np.r_[w,np.cross([0.,0.,1.],normal)/(2*w)]
        state=np.r_[spec.target_center+(gap-spec.patch_face_z_m)*normal,q,-approach*normal,np.zeros(3)]
        return spec,state

    def test_current_geometry_units_frame_speed_band_and_no_center_success_gate(self):
        from rm27_asm2.full_task_approach import approach_metrics
        spec,x=self.aligned()
        p=approach_metrics(x[None],spec)
        self.assertAlmostEqual(p['approach_gap_m'][0],.03,places=12)
        self.assertAlmostEqual(p['approach_speed_m_s'][0],.1,places=12)
        self.assertAlmostEqual(p['approach_tangent_speed_m_s'][0],0.,places=12)
        self.assertLess(p['approach_alignment_deg'][0],1e-5)
        def phi(state): return approach_metrics(state[None],spec)['approach_potential'][0]
        near=x.copy(); near[:3]-=.02*spec.target_normal
        self.assertGreater(phi(near),phi(x))
        off=x.copy();off[:3]+=.2*spec.target_rotation[:,0]
        self.assertLess(phi(off),phi(x))
        left=x.copy();left[:3]+=.02*spec.target_rotation[:,1]
        self.assertAlmostEqual(phi(left),phi(x),places=12)
        fast=x.copy(); fast[7:10]=-1.*spec.target_normal
        self.assertLess(phi(fast),phi(x))
        retract=x.copy(); retract[7:10]=.3*spec.target_normal
        self.assertLess(phi(retract),phi(x))
        tangent=x.copy();tangent[7:10]+=.6*spec.target_rotation[:,0]
        self.assertLess(phi(tangent),phi(x))
        tilted=x.copy(); tilted[3:7]=[1.,0.,0.,0.]
        self.assertLess(phi(tilted),phi(x))

    def test_rotating_patch_velocity_is_not_com_velocity_and_uses_same_selected_point(self):
        from rm27_asm2.full_task_approach import approach_metrics,patch_points
        from rm27_asm2.flight_suite import rotation_matrix
        spec,x=self.aligned(); x[10:13]=[.4,-.3,.2]
        metrics=approach_metrics(x[None],spec)
        point=patch_points(spec)[metrics['approach_point_index'][0]]
        r=rotation_matrix(x[3:7]); velocity=x[7:10]+r@np.cross(x[10:13],point)
        self.assertAlmostEqual(metrics['approach_speed_m_s'][0],-velocity@spec.target_normal,places=12)
        self.assertGreater(abs(metrics['approach_speed_m_s'][0]-.1),1e-6)
        self.assertAlmostEqual(metrics['approach_tangent_speed_m_s'][0],np.linalg.norm(velocity-(velocity@spec.target_normal)*spec.target_normal),places=12)
        flipped=x.copy();flipped[3:7]*=-1
        for key,value in metrics.items(): np.testing.assert_allclose(approach_metrics(flipped[None],spec)[key],value,atol=1e-12)


if __name__ == '__main__': unittest.main()
