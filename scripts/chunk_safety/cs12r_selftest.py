#!/usr/bin/env python3
"""Offline CS12R regression for the lost first adoption marker."""

from __future__ import annotations

import json
import pathlib
import subprocess
import sys
import tempfile
import unittest

import cs03_analyze as A3
import cs12_analyze as A12
import cs12_observability as O


def row(sim: float, wall: float, tfs: float) -> tuple:
    return (sim, wall, tfs, 0.0, (0.0,) * 6, (0.0,) * 6)


class RecoveryObservabilityTests(unittest.TestCase):
    def test_original_late_capture_pattern_and_correction(self):
        pubs = [10.0 + k for k in range(5)]
        # Original M1 rep 1 pattern: first retained sample is already at 0,
        # followed by four visible 1 Hz replacement resets.
        late = [row(1.002, 10.0024, 0.0), row(1.004, 10.004, 0.002)]
        for k in range(1, 5):
            late += [row(1.0 + k, pubs[k] + .001, .998),
                     row(1.002 + k, pubs[k] + .004, 0.0)]
        data = lambda rows: {'wall': [r[1] for r in rows],
                             'ref_tfs': [r[2] for r in rows]}
        self.assertEqual(len(A12.reset_indices(data(late), pubs[0])), 4)
        self.assertIsNone(O.initial_reset_index(late, pubs[0], pubs[1]))

        captured = [row(.998, 9.999, 3.968)] + late
        self.assertEqual(len(A12.reset_indices(data(captured), pubs[0])), 5)
        self.assertEqual(O.initial_reset_index(captured, pubs[0], pubs[1]), 1)

    def test_readiness_requires_fresh_samples_clock_and_reference(self):
        samples = [row(1.0, 9.990, 3.950), row(1.002, 9.992, 3.952)]
        kwargs = dict(capture_start_wall_s=9.989, clock_start_s=1.0,
                      clock_now_s=1.004, publisher_count=1, joint_count=6)
        self.assertTrue(O.capture_ready(samples, **kwargs))
        self.assertFalse(O.capture_ready(samples[:1], **kwargs))
        self.assertFalse(O.capture_ready(samples, **{**kwargs, 'clock_now_s': 1.0}))
        self.assertFalse(O.capture_ready(samples, **{**kwargs, 'publisher_count': 0}))
        self.assertFalse(O.capture_ready(samples, **{**kwargs, 'capture_start_wall_s': 9.991}))
        self.assertFalse(O.capture_ready(samples, **{**kwargs, 'clock_start_s': 1.002}))
        self.assertFalse(O.capture_ready([samples[0], row(1.002, 9.992, 0.0)], **kwargs))

    def test_preserved_failure_when_local_evidence_exists(self):
        root = pathlib.Path(__file__).resolve().parents[2]
        folder = root / 'evidence/cs12_smoothing_campaign_20261129_112442/runs/M1_rep1'
        if not folder.exists():
            self.skipTest('local-only original evidence is unavailable')
        record = json.loads((folder / 'run_record.json').read_text())
        cs = A3.load_cs(folder / record['evidence_files']['controller_state'])
        pub = json.loads((folder / record['evidence_files']['published_commands']).read_text())['chunks']
        self.assertEqual(cs['ref_tfs'][0], 0.0)
        self.assertGreater(cs['wall'][0], pub[0]['publish_wall_monotonic_s'])
        self.assertEqual(len(A12.reset_indices(cs, pub[0]['publish_wall_monotonic_s'])), 4)

    def test_draft_contract_blocks_recovery_launch(self):
        script = pathlib.Path(__file__).with_name('cs12_campaign.py')
        contract = pathlib.Path(__file__).resolve().parents[2] / (
            'docs/chunk_safety/CS12R_RECOVERY_CONTRACT.md')
        banner = '\n'.join(contract.read_text().splitlines()[:5])
        if '**Status: FROZEN' in banner and 'NOT FROZEN' not in banner:
            self.skipTest('manual freeze completed; draft refusal is inapplicable')
        with tempfile.TemporaryDirectory() as tmp:
            evidence = pathlib.Path(tmp) / 'must_not_exist'
            proc = subprocess.run([sys.executable, str(script), '--recovery',
                                   '--evidence', str(evidence)],
                                  capture_output=True, text=True, timeout=20)
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
            self.assertFalse(evidence.exists())


if __name__ == '__main__':
    unittest.main(verbosity=2)
