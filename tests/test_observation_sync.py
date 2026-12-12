"""Exercise data selection and recovery against the observer's W&B boundary."""

import hashlib
from email.message import Message
from io import BytesIO
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.error import HTTPError

from tools.observation.sync import Publisher, destination, exclusive_writer, observation_events, probe_api, probe_destination


CONFIG = dict(base_url="https://api.wandb.ai", entity="research", project="rm27")


def snapshot():
    return {
        "schema": "rm27.observation.snapshot/1",
        "study": {"id": "study", "sha256": "a" * 64},
        "arms": {
            "baseline": {"status": "ACTIVE_SAVED_PROGRESS", "learning": [{"trained": 64, "reward_mean": 0.5}]},
            "candidate": {"status": "NOT_STARTED", "learning": None},
        },
        "evaluation_summaries": [
            {"arm": "baseline", "checkpoint": 0, "suite": "normal", "evaluated": 2, "expected": 7, "qualified": 1},
            {"arm": "baseline", "checkpoint": 0, "suite": "late", "evaluated": 0, "expected": 7},
        ],
        "cases": [],
    }


class FakeRun:
    def __init__(self, stream):
        self.stream = stream
        self.summary = {}

    def define_metric(self, *args, **kwargs):
        pass

    def log(self, values):
        self.stream.append(values)

    def finish(self, exit_code):
        pass


class SyncTests(unittest.TestCase):
    def test_wandb_html_403_is_identified_without_sending_a_key(self):
        headers = Message()
        headers["Content-Type"] = "text/html; charset=UTF-8"
        response = HTTPError("https://api.wandb.ai/graphql", 403, "Forbidden", headers, BytesIO(b"Forbidden"))
        with patch.dict("os.environ", {"WANDB_API_KEY": "example"}), \
                patch("tools.observation.sync.netrc.netrc") as credentials, \
                patch("tools.observation.sync.urlopen", side_effect=response) as request:
            result = probe_api(CONFIG)
        self.assertEqual(result["reason"], "WANDB_API_HTTP_403_HTML")
        self.assertEqual(result["http_status"], 403)
        credentials.assert_not_called()
        self.assertIsNone(request.call_args.args[0].get_header("Authorization"))

    def test_json_auth_response_confirms_api_access_only(self):
        headers = Message()
        headers["Content-Type"] = "application/json"
        response = HTTPError("https://api.wandb.ai/graphql", 401, "Unauthorized", headers, BytesIO(b"{}"))
        with patch("tools.observation.sync.urlopen", side_effect=response):
            result = probe_api(CONFIG)
        self.assertEqual(result["reason"], "WANDB_API_RESPONDS_WITH_JSON")
        self.assertEqual(result["http_status"], 401)

    def test_incomplete_eval_has_its_denominator_and_absent_eval_has_no_event(self):
        data = snapshot()
        events = observation_events(data, "baseline")
        evaluation, training = [event["metrics"] for event in events]
        self.assertEqual(evaluation["eval/normal/qualified_rate"], 0.5)
        self.assertEqual(evaluation["eval/normal/expected"], 7)
        self.assertFalse(any(key.startswith("eval/late/") for key in evaluation))
        self.assertEqual(training["train/transitions"], 64)
        self.assertEqual(observation_events(data, "candidate"), [])

    def test_restart_reconciles_partial_upload_and_resends_only_missing_events(self):
        data = snapshot()
        received = {}
        attempted = []

        def init(**kwargs):
            attempted.append(kwargs["id"])
            return FakeRun(received.setdefault(kwargs["id"], []))

        def scan(path):
            return SimpleNamespace(scan_history=lambda **_: iter(received[path.split("/")[-1]]))

        sdk = SimpleNamespace(init=init, Settings=lambda **kw: kw, Table=lambda **kw: kw,
                              Api=lambda **kw: SimpleNamespace(run=scan))
        report = SimpleNamespace(id="report", url="https://wandb.ai/research/rm27/reports/report", save=lambda: None)
        with tempfile.TemporaryDirectory() as tmp, patch.dict(sys.modules, {"wandb": sdk}), \
                patch.dict("os.environ", {}), patch("tools.observation.sync.make_report", return_value=report) as create:
            first = Publisher(CONFIG, tmp)
            first.publish(data)
            baseline = attempted[0]
            kept = received[baseline][0]["observer/event_id"]
            missing = received[baseline][1]["observer/event_id"]
            received[baseline][:] = received[baseline][:1]
            first.finish(success=False)

            retry = Publisher(CONFIG, tmp)
            retry.publish(data)
            retry.finish()
            repeated = Publisher(CONFIG, tmp)
            repeated.publish(data)
            repeated.finish()

            ids = [r["observer/event_id"] for r in received[baseline] if "observer/event_id" in r]
            self.assertEqual(ids, [kept, missing])
            self.assertEqual(sum("evaluation_counts" in row for row in received[baseline]), 1)
            self.assertEqual(repeated.report_links["study"], report.url)
            create.assert_called_once()

    def test_replay_bytes_must_match_saved_hash(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict(sys.modules, {"wandb": SimpleNamespace()}):
            path = Path(tmp) / "replay.html"
            path.write_text("different contents")
            data = snapshot() | {"replay": {"path": str(path), "sha256": hashlib.sha256(b"verified contents").hexdigest()}}
            publisher = Publisher(CONFIG, Path(tmp) / "out", offline=True)
            try:
                with self.assertRaisesRegex(ValueError, "Replay changed"):
                    publisher._replay(data, None)
            finally:
                publisher.finish(success=False)

    def test_missing_auth_does_not_request_network_and_index_has_independent_lock(self):
        with patch.dict("os.environ", {}, clear=True), patch("tools.observation.sync.netrc.netrc", side_effect=FileNotFoundError), \
                patch("tools.observation.sync.urlopen") as network:
            self.assertEqual(probe_destination(CONFIG)["reason"], "NO_CONFIGURED_AUTH")
            network.assert_not_called()
        with tempfile.TemporaryDirectory() as tmp, exclusive_writer(tmp):
            with self.assertRaisesRegex(RuntimeError, "Another observer"), exclusive_writer(tmp):
                self.fail("second sync acquired writer lock")
            with exclusive_writer(tmp, "index"):
                pass

    def test_destination_rejects_embedded_credentials(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "config.json"
            path.write_text('{"base_url":"https://user:token@api.wandb.ai","entity":"a","project":"b"}')
            with self.assertRaisesRegex(ValueError, "credential-free"):
                destination(path)
