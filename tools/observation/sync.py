"""Optional W&B transport for saved Native evidence; no research imports.

The SQLite journal is a recoverable outbox, not an exactly-once promise. On
restart, remote event IDs acknowledge uncertain submissions. Tables and counts
are source-derived snapshots, so a network retry never adds to a denominator.
"""
from __future__ import annotations

import base64
from contextlib import contextmanager
import fcntl
import hashlib
import json
import math
import netrc
import os
from pathlib import Path
import sqlite3
import tempfile
import time
from urllib.error import HTTPError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


def digest(value):
    return hashlib.sha256(canonical(value).encode()).hexdigest()


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n")
            stream.close()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


@contextmanager
def exclusive_writer(directory, name="sync"):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / (name + ".lock")).open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("Another observer owns this output directory") from None
        try:
            yield
        finally:
            fcntl.flock(lock, fcntl.LOCK_UN)


def destination(config_path):
    cfg = json.loads(Path(config_path).read_text())
    endpoint = cfg.get("base_url", "")
    parsed = urlsplit(endpoint)
    if (parsed.scheme != "https" or not parsed.hostname or parsed.username
            or parsed.password or parsed.query or parsed.fragment):
        raise ValueError("W&B endpoint must be a credential-free HTTPS URL")
    for field in ("entity", "project"):
        value = cfg.get(field)
        if not isinstance(value, str) or not value or "/" in value:
            raise ValueError("W&B entity and project are required")
    return {key: cfg[key] for key in ("base_url", "entity", "project")}


def _http_failure(error):
    content_type = error.headers.get_content_type()
    reason = "HTTP_ERROR"
    if error.code == 403 and content_type == "text/html":
        reason = "WANDB_API_HTTP_403_HTML"
    return {"status": "BLOCKED", "reason": reason, "http_status": error.code,
            "content_type": content_type}


def probe_api(cfg):
    """Check the GraphQL endpoint without loading or sending credentials."""
    endpoint = cfg["base_url"].rstrip("/") + "/graphql"
    req = Request(endpoint, data=canonical({"query": "{ __typename }"}).encode(),
                  headers={"Content-Type": "application/json"})
    try:
        with urlopen(req, timeout=8) as response:
            content_type = response.headers.get_content_type()
            status = response.status
    except HTTPError as exc:
        with exc:
            failure = _http_failure(exc)
        if failure["http_status"] not in (401, 403) or failure["content_type"] not in (
                "application/json", "application/graphql-response+json"):
            return failure | {"endpoint": endpoint}
        status, content_type = failure["http_status"], failure["content_type"]
    except OSError as exc:
        return {"status": "BLOCKED", "reason": "SERVICE_UNAVAILABLE", "endpoint": endpoint,
                "error_type": type(exc).__name__}
    if content_type not in ("application/json", "application/graphql-response+json"):
        return {"status": "BLOCKED", "reason": "UNEXPECTED_WANDB_API_RESPONSE", "endpoint": endpoint,
                "http_status": status, "content_type": content_type}
    return {"status": "PASS", "reason": "WANDB_API_RESPONDS_WITH_JSON", "endpoint": endpoint,
            "http_status": status, "content_type": content_type}


def probe_destination(cfg):
    """Read only the exact configured project. Never create a project or log in."""
    key = os.environ.get("WANDB_API_KEY")
    if not key:
        try:
            auth = netrc.netrc().authenticators(urlsplit(cfg["base_url"]).hostname)
            key = auth[2] if auth else None
        except (OSError, netrc.NetrcParseError):
            pass
    if not key:
        return {"status": "BLOCKED", "reason": "NO_CONFIGURED_AUTH"}
    query = {"query": "query($name:String!,$entity:String!){project(name:$name,entityName:$entity){name}}",
             "variables": {"name": cfg["project"], "entity": cfg["entity"]}}
    token = base64.b64encode(("api:" + key).encode()).decode()
    req = Request(cfg["base_url"].rstrip("/") + "/graphql", data=canonical(query).encode(),
                  headers={"Content-Type": "application/json", "Authorization": "Basic " + token})
    try:
        with urlopen(req, timeout=8) as response:
            payload = json.load(response)
        if payload.get("errors") or not (payload.get("data") or {}).get("project"):
            return {"status": "BLOCKED", "reason": "EXISTING_PROJECT_NOT_ACCESSIBLE"}
        return {"status": "PASS", "reason": "EXISTING_PROJECT_ACCESS_CONFIRMED"}
    except HTTPError as exc:
        with exc:
            return _http_failure(exc)
    except Exception as exc:
        return {"status": "BLOCKED", "reason": "SERVICE_UNAVAILABLE", "error_type": type(exc).__name__}


def run_identity(snapshot, arm):
    return "obs-" + digest([snapshot["study"]["sha256"], arm])[:24]


def scalar(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def observation_events(snapshot, arm):
    """Deterministic source events; history steps are independent of x axes."""
    study_sha = snapshot["study"]["sha256"]
    events = []
    for point in snapshot["arms"][arm].get("learning") or []:
        metrics = {"train/transitions": point.get("trained", point.get("frames"))}
        for key in ("reward_mean", "completed_episodes", "prefix_tokens", "updates"):
            if scalar(point.get(key)):
                metrics["train/" + key] = point[key]
        for key in ("actor_loss", "critic_loss", "actor_grad", "critic_grad", "approx_kl"):
            if scalar(point.get(key)):
                metrics["ppo/" + key] = point[key]
        for i, value in enumerate(point.get("log_std") or []):
            if scalar(value):
                metrics[f"ppo/log_std_{i}"] = value
        if not scalar(metrics["train/transitions"]):
            continue
        event = {"kind": "learning", "metrics": metrics}
        event["id"] = digest([study_sha, arm, event])
        events.append(event)
    for group in snapshot.get("evaluation_summaries", []):
        if group["arm"] != arm or not group.get("evaluated"):
            continue
        prefix = "eval/" + group["suite"] + "/"
        metrics = {"eval/checkpoint_transitions": group["checkpoint"]}
        for key in ("evaluated", "expected", "qualified", "recovery", "clean_full_task", "body_loaded", "hard_failure"):
            if scalar(group.get(key)):
                metrics[prefix + key] = group[key]
        denominator = group.get("evaluated")
        if denominator:
            for key in ("qualified", "recovery", "clean_full_task", "body_loaded", "hard_failure"):
                if scalar(group.get(key)):
                    metrics[prefix + key + "_rate"] = group[key] / denominator
        event = {"kind": "evaluation", "metrics": metrics}
        event["id"] = digest([study_sha, arm, event])
        events.append(event)
    return sorted(events, key=lambda e: (e["metrics"].get("train/transitions", e["metrics"].get("eval/checkpoint_transitions", 0)), e["kind"], e["id"]))


CASE_COLUMNS = (
    "checkpoint", "suite", "source_id", "source_time_s", "qualified", "recovered", "clean_full_task",
    "body_loaded_points", "contact_reason", "first_touch_time_s", "recovery_reason", "hard_failure",
    "first_failure_elapsed_s", "first_failure", "signed_recontact", "loaded_recontact", "replay_label",
    "replay_status", "replay_url", "replay_sha256", "checkpoint_sha256", "scorer_sha256",
    "evaluation_kind", "heldout", "official_impact_score", "reset_id", "arm", "case_id",
)


def table_rows(rows, columns):
    return [[canonical(row.get(key)) if isinstance(row.get(key), (dict, list)) else row.get(key)
             for key in columns] for row in rows]


class Journal:
    def __init__(self, path):
        self.db = sqlite3.connect(path)
        self.db.execute("CREATE TABLE IF NOT EXISTS events (seq INTEGER PRIMARY KEY, run TEXT, id TEXT, payload TEXT, state TEXT DEFAULT 'pending', UNIQUE(run,id))")
        self.db.execute("CREATE TABLE IF NOT EXISTS metadata (key TEXT PRIMARY KEY, value TEXT)")
        self.db.commit()

    def enqueue(self, run, events):
        self.db.executemany("INSERT OR IGNORE INTO events(run,id,payload) VALUES(?,?,?)",
                            [(run, event["id"], canonical(event)) for event in events])
        self.db.commit()

    def acknowledge(self, run, event_ids):
        self.db.executemany("UPDATE events SET state='sent' WHERE run=? AND id=?", [(run, value) for value in event_ids])
        self.db.commit()

    def pending(self, run):
        return [json.loads(row[0]) for row in self.db.execute("SELECT payload FROM events WHERE run=? AND state!='sent' ORDER BY seq", (run,))]

    def get(self, key):
        row = self.db.execute("SELECT value FROM metadata WHERE key=?", (key,)).fetchone()
        return json.loads(row[0]) if row else None

    def set(self, key, value):
        self.db.execute("INSERT OR REPLACE INTO metadata(key,value) VALUES(?,?)", (key, canonical(value)))
        self.db.commit()

    def close(self):
        self.db.close()


def make_report(cfg, snapshot, replay_url=None):
    """Construct a dedicated report; construction itself does not publish."""
    import wandb_workspaces.reports.v2 as wr
    study = snapshot["study"]
    base_filter = f"Config('study_sha256') = '{study['sha256']}'"
    runs = wr.Runset(entity=cfg["entity"], project=cfg["project"], filters=base_filter)
    blocks = [wr.H1(text=study["id"]), wr.P(text=(
        "訓練採隨機動作。固定 checkpoint 使用 mean policy 作 development 評估，目前有一個來源族，"
        "獨立 held-out 與官方衝擊評估尚無資料。各臂 reward 使用自己的公式。研究狀態見進度表。"))]
    blocks.append(wr.PanelGrid(runsets=[runs], panels=[
        wr.WeavePanelSummaryTable(table_name="progress"),
        wr.ScalarChart(metric="budget/trained", title="已訓練決策"),
        wr.ScalarChart(metric="budget/consumed", title="已消耗決策"),
        wr.ScalarChart(metric="budget/evaluations_charged", title="已扣評估額度"),
        wr.ScalarChart(metric="budget/evaluations_completed", title="已保存評估"),
    ]))
    for arm in snapshot["arms"]:
        arm_runs = wr.Runset(entity=cfg["entity"], project=cfg["project"], filters=base_filter + f" and Config('arm') = '{arm}'")
        blocks.extend([wr.H2(text=f"{arm}：訓練診斷"), wr.PanelGrid(runsets=[arm_runs], panels=[
            wr.LinePlot(x="train/transitions", y=["train/reward_mean"], title="每批 reward 平均（不同公式不比較高低）"),
            wr.LinePlot(x="train/transitions", y=["ppo/approx_kl"], title="PPO KL"),
            wr.LinePlot(x="train/transitions", y=["ppo/actor_loss", "ppo/critic_loss"], title="Actor / Critic loss"),
            wr.WeavePanelSummaryTable(table_name="training_groups"),
        ])])
    for suite, title in (("normal", "正常入口"), ("late", "晚起點")):
        blocks.extend([wr.H2(text=f"{title}：固定 development 評估"), wr.PanelGrid(runsets=[runs], panels=[
            wr.LinePlot(x="eval/checkpoint_transitions", y=[f"eval/{suite}/{metric}_rate"], title=label)
            for metric, label in (("qualified", "合格首觸比例"), ("recovery", "恢復比例"), ("clean_full_task", "完整成功比例"), ("body_loaded", "機身受載比例"))
        ])])
    blocks.extend([wr.H2(text="評估分母與失敗原因"), wr.PanelGrid(runsets=[runs], panels=[
        wr.WeavePanelSummaryTable(table_name="evaluation_counts")])])
    blocks.append(wr.H2(text="案例表與回放"))
    if replay_url:
        blocks.append(wr.P(text=wr.Link(text="下載互動 HTML 回放", url=replay_url)))
    blocks.append(wr.PanelGrid(runsets=[runs], panels=[wr.WeavePanelSummaryTable(table_name="cases")]))
    return wr.Report(entity=cfg["entity"], project=cfg["project"], title="RM27 觀測 · " + study["id"], description="唯讀來源紀錄；不執行訓練、評分或 rollout。", blocks=blocks)


class Publisher:
    """One independent observer owns these SDK runs, never the training runs."""
    def __init__(self, cfg, output, offline=False):
        self.cfg, self.offline = cfg, offline
        self.output = Path(output).resolve()
        self.output.mkdir(parents=True, exist_ok=True)
        os.environ["WANDB_DATA_DIR"] = str(self.output / "sdk-data")
        os.environ["WANDB_CACHE_DIR"] = str(self.output / "sdk-cache")
        if not offline:
            # The Reports SDK reads its endpoint through the W&B environment.
            os.environ["WANDB_BASE_URL"] = cfg["base_url"]
        import wandb
        self.wandb = wandb
        self.journal = None if offline else Journal(self.output / "online.sqlite")
        self.runs, self.submitted = {}, {}
        self.report_links = {}
        self.pending_studies = {}
        self.pending_tables = {}
        self.replays = {}
        self.batch = str(time.time_ns()) if offline else ""

    def _journal_key(self, kind, identity):
        return f"{digest(self.cfg)}:{kind}:{identity}"

    def _run(self, snapshot, arm):
        stable_id = run_identity(snapshot, arm)
        if stable_id in self.runs:
            return stable_id, self.runs[stable_id]
        run_key = self._journal_key("run", stable_id)
        known = self.journal.get(run_key) if self.journal else None
        journal_run = self._journal_key("history", stable_id)
        if known and not self.offline and self.journal.pending(journal_run):
            api = self.wandb.Api(overrides={"base_url": self.cfg["base_url"]}, timeout=15)
            remote = api.run(f"{self.cfg['entity']}/{self.cfg['project']}/{stable_id}")
            self.journal.acknowledge(journal_run, (row["observer/event_id"] for row in
                remote.scan_history(keys=["observer/event_id"]) if row.get("observer/event_id")))
        study = snapshot["study"]
        settings = self.wandb.Settings(base_url=self.cfg["base_url"], console="off", save_code=False,
                                      disable_code=True, disable_git=True, x_disable_meta=True, x_disable_stats=True,
                                      x_disable_machine_info=True,
                                      quiet=True, init_timeout=30, finish_timeout=60, finish_timeout_raises=True)
        run = self.wandb.init(entity=self.cfg["entity"], project=self.cfg["project"],
            id=stable_id if not self.offline else stable_id + "-" + self.batch[-8:],
            name=study["id"] + "/" + arm, group="observation-" + study["sha256"][:16],
            job_type="saved-native-observation", mode="offline" if self.offline else "online",
            resume=None if self.offline else ("must" if known else "allow"), reinit="create_new",
            dir=str(self.output), settings=settings,
            config={"study_sha256": study["sha256"], "study_id": study["id"], "arm": arm,
                    "reward_profiles": study.get("reward_profiles", {}).get(arm, {}),
                    "evaluation_kind": "NATIVE_FROZEN_CHECKPOINT_DEVELOPMENT", "heldout": False,
                    "source_kind": "saved_native_actor", "observer_schema": snapshot["schema"]})
        run.define_metric("train/transitions")
        run.define_metric("eval/checkpoint_transitions")
        run.define_metric("train/*", step_metric="train/transitions")
        run.define_metric("ppo/*", step_metric="train/transitions")
        run.define_metric("eval/normal/*", step_metric="eval/checkpoint_transitions")
        run.define_metric("eval/late/*", step_metric="eval/checkpoint_transitions")
        self.runs[stable_id], self.submitted[stable_id] = run, set()
        if not self.offline:
            self.journal.set(run_key, {"created": True})
        return stable_id, run

    def _replay(self, snapshot, run):
        replay = snapshot.get("replay") or {}
        if not replay.get("path") or not replay.get("sha256"):
            return None
        study_sha = snapshot["study"]["sha256"]
        key = self._journal_key("replay", study_sha)
        previous = self.replays.get(key) or (None if self.offline else self.journal.get(key))
        if previous and previous["sha256"] == replay["sha256"]:
            return previous.get("url")
        path = Path(replay["path"])
        raw = path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != replay["sha256"]:
            raise ValueError("Replay changed after snapshot; retry with fresh evidence")
        name = "replay-" + study_sha[:16]
        staged = self.output / "replays" / (replay["sha256"] + ".html")
        staged.parent.mkdir(exist_ok=True)
        staged.write_bytes(raw)
        artifact = self.wandb.Artifact(name, type="saved-replay", metadata={"sha256": replay["sha256"],
            "study_sha256": study_sha, "clips": replay.get("clips", []), "new_rollouts": 0})
        artifact.add_file(str(staged), name="representative-replay.html")
        logged = run.log_artifact(artifact)
        url = None if self.offline else logged.wait(timeout=45).url
        version = {"sha256": replay["sha256"], "url": url, "name": name}
        self.replays[key] = version
        if not self.offline:
            self.journal.set(key, version)
        return url

    def _table(self, run, stable_id, name, columns, rows, payload):
        signature = digest([columns, rows])
        key = self._journal_key("table-" + name, stable_id)
        previous = self.pending_tables.get(key) or (None if self.offline else self.journal.get(key))
        if previous != signature:
            payload[name] = self.wandb.Table(columns=list(columns), data=table_rows(rows, columns))
            self.pending_tables[key] = signature

    def publish(self, snapshot):
        replay_url = None
        for arm, data in snapshot["arms"].items():
            stable_id, run = self._run(snapshot, arm)
            replay_url = self._replay(snapshot, run) or replay_url
            events = observation_events(snapshot, arm)
            journal_run = self._journal_key("history", stable_id)
            if not self.offline:
                self.journal.enqueue(journal_run, events)
            pending = events if self.offline else self.journal.pending(journal_run)
            for event in pending:
                if event["id"] in self.submitted[stable_id]:
                    continue
                run.log(event["metrics"] | {"observer/event_id": event["id"]})
                self.submitted[stable_id].add(event["id"])
            training = data.get("training") or {}
            budget = data.get("budget") or {}
            comparison = snapshot.get("comparison") or {}
            summary = {"source_status": data["status"], "source_last_update": data.get("last_data_update"),
                       "current_stage": data.get("current_stage"), "sync_updated_unix": time.time(),
                       "independent_heldout": "NOT_EVALUATED", "training": training,
                       "study_decision": comparison.get("decision")}
            summary.update({"budget/" + k: v for k, v in budget.items()})
            run.summary.update(summary)
            progress = {"arm": arm, "status": data["status"], "last_saved_update": data.get("last_data_update"),
                        "next_reset_stage": (data.get("current_stage") or {}).get("number"),
                        "episodes": training.get("completed_episodes"), "pending_tail": training.get("pending_tail"),
                        "reward_profiles": snapshot["study"].get("reward_profiles", {}).get(arm),
                        "study_decision": comparison.get("decision")} | budget
            payload = {}
            self._table(run, stable_id, "progress", tuple(progress), [progress], payload)
            groups = []
            for group in training.get("groups", []):
                rates = {key + "_rate": group[key] / group["episodes"]
                         for key in ("qualified", "recovery", "clean_full_task")
                         if group["episodes"] and scalar(group.get(key))}
                groups.append(group | rates)
            training_columns = ("stage_label", "source_time_s", "episodes", "qualified", "qualified_rate", "recovery",
                                "recovery_rate", "clean_full_task", "clean_full_task_rate", "body_loaded", "contact_reasons", "hard_failures")
            self._table(run, stable_id, "training_groups", training_columns, groups, payload)
            groups = [g for g in snapshot["evaluation_summaries"] if g["arm"] == arm and g["evaluated"]]
            evaluation_columns = ("checkpoint", "suite", "status", "evaluated", "expected", "qualified", "recovery",
                                  "clean_full_task", "body_loaded", "contact_reasons", "recovery_reasons", "hard_failures")
            self._table(run, stable_id, "evaluation_counts", evaluation_columns, groups, payload)
            cases = [c | {"replay_status": "AVAILABLE" if c.get("replay") else "NOT_RECORDED",
                          "replay_url": replay_url if c.get("replay") else None}
                     for c in snapshot.get("cases", []) if c["arm"] == arm]
            self._table(run, stable_id, "cases", CASE_COLUMNS, cases, payload)
            if payload:
                run.log(payload)
        if not self.offline:
            self.pending_studies[snapshot["study"]["sha256"]] = (snapshot, replay_url)

    def publish_reports(self):
        for study_sha, (snapshot, replay_url) in self.pending_studies.items():
            key = self._journal_key("report", study_sha)
            saved = self.journal.get(key)
            if not saved or saved.get("replay_url") != replay_url:
                report = make_report(self.cfg, snapshot, replay_url)
                if saved:
                    report.id = saved["id"]
                report.save()
                saved = {"url": report.url, "id": report.id, "replay_url": replay_url}
                self.journal.set(key, saved)
            self.report_links[snapshot["study"]["id"]] = saved["url"]

    def finish(self, success=True):
        failures = []
        try:
            for stable_id, run in self.runs.items():
                try:
                    run.finish(exit_code=0 if success else 1)
                    if success and not self.offline:
                        self.journal.acknowledge(self._journal_key("history", stable_id), self.submitted[stable_id])
                except Exception as exc:
                    failures.append(type(exc).__name__)
            if success and not failures and not self.offline:
                for key, signature in self.pending_tables.items():
                    self.journal.set(key, signature)
                self.publish_reports()
        finally:
            if self.journal:
                self.journal.close()
        if failures:
            raise RuntimeError("W&B flush incomplete: " + ",".join(failures))
