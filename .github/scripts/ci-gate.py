#!/usr/bin/env python3
"""Evaluate the ci-gate commit status for one commit.

Reads every GitHub Actions workflow run recorded for SHA, keeps the newest run of
each workflow (by run number, then attempt), and reads that run's jobs. The
ci-gate commit status on SHA is then:

  failure  if any job concluded failure, cancelled, timed_out, action_required
           or startup_failure, or any run ended in startup_failure
  pending  if any run or job has not completed yet
  success  otherwise (success, skipped and neutral pass), including a commit
           on which no path-filtered workflow ran at all

The gate's own runs and jobs are excluded. Allowed-failure checks: none. No
chrono-rs workflow marks a job continue-on-error, so every failure counts.

Environment: GH_TOKEN, REPO (owner/name), SHA, EVENT_NAME, GRACE_SECONDS, RUN_URL.
Uses only the Python standard library.
"""
import json
import os
import sys
import time
import urllib.error
import urllib.request

API = os.environ.get("GITHUB_API_URL", "https://api.github.com")
TOKEN = os.environ["GH_TOKEN"]
REPO = os.environ["REPO"]
SHA = os.environ["SHA"]
EVENT = os.environ.get("EVENT_NAME", "")
GRACE = int(os.environ.get("GRACE_SECONDS", "120"))
RUN_URL = os.environ.get("RUN_URL", "")
GATE_PATH = ".github/workflows/ci-gate.yml"
GATE_JOB = "evaluate-ci-gate"
CONTEXT = "ci-gate"
BAD = {"failure", "cancelled", "timed_out", "action_required", "startup_failure"}
OK = {"success", "skipped", "neutral"}


def api(path, method="GET", body=None):
    url = path if path.startswith("http") else API + path
    data = json.dumps(body).encode() if body is not None else None
    for attempt in range(5):
        req = urllib.request.Request(url, data=data, method=method)
        req.add_header("Authorization", "Bearer " + TOKEN)
        req.add_header("Accept", "application/vnd.github+json")
        req.add_header("X-GitHub-Api-Version", "2022-11-28")
        try:
            with urllib.request.urlopen(req, timeout=60) as resp:
                raw = resp.read()
                return json.loads(raw) if raw else None
        except urllib.error.HTTPError as err:
            if err.code in (403, 429, 500, 502, 503, 504) and attempt < 4:
                time.sleep(5 * (attempt + 1))
                continue
            raise
        except urllib.error.URLError:
            if attempt < 4:
                time.sleep(5 * (attempt + 1))
                continue
            raise


def paged(path, key):
    out = []
    page = 1
    while True:
        sep = "&" if "?" in path else "?"
        data = api(f"{path}{sep}per_page=100&page={page}")
        items = data.get(key, [])
        out.extend(items)
        if len(items) < 100:
            return out
        page += 1


def newest_runs():
    runs = paged(f"/repos/{REPO}/actions/runs?head_sha={SHA}", "workflow_runs")
    best = {}
    for run in runs:
        if run.get("path", "").split("@")[0] == GATE_PATH:
            continue
        key = run["workflow_id"]
        rank = (run.get("run_number", 0), run.get("run_attempt", 0))
        if key not in best or rank > best[key][0]:
            best[key] = (rank, run)
    return [v[1] for v in best.values()]


def evaluate():
    failed, waiting, passed = [], [], []
    for run in newest_runs():
        label = run.get("name", str(run["workflow_id"]))
        if run["status"] == "completed" and run.get("conclusion") == "startup_failure":
            failed.append(f"{label}: startup_failure")
            continue
        jobs = paged(f"/repos/{REPO}/actions/runs/{run['id']}/jobs?filter=latest", "jobs")
        jobs = [j for j in jobs if j["name"] != GATE_JOB]
        if not jobs:
            if run["status"] != "completed":
                waiting.append(f"{label}: {run['status']}")
            elif run.get("conclusion") in BAD:
                failed.append(f"{label}: {run.get('conclusion')}")
            continue
        for job in jobs:
            name = f"{label} / {job['name']}"
            if job["status"] != "completed":
                waiting.append(f"{name}: {job['status']}")
            elif job.get("conclusion") in BAD:
                failed.append(f"{name}: {job.get('conclusion')}")
            elif job.get("conclusion") in OK:
                passed.append(name)
            else:
                failed.append(f"{name}: {job.get('conclusion')}")
    if failed:
        state = "failure"
    elif waiting:
        state = "pending"
    else:
        state = "success"
    return state, failed, waiting, passed


def set_status(state, description):
    api(
        f"/repos/{REPO}/statuses/{SHA}",
        "POST",
        {
            "state": state,
            "context": CONTEXT,
            "description": description[:140],
            "target_url": RUN_URL,
        },
    )
    print(f"ci-gate={state}: {description}")


def main():
    if EVENT in ("pull_request", "merge_group"):
        # Give the path-filtered workflows time to register their runs.
        time.sleep(GRACE)
    state, failed, waiting, passed = evaluate()
    if state == "pending" and EVENT in ("pull_request", "merge_group"):
        # Poll for a bounded time; later workflow_run events re-evaluate anyway.
        deadline = time.time() + int(os.environ.get("POLL_SECONDS", "1200"))
        while state == "pending" and time.time() < deadline:
            time.sleep(60)
            state, failed, waiting, passed = evaluate()
    if state == "failure":
        desc = f"{len(failed)} failed: " + ", ".join(failed)
    elif state == "pending":
        desc = f"waiting for {len(waiting)}: " + ", ".join(waiting)
    else:
        desc = f"all {len(passed)} checks passed" if passed else "no checks ran for this change"
    set_status(state, desc)
    summary = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary:
        with open(summary, "a") as fh:
            fh.write(f"### ci-gate: {state}\n\n")
            for title, items in (("Failed", failed), ("Waiting", waiting), ("Passed", passed)):
                if items:
                    fh.write(f"**{title}**\n\n" + "".join(f"- {i}\n" for i in items) + "\n")
    # The job itself fails only when the gate fails, so the run list shows it.
    sys.exit(1 if state == "failure" else 0)


if __name__ == "__main__":
    main()
