#!/usr/bin/env python3
"""Evaluate the ci-gate commit status for one commit, at workflow-run level.

Lists the GitHub Actions workflow runs recorded for SHA (normally one page),
keeps the newest run of each workflow (by run number, then attempt), and uses
each newest run's own status and conclusion:

  failure  if any newest run concluded failure, cancelled, timed_out,
           action_required or startup_failure
  pending  if any newest run has not completed
  success  otherwise (success, skipped and neutral pass), including a commit
           on which no path-filtered workflow ran at all

Jobs are fetched only for failed runs, at most 3 runs, and only to name the
failing jobs in the status description. A typical evaluation costs 1 API call
to list runs, plus 1 call per failed run it describes, plus 1 call to post the
status.

The gate's own runs are excluded. Allowed-failure checks: none.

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
CONTEXT = "ci-gate"
BAD = {"failure", "cancelled", "timed_out", "action_required", "startup_failure"}
OK = {"success", "skipped", "neutral"}
MAX_RUN_PAGES = 2
MAX_DESCRIBED_FAILURES = 3
EMPTY_RECHECKS = int(os.environ.get("EMPTY_RECHECKS", "3"))
CALLS = 0


def api(path, method="GET", body=None):
    global CALLS
    url = path if path.startswith("http") else API + path
    data = json.dumps(body).encode() if body is not None else None
    for attempt in range(4):
        CALLS += 1
        req = urllib.request.Request(url, data=data, method=method)
        req.add_header("Authorization", "Bearer " + TOKEN)
        req.add_header("Accept", "application/vnd.github+json")
        req.add_header("X-GitHub-Api-Version", "2022-11-28")
        try:
            with urllib.request.urlopen(req, timeout=60) as resp:
                raw = resp.read()
                return json.loads(raw) if raw else None
        except urllib.error.HTTPError as err:
            if err.code in (403, 429, 500, 502, 503, 504) and attempt < 3:
                wait = err.headers.get("Retry-After")
                time.sleep(int(wait) if wait and wait.isdigit() else 15 * (attempt + 1))
                continue
            raise
        except urllib.error.URLError:
            if attempt < 3:
                time.sleep(15 * (attempt + 1))
                continue
            raise


def newest_runs():
    runs = []
    for page in range(1, MAX_RUN_PAGES + 1):
        data = api(f"/repos/{REPO}/actions/runs?head_sha={SHA}&per_page=100&page={page}")
        items = data.get("workflow_runs", [])
        runs.extend(items)
        if len(items) < 100:
            break
    best = {}
    for run in runs:
        if run.get("path", "").split("@")[0] == GATE_PATH:
            continue
        key = run["workflow_id"]
        rank = (run.get("run_number", 0), run.get("run_attempt", 0))
        if key not in best or rank > best[key][0]:
            best[key] = (rank, run)
    return [v[1] for v in best.values()]


def failed_job_names(run):
    try:
        jobs = api(f"/repos/{REPO}/actions/runs/{run['id']}/jobs?filter=latest&per_page=100").get("jobs", [])
    except Exception as err:  # naming is best effort; the verdict is already known
        print(f"could not list jobs for run {run['id']}: {err}")
        return []
    return [j["name"] for j in jobs if j.get("conclusion") in BAD]


def evaluate():
    failed, waiting, passed = [], [], []
    described = 0
    for run in newest_runs():
        label = run.get("name", str(run["workflow_id"]))
        if run["status"] != "completed":
            waiting.append(f"{label}: {run['status']}")
        elif run.get("conclusion") in BAD:
            names = []
            if described < MAX_DESCRIBED_FAILURES:
                described += 1
                names = failed_job_names(run)
            detail = f" ({', '.join(names)})" if names else ""
            failed.append(f"{label}: {run.get('conclusion')}{detail}")
        elif run.get("conclusion") in OK:
            passed.append(label)
        else:
            failed.append(f"{label}: {run.get('conclusion')}")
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
        # Give the path-filtered workflows time to register their runs. There is
        # no polling loop: every later workflow_run completion re-evaluates.
        time.sleep(GRACE)
    state, failed, waiting, passed = evaluate()
    if EVENT in ("pull_request", "merge_group") and not (failed or waiting or passed):
        # The runs listing can lag behind run creation: on fourJS #1992 the first
        # evaluation saw none of the three runs created two minutes earlier.
        # Re-list a few times before treating "no runs" as success.
        for _ in range(EMPTY_RECHECKS):
            time.sleep(60)
            state, failed, waiting, passed = evaluate()
            if failed or waiting or passed:
                break
    if state == "failure":
        desc = f"{len(failed)} failed: " + ", ".join(failed)
    elif state == "pending":
        desc = f"waiting for {len(waiting)}: " + ", ".join(waiting)
    else:
        desc = f"all {len(passed)} workflow runs passed" if passed else "no checks ran for this change"
    set_status(state, desc)
    print(f"API calls this evaluation: {CALLS}")
    summary = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary:
        with open(summary, "a") as fh:
            fh.write(f"### ci-gate: {state}\n\n")
            for title, items in (("Failed", failed), ("Waiting", waiting), ("Passed", passed)):
                if items:
                    fh.write(f"**{title}**\n\n" + "".join(f"- {i}\n" for i in items) + "\n")
    sys.exit(1 if state == "failure" else 0)


if __name__ == "__main__":
    main()
