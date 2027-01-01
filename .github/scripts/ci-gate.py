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

The gate's own runs are excluded. Allowed-failure checks: none. GitHub dynamic
agent runs, such as Copilot review, are ignored.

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
        # The cleanup workflow is not a build or test, and must not count as one if
        # a pull request is reopened.
        if run.get("path", "").split("@")[0] in (GATE_PATH, ".github/workflows/cancel-closed-pr-runs.yml"):
            continue
        # GitHub starts dynamic agent runs, such as Copilot review. They are not CI.
        if run.get("path", "").startswith("dynamic/") or run.get("event") == "dynamic":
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



DOCS_WORKFLOW_PATHS = {".github/workflows/docs.yml", ".github/workflows/doc-gates.yml"}
NO_BUILD_DESC = "no build/test workflow ran for source changes"


def is_docs_only_path(path):
    return path.startswith("docs/") or path.startswith(".changeset/") or path.endswith(".md")


def changed_files():
    """Files changed by the pull request for SHA, or None if no pull request is known."""
    event = {}
    event_path = os.environ.get("GITHUB_EVENT_PATH")
    if event_path and os.path.exists(event_path):
        with open(event_path) as fh:
            event = json.load(fh)
    number = None
    if EVENT == "pull_request":
        number = (event.get("pull_request") or {}).get("number")
    elif EVENT == "merge_group":
        mg = event.get("merge_group") or {}
        base, head = mg.get("base_sha"), mg.get("head_sha") or SHA
        if base:
            data = api(f"/repos/{REPO}/compare/{base}...{head}")
            out = []
            for f in data.get("files", []):
                out.append(f["filename"])
                if f.get("previous_filename"):
                    out.append(f["previous_filename"])
            return out
    else:
        for pr in (event.get("workflow_run") or {}).get("pull_requests") or []:
            if (pr.get("head") or {}).get("sha") == SHA:
                number = pr.get("number")
                break
    if number is None:
        prs = api(f"/repos/{REPO}/commits/{SHA}/pulls") or []
        same_head = [pr for pr in prs if (pr.get("head") or {}).get("sha") == SHA]
        pick = same_head or prs
        if not pick:
            return None
        number = pick[0]["number"]
    files = []
    for page in range(1, 31):
        items = api(f"/repos/{REPO}/pulls/{number}/files?per_page=100&page={page}") or []
        for f in items:
            files.append(f["filename"])
            if f.get("previous_filename"):
                files.append(f["previous_filename"])
        if len(items) < 100:
            break
    return files


def source_change_without_build(runs):
    """True when the PR changes source files but no build/test workflow ran on the head."""
    try:
        files = changed_files()
    except Exception as err:
        # Fail closed: without the file list the gate cannot show a build ran for source.
        print(f"could not list changed files: {err}")
        return True
    if files is None:
        print("no pull request found for this commit; source-change rule not applied")
        return False
    source = [f for f in files if not is_docs_only_path(f)]
    if not source:
        return False
    for run in runs:
        if run.get("path", "").split("@")[0] in DOCS_WORKFLOW_PATHS:
            continue
        if run.get("conclusion") == "skipped":
            continue
        return False
    print(f"source files changed ({len(source)}), but no build/test workflow ran on {SHA}")
    return True


def evaluate(runs=None):
    failed, waiting, passed = [], [], []
    described = 0
    for run in (newest_runs() if runs is None else runs):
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


def evaluate_with_runs():
    runs = newest_runs()
    return evaluate(runs), runs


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


def closed_pull_request():
    """Number of the closed pull request being evaluated, or None. Main is never skipped."""
    if EVENT not in ("pull_request", "workflow_run"):
        return None
    event_path = os.environ.get("GITHUB_EVENT_PATH")
    if not event_path or not os.path.exists(event_path):
        return None
    with open(event_path) as fh:
        event = json.load(fh)
    numbers = []
    if EVENT == "pull_request":
        number = (event.get("pull_request") or {}).get("number")
        if number is not None:
            numbers.append(number)
    else:
        run = event.get("workflow_run") or {}
        # Main is also evaluated through workflow_run, and its commits are associated
        # with merged pull requests. Only runs started by a pull request can be skipped.
        if run.get("event") != "pull_request":
            return None
        for pr in run.get("pull_requests") or []:
            if (pr.get("head") or {}).get("sha") == SHA and pr.get("number") is not None:
                numbers.append(pr["number"])
    # Fork pull requests have no pull_requests in workflow_run events: look them up by commit.
    if not numbers:
        prs = api(f"/repos/{REPO}/commits/{SHA}/pulls") or []
        numbers = [pr["number"] for pr in prs if (pr.get("head") or {}).get("sha") == SHA]
    if not numbers:
        return None
    # Read the current state: the event payload can be stale, and a reopened pull
    # request, or another open one on the same commit, still needs its status.
    for number in numbers:
        pr = api(f"/repos/{REPO}/pulls/{number}")
        if pr.get("state") != "closed":
            return None
    return numbers[0]


def main():
    # Closed or merged pull requests do not need another ci-gate status. Exit before
    # waiting or evaluating, and leave any existing status untouched.
    try:
        closed = closed_pull_request()
    except Exception as err:
        # If the lookup fails, keep the previous evaluation rather than skipping it.
        print(f"could not check whether the pull request is closed: {err}")
        closed = None
    if closed is not None:
        print(f"pull request #{closed} is closed; ci-gate status for {SHA} left unchanged")
        sys.exit(0)
    if EVENT in ("pull_request", "merge_group"):
        # Give the path-filtered workflows time to register their runs. There is
        # no polling loop: every later workflow_run completion re-evaluates.
        time.sleep(GRACE)
    (state, failed, waiting, passed), runs = evaluate_with_runs()
    if EVENT in ("pull_request", "merge_group") and not (failed or waiting or passed):
        # The runs listing can lag behind run creation: on fourJS #1992 the first
        # evaluation saw none of the three runs created two minutes earlier.
        # Re-list a few times before treating "no runs" as success.
        for _ in range(EMPTY_RECHECKS):
            time.sleep(60)
            (state, failed, waiting, passed), runs = evaluate_with_runs()
            if failed or waiting or passed:
                break
    # A source change must have run at least one build or test workflow. Docs
    # audits alone, or no runs at all, do not pass it (chrono-rs #931 merged
    # with only the documentation audit on its head).
    no_build = state != "failure" and source_change_without_build(runs)
    if no_build:
        state = "failure"
        desc = NO_BUILD_DESC
    elif state == "failure":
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
