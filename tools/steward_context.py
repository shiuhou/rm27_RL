"""Read-only MCP resource for this checkout's stewardship handoff (stdio)."""

import json
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
INDEX = ROOT / ".agents/docs/REPOSITORY_STEWARDSHIP.md"
URI = "steward://rm27/handoff"
RESOURCE = {"uri": URI, "name": "RM27 stewardship handoff", "mimeType": "text/plain"}


def git(*args):
    return subprocess.run(
        ["git", "--no-optional-locks", "-c", "core.fsmonitor=false", *args],
        cwd=ROOT, check=True, capture_output=True, text=True, timeout=15,
    ).stdout.rstrip()


def handoff():
    if INDEX.resolve() != INDEX or Path(git("rev-parse", "--show-toplevel")) != ROOT:
        raise ValueError("unexpected repository or stewardship index path")
    index = INDEX.read_text(encoding="utf-8")
    paths = ["README.md", "tools/observation", "tests/test_observation_*.py"]
    committed = git("ls-tree", "-r", "--name-only", "HEAD", "--", "README.md", "tools/observation", "tests")
    delivery = [name for name in committed.splitlines()
                if not name.startswith("tests/") or Path(name).match(paths[2])]
    return "\n".join([
        f"Git root: {ROOT}", f"HEAD: {git('rev-parse', 'HEAD')}",
        "Worktrees:", git("worktree", "list", "--porcelain"),
        "Working tree (submodule contents excluded):",
        git("status", "--porcelain=v1", "-uall", "--ignore-submodules=all"),
        "Observation delivery files at HEAD:", *delivery,
        "Observation files in working tree:", git("ls-files", "--cached", "--others", "--exclude-standard", "--", *paths),
        "Saved stewardship index:", index,
    ])


def reply(request):
    method = request.get("method")
    params = request.get("params", {})
    if method == "initialize":
        return {"protocolVersion": "2025-06-18", "capabilities": {"resources": {}},
                "serverInfo": {"name": "rm27-steward", "version": "1"}}
    if method == "ping":
        return {}
    if method == "tools/list":
        return {"tools": []}
    if method == "resources/list":
        return {"resources": [RESOURCE]}
    if method == "resources/templates/list":
        return {"resourceTemplates": []}
    if method == "resources/read" and params.get("uri") == URI:
        return {"contents": [{**RESOURCE, "text": handoff()}]}
    raise KeyError(method)


def main():
    for line in sys.stdin:
        response = {"jsonrpc": "2.0", "id": None}
        try:
            request = json.loads(line)
            if "id" not in request:
                continue
            response["id"] = request["id"]
            response["result"] = reply(request)
        except KeyError:
            response["error"] = {"code": -32601, "message": "Unknown method or resource"}
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            response["error"] = {"code": -32603, "message": str(error)}
        print(json.dumps(response, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
