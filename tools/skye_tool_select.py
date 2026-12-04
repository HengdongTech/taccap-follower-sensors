#!/usr/bin/python3
"""Use the local Apex Tool configuration transaction; change only dm <-> none."""
import argparse
import json
import os
import urllib.error
import urllib.request

BASE = "http://127.0.0.1:8080/api/v1/modules/tool/config"


def api(method, path="", body=None):
    headers = {"Content-Type": "application/json"}
    token = os.environ.get("APEX_CONFIG_API_TOKEN")
    if token:
        headers["x-apex-config-token"] = token
    req = urllib.request.Request(BASE + path, method=method, headers=headers,
                                 data=None if body is None else json.dumps(body).encode())
    try:
        with urllib.request.urlopen(req, timeout=45) as res:
            data = json.load(res)
    except urllib.error.HTTPError as error:
        raise RuntimeError(f"Apex {method} {path}: {error.code} {error.read().decode()}") from error
    if not data["ok"]:
        raise RuntimeError(str(data))
    return data["data"]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("selection", choices=("status", "none", "dm"))
    selection = p.parse_args().selection
    before = api("GET")
    original = before["config"]["tool_type"]
    rev = before["revision"]
    print(f"Tool={original}; revision={rev}; applied={before['applied_revision']}", flush=True)
    if selection == "status":
        return
    if before["applied_revision"] != rev or original not in ("dm", "none"):
        raise RuntimeError("Unexpected selection or pending revision; review in the Apex Tool UI")
    if original == selection:
        return
    readiness = api("GET", "/apply-readiness")
    if not readiness["ready"]:
        raise RuntimeError(str(readiness["blockers"]))
    updated = api("PATCH", body={"base_revision": rev, "schema_version": 1,
                                 "patch": {"tool_type": selection}})
    new = updated["revision"]
    try:
        api("POST", "/apply", {"revision": new, "confirm": True})
    except Exception:
        # A concurrent user edit or a lost HTTP response must not be overwritten.
        cur = api("GET")
        if cur["applied_revision"] == rev and cur["revision"] == new:
            print(f"Apply not committed; restoring previous candidate {original}", flush=True)
            restored = api("PATCH", body={"base_revision": new, "patch": {"tool_type": original}})
            print(f"Previous candidate restored, revision={restored['revision']}; "
                  f"applied revision remains {rev}", flush=True)
        raise
    final = api("GET")
    if final["applied_revision"] != new or final["config"]["tool_type"] != selection:
        raise RuntimeError("Apex did not confirm the requested effective Tool revision")
    print(f"Applied Tool={selection}; revision={new}")


if __name__ == "__main__":
    main()
