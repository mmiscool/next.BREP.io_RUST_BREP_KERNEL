---
name: import-step
description: Import a STEP artifact into BREP and qualify the resulting solids and operation outcome.
metadata:
  version: "2.0.0"
---

Find the import action and its signature with the `sdk` tool (`sdk({query: "import"})`, then `sdk({topic: "document.import"})`). For large local files, `sdk.artifacts.create` accepts a host path under the trusted local profile. Other clients can use `sdk.artifacts.begin`, `append` and `commit` with the declared byte length and SHA-256.

Create or bind the intended document and await its import. Normally let `run({code})` await the program through completion. Only request `wait_ms` explicitly when a bounded wait is needed; call `run({executionId})` to recover an unfinished or disconnected execution. Verify terminal status, resulting solids, validity, units and warnings. Report partial effects or unknown effects explicitly. Do not repeat an import merely because the connection was lost.
