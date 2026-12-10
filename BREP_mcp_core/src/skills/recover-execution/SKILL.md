---
name: recover-execution
description: Recover a lost BREP script response or reconcile failed and cancelled CAD work without duplicating changes.
metadata:
  version: "3.0.0"
---

Find the program first. `sdk({})` lists your last programs in this session under `session` (running first, then newest, each with its state, first error code and the documents it touched). `sdk.runs.list({state: "failed"})` in a program goes further back, and `sdk.runs.list({feature: "E3"})` finds the programs that wrote a feature.

If `run({code, key})` returned no response, call it again with exactly the same code and key, within 10 minutes of the program finishing (after that the key is free and would start the program again). A key is at least 16 characters, a fresh random value such as a UUID; shorter keys are refused. With an executionId, `run({executionId})` waits for or fetches the result again. `run({executionId, halt: true})` stops the program's worker, but accepted CAD operations continue; cancel those explicitly with `sdk.operations.cancel` in a new program when the requested outcome requires it.

To continue a failed program, read its record in a new program: `sdk.runs.read({executionId})` answers its `source`, `error` and `ledger`, and `writes` indexes the calls that completed. A failed `run` reply lists them too. Repeat only what is not done, and check each against the document first, since the ledger says what was called, not what the document holds now.

The log is in memory, yours only, and bounded: a restart, another token or an old program leaves it empty. An empty log, an epoch mismatch or an expired handle is not proof that nothing happened. Inspect the document and saved artifacts before deciding whether another execution is appropriate. Do not infer rollback from failure, and do not automatically retry an external write with a new key.
