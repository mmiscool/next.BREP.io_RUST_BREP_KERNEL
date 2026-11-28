---
name: edit-assembly
description: Edit BREP assembly components and constraints while preserving work-part context and component identity.
metadata:
  version: "2.0.0"
---

Inspect the current document, work-part context and assembly component identities. List the assembly actions with the `sdk` tool (`sdk({topic: "assembly"})`) and read the exact signatures you need (`sdk({topic: "assembly.add_constraint"})`) before calling them from a `run` program. Distinguish an occurrence from its source part: editing a source may affect multiple occurrences. Use live component and constraint identifiers.

Await edits sequentially. Reinspect constraints, component transforms and interference relevant to the user request. Check that the intended work part remains active before a UI-driven step. Save only the documents authorized by the requested change; explain any unresolved constraints.
