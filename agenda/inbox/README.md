# Inbox

Capture queue for brain pop-ups. Append, don't organize while you work.

## Format

`agi-capture "a new idea"` appends:

```markdown
- 14:32 [cli] a new idea
```

The phone bot appends `source: phone`. Include tags if you like:
`agi-capture "idea" --tag robot --tag infra`.

## Triage

At the start of a session or in the weekly review, go top to bottom and decide:

- **Do now** — only if it is the current focus.
- **Plan** — add to `BACKLOG.md` with priority/effort.
- **Journal** — if it is a note/idea rather than a task.
- **Delete** — if it is stale or already done.

Do not let the inbox grow silently. If it is full, triage before adding more.
