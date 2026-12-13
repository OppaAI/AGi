# Decision Records

Short ADRs: context, decision, alternatives, consequences. Add one when a choice
is expensive to reverse or changes how you work.

## ADR-001 — Repo + GitHub as the source of truth

- **Context:** AGi is large and multi-repo; the code and docs already hold most
  project truth. A separate memory service would duplicate and drift.
- **Decision:** Use `~/AGi/agenda/` for narrative/agenda and GitHub Issues/Project
  #7 for tasks. Built-in Hermes memory for stable preferences only.
- **Alternatives:** A vector/knowledge-graph memory service; a separate wiki.
- **Consequences:** One less moving part; context must be curated in markdown.
  Add external memory later if recall across sessions becomes a real bottleneck.

## ADR-002 — One inbox, multiple capture channels

- **Context:** Brain pop-ups arrive on the PC and phone.
- **Decision:** All captures go to `agenda/inbox/`, regardless of channel. A phone
  bot (Telegram default) appends with `source: phone`; desktop appends
  `source: cli`.
- **Alternatives:** Separate notebooks per device; an always-on assistant for
  every note.
- **Consequences:** One triage surface; bot needs the PC on to poll (Telegram
  queues short outages).

## ADR-003 — Drafts before writes and pushes

- **Context:** Goals/plans change as the project evolves; automatic writes can
  create noise or bad merges.
- **Decision:** Scheduled reviews draft updates; you approve file edits and
  commits. Pushes to `dev` require explicit approval; prefer branches/PRs.
- **Alternatives:** Fully automated status/push.
- **Consequences:** Slightly slower cadence; safer history and fewer surprises.
