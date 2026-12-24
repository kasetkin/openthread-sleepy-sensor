# Issue tracker: HTML tickets in docs/tickets_and_plans/

One HTML file per ticket, and one per plan. The ticket is also the spec, and the source of truth for its decisions and status. All paths below are relative to `docs/tickets_and_plans/` unless they start with `docs/`, `tools/` or `.githooks/`.

## Conventions

- **Ticket**: `<id>_ticket_<slug>.html`. IDs are `FW-<n>` (firmware, ESP-IDF, Thread, MQTT, power) or `TOOL-<n>` (Python tools, dev environment). Use the next free number for that prefix. File names use the lowercase ID padded to four digits: FW-7 is `fw-0007_ticket_...`.
- **New ticket**: copy `template_ticket.html`, fill every `[[...]]`, and delete the comments and unused optional parts.
- **Plan**: `<id>_plan_<slug>.html`, copied from `template_plan.html`. A ticket normally has one plan; a follow-up campaign may add another with the same ID and its own slug.
- **Phases** are P1, P2, ... in the plan. Each has its own Status (`Open`, `In progress`, `Done`) and Blocked by. A phase marked `stop` needs the owner.
- **Questions** for the owner are Q1, Q2, ... in the plan. An answered question becomes the ticket's next decision.
- **Decisions** are D1, D2, ... in the ticket, each with its date. The owner makes them. One that binds later tickets and is hard to reverse also gets an ADR in `docs/adr/`, linked both ways.
- **Status** is `Open`, `In progress` or `Closed`, then a short dated line with commits. The owner closes tickets.
- **Hardware**: say whether a result was built, flashed or verified on hardware. Never mark a phase Done on a build alone if its checks need the device.
- **Activity**: dated entries, oldest first. Append; don't rewrite.
- **Attachments**, such as text to paste into GitHub, are `<id>_note_<slug>.md`.
- **Commits** start with the ticket and phase: `FW-6 P2: ...`. `/code-review` uses this to find the spec.
- **Styles** live in `tickets.css`. No inline `<style>`. Tickets and plans are always light: no dark theme.
- **Rendering**: after writing or restyling a page, run `tools/render_check.py <page>.html`. It opens the page at phone and desktop width, in light and dark mode, and reports errors and pages that are too wide. Look at the screenshots too: it prints their folder. If the browser is missing, it prints the install command.
- **Migrated tickets** (FW-1 to FW-7, TOOL-1 and TOOL-2) predate the templates. Keep their section layout.

## Private data

Tickets are in git. Never write passwords, usernames, Wi-Fi names, Thread credentials or real network addresses in them, and remove these from pasted logs. Use `<mqtt-user>` and made-up addresses, the same one each time for the same host. The migrated tickets use these:

| Host or prefix | Address in tickets |
| --- | --- |
| Mesh-local prefix | `fd00:db8:1:1::/64` |
| Border router, mesh-local (ML-EID) | `fd00:db8:1:1:1111:2222:3333:aa01` |
| Device, mesh-local (ML-EID) | `fd00:db8:1:1:1111:2222:3333:aa02` |
| OMR prefix | `fd00:db8:2:1::/64` |
| Border router, OMR | `fd00:db8:2:1:1111:2222:3333:bb01` |
| Device, OMR | `fd00:db8:2:1:1111:2222:3333:bb02` |
| Broker host on the LAN | `192.0.2.250` |

The pre-commit hook rejects sensitive values from `secrets.yaml` (`tools/check_staged_secrets.py`), but it can't recognise other private data.

## Ticket board

`tickets.html` has one row per ticket: ID, title, status and plans. `tools/ticket_board.py` generates it, and `.githooks/pre-commit` runs that on every commit. Never edit it by hand. Preview it with `python3 tools/ticket_board.py --write`. The same tool rejects unfilled placeholders, broken links between tickets, duplicate IDs and an unknown Status.

## When a skill says "publish to the issue tracker"

Create a ticket with the next free ID, Status `Open`, the triage roles the skill names (otherwise `needs-triage`), and a first Activity entry.

## When a skill says "fetch the relevant ticket"

Find the files by ID (`ls docs/tickets_and_plans/fw-0006_*`). Read the ticket and its plans.

## How the skills use tickets and plans

- **`/to-spec`** writes the spec into a new ticket, or into the one named, and sets `ready-for-agent`.
- **`/to-tickets`** writes phases into the ticket's plan. It does not create a ticket per phase.
- **`/implement`** and **`/implement-spec`** take a phase as a ticket: `FW-6 P2`. It is ready when everything in Blocked by is Done, Closed or answered. Set it `In progress` before work and `Done` with commits after. Add an Activity entry. Stop at a `stop` phase.
- **`/code-review`** reads the ticket and its plans as the spec.

## Wayfinding operations

- **Map**: a ticket of Type `Wayfinder map`, with sections Notes, Decisions so far, Fog.
- **Child ticket**: its own ticket, with a `Part of` row naming the map and Type `wayfinder:<research|prototype|grilling|task>`.
- **Blocking**: Blocked by lists ticket IDs. All must be Closed.
- **Frontier**: children that are Open, unblocked and unassigned; lowest ID first.
- **Claim**: set Assignee and Status `In progress` before any work.
- **Resolve**: add the answer under an Answer heading, set `Closed`, then add a one-line pointer to the map's Decisions so far.
