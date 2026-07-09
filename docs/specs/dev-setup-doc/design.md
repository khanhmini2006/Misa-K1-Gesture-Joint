# dev-setup-doc Skill — Design Spec

**Date:** 2026-07-03
**Status:** Approved
**Scope note:** This spec describes a **global Claude Code skill** (lives at
`~/.claude/skills/dev-setup-doc/`), not a Misa-K1-Gesture-Joint feature. It is
stored under this repo's `docs/specs/dev-setup-doc/` at the user's explicit
request, but the skill itself is project-agnostic and usable in any repo,
including new ones with no code yet.

---

## Overview

A skill that generates or intelligently updates a `docs/DEV_SETUP.md` file
telling a new developer how to get a repo running: prerequisites, install,
run, test, environment variables, project structure, and troubleshooting. It
works on any codebase — single-language or multi-stack (e.g. this repo's own
mix of Python + C++ + JS) — by detecting stacks from manifest files rather
than assuming one language.

**Non-goals:** This is not a replacement for `CLAUDE.md` (architecture/AI
guidance) or a marketing-style `README.md` (project pitch). It does not touch
either file. It also does not replace an existing project-specific
troubleshooting doc — it links to one if present rather than duplicating it.

---

## 1. Skill identity, location, activation

**Name:** `dev-setup-doc`

**Location:** `~/.claude/skills/dev-setup-doc/` (global — available in every
project, matching the request to work "regardless of when a new project is
created").

**Directory structure:**
```
~/.claude/skills/dev-setup-doc/
├── SKILL.md                          — main procedure
└── references/
    ├── stack-signals.md              — manifest file → stack/commands mapping
    ├── doc-template.md                — output document skeleton
    └── troubleshooting-patterns.md    — common setup failures per stack
```

This mirrors the reference-file pattern already used by the
`claude-automation-recommender` skill (`references/mcp-servers.md`,
`references/hooks-patterns.md`, etc.) — keeps `SKILL.md` focused on process,
keeps stack-specific data separately extensible without bloating the main
file.

**Activation:** both explicit (`/dev-setup-doc`) and model-invoked (Claude
recognizes phrases like "write a setup guide for this repo", "how would a new
dev get this running", "document how to run this project"). The
frontmatter `description` must list concrete trigger phrases so Claude
doesn't confuse this with `CLAUDE.md` generation or generic README writing.

**Output file:** `docs/DEV_SETUP.md`. If the project has no `docs/`
directory, create `DEV_SETUP.md` at the repo root. Never modifies
`README.md` or `CLAUDE.md`.

---

## 2. Stack detection and multi-stack handling

**Scan procedure** (in `SKILL.md`; the signal table itself lives in
`references/stack-signals.md`):

1. Glob the project from its root, bounded depth (e.g. 3 levels), excluding
   vendor/build noise: `node_modules/`, `.venv/`, `venv/`, `__pycache__/`,
   `build/`, `dist/`, `.git/`, `target/`, `vendor/`.
2. At each remaining directory, look for a manifest file that identifies an
   independent sub-project:

| Manifest | Stack | Install command | Run command source |
|---|---|---|---|
| `package.json` | Node/JS/TS | `npm install` / `pnpm install` / `yarn` (per lockfile present) | `scripts` field in `package.json` |
| `requirements.txt`, `pyproject.toml` | Python | `pip install -r requirements.txt` / `pip install -e .` | entry point in `pyproject.toml` or a discovered `main.py` |
| `CMakeLists.txt` | C/C++ | `mkdir build && cmake .. && make` | `add_executable` target name |
| `go.mod` | Go | `go mod download` | `go run .` |
| `Cargo.toml` | Rust | `cargo build` | `cargo run` |
| `pom.xml` / `build.gradle` | Java/Kotlin | `mvn install` / `./gradlew build` | `mvn spring-boot:run` or equivalent |
| `Gemfile` | Ruby | `bundle install` | framework-dependent |
| `composer.json` | PHP | `composer install` | framework-dependent |

3. Each manifest-bearing directory is a **stack entry**: relative path, stack
   type, install command, run command (if inferable).
4. **Multi-stack handling:** if more than one stack entry is found (e.g. this
   repo: `requirements.txt` at root + `gesture_replay/CMakeLists.txt` +
   `frontend/package.json`), the generated doc gets **one section per stack
   entry** — no attempt to merge into a single unified flow. If only one
   stack entry exists, skip the per-stack sectioning and go straight to
   Install/Run/Test.
5. **Filtering noise:** a `package.json` with no `scripts` field (dependency
   manifest only, not a runnable app) is not counted as its own stack entry —
   prevents listing incidental config directories as if they were
   sub-projects.
6. **Section naming:** name the section after where its **manifest file**
   was found, since that's the directory the install command actually runs
   from — not the directory holding the bulk of the code, if those differ.
   For a manifest at the repo root (e.g. this repo's own root-level
   `requirements.txt`, run from the repo root per its own `CLAUDE.md`), name
   the section by what it does with no path suffix, or `(repo root)` if a
   path-shaped label is wanted for visual consistency with the other
   sections — e.g. `## Python pipeline (repo root)`. For a manifest inside a
   subdirectory, use that subdirectory's path — e.g. `## C++ replay binary
   (gesture_replay/)`, `## Frontend (frontend/)`. This keeps section headers
   truthful about where to `cd` before running the install command, rather
   than pointing at wherever the stack's code happens to live.

---

## 3. Document content structure

**Overall file order:**
```
# Dev Setup Guide

## Prerequisites          — global: language/runtime versions for the whole repo
## Project Structure      — directory overview, once, not per-stack
## <Stack 1, by path>     — Install → Run → Test → Env vars (if any)
## <Stack 2, by path>     — (repeat per detected stack entry)
...
## Troubleshooting        — global, at the end
```

**Prerequisites:** derive specific versions where declared — `engines` in
`package.json`, `python_requires`/`requires-python` in `pyproject.toml`, `go
1.2x` in `go.mod`, `CMAKE_CXX_STANDARD` in `CMakeLists.txt`. If no version is
declared, name the required tool without guessing a version number.

**Project Structure:** generated from the filtered Glob results in Section
2, one-line annotation per top-level directory based on its detected stack
entry (if any). Capped at 2 levels deep to avoid an unwieldy listing.

**Per-stack Install/Run/Test:** commands come directly from the Section 2
table. Test command inferred per stack independently: `tests/` directory +
`pytest` in deps → `pytest tests/`; `package.json` with a `test` script →
`npm test`; `CMakeLists.txt` with `enable_testing()` → `ctest`. If no test
signal is found for a given stack, omit the Test subsection for that stack
entirely rather than fabricating a command — matches this repo's own
documented reality (`gesture_replay/` has no test suite; the C++ safety
work done earlier in this session explicitly noted that rather than
inventing test tooling that doesn't exist).

**Environment Variables:** scan `.env.example`/`.env.sample`/`.env.template`
both at the repo root and inside each individual stack directory (e.g. a
`server/.env.example` distinct from a root-level one). For each variable,
note required-vs-optional (based on whether a sample value is present or
left blank) and include any inline comment as the description.

**Troubleshooting:** **check before writing.** If the repo already has a
troubleshooting doc (e.g. this repo's own
`Misa-K1-Gesture-Joint/docs/troubleshooting.md`), the generated
`DEV_SETUP.md` only links to it — content is not duplicated, avoiding two
sources of truth drifting apart. Only generate a new Troubleshooting section
from `references/troubleshooting-patterns.md` when the repo has no existing
troubleshooting doc.

---

## 4. Smart update when `DEV_SETUP.md` already exists

**Marker convention** — reuses the pattern already established elsewhere in
this Claude Code setup (`update-docs` command's `<!-- AUTO-GENERATED -->`
marker), rather than inventing a new one:

```markdown
<!-- AUTO-GENERATED:START section=install-repo-root -->
...content for the Python pipeline section (manifest at repo root)...
<!-- AUTO-GENERATED:END section=install-repo-root -->
```

Each section carries its own `section=<id>`, named by the manifest's
location (e.g. `install-repo-root`, `install-gesture_replay`,
`install-frontend` — matching the naming rule from Section 2 step 6) so a
newly added stack later only requires inserting one new block, not
regenerating the whole file.

**Update procedure:**

1. Read the existing file. Split it into alternating blocks: marked
   (auto-generated, has a known `section_id`) and unmarked (hand-written —
   preserved byte-for-byte, in its original position).
2. Re-run the Section 2 stack detection against the current state of the
   repo to get the up-to-date list of stack entries.
3. For each currently-detected stack:
   - If its `section_id` already exists in the old file → replace only the
     content inside that marker pair, in place. Surrounding hand-written
     content is untouched.
   - If its `section_id` is new (e.g. a sub-project was just added to the
     repo) → insert a new marked block, positioned after the other stack
     sections and before Troubleshooting.
4. For any old `section_id` that no longer corresponds to a detected stack
   (e.g. its directory was deleted) → **do not silently delete it.** Flag it
   in the final summary as possibly stale, so the developer decides whether
   to remove it — matches the general principle of not deleting content
   without being sure it's safe to.
5. Print a summary in the same style as the existing `update-docs` command
   (Updated / Added / Flagged), not a raw diff:

```
Dev Setup Doc Update
──────────────────────────────
Updated:  install-repo-root (Python deps changed)
Added:    install-gesture_replay (new C++ sub-project detected)
Flagged:  install-old-service (directory no longer exists — review before removing)
Preserved: 3 hand-written sections untouched
──────────────────────────────
```

**Edge case — file exists with no markers at all** (hand-written before this
skill existed): do not unilaterally inject markers and overwrite the
hand-written structure. Stop and tell the user this file has never been
managed by this skill, and ask whether they want the skill to "adopt" it
(wrap the relevant existing content in markers) or keep writing it by hand
and let the skill create a separate file instead.

---

## Testing / validation approach

This is a documentation-generation skill, not application code — there is no
automated test suite to write for it (matches how skills in this Claude Code
setup are validated: by running them against real repos and inspecting
output, not unit tests). Validation happens by:

1. Running `/dev-setup-doc` against a single-stack repo (e.g. a plain Node
   project) and confirming a minimal, accurate doc is produced.
2. Running it against this repo (`Misa-K1-Gesture-Joint`, a real multi-stack
   case: Python + C++ + JS) and confirming three separate stack sections
   are produced, correctly scoped to their actual directories, with the
   existing `docs/troubleshooting.md` linked rather than duplicated.
3. Running it a second time against the same repo after the first file
   exists, confirming hand-written additions survive and only the
   auto-generated sections change.

---

## Summary of what gets built

| File | Purpose |
|---|---|
| `~/.claude/skills/dev-setup-doc/SKILL.md` | Main procedure: scan → detect stacks → generate or smart-update `docs/DEV_SETUP.md` |
| `~/.claude/skills/dev-setup-doc/references/stack-signals.md` | Manifest-file-to-stack detection table (Section 2) |
| `~/.claude/skills/dev-setup-doc/references/doc-template.md` | Output document skeleton (Section 3 structure) |
| `~/.claude/skills/dev-setup-doc/references/troubleshooting-patterns.md` | Common setup failures per stack, used only when the target repo has no existing troubleshooting doc |
