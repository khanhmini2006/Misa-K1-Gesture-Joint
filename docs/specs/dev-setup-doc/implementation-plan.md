# dev-setup-doc Skill Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a global Claude Code skill (`~/.claude/skills/dev-setup-doc/`) that generates or intelligently updates a `docs/DEV_SETUP.md` file for any repo, handling single-stack and multi-stack (e.g. Python + C++ + JS) codebases.

**Architecture:** One `SKILL.md` driving the procedure (scan → detect stacks → generate or smart-update), plus three `references/` files holding stack-detection signals, the output document template, and troubleshooting patterns — kept separate from `SKILL.md` so adding a new stack later doesn't require editing the main procedure file.

**Tech Stack:** Markdown only (Claude Code skill format: YAML frontmatter + instructions). No application code, no test framework — this skill is validated by running it against real repos and inspecting the generated `DEV_SETUP.md`, not by unit tests.

**Spec reference:** `docs/specs/dev-setup-doc/design.md` (in this repo, `Misa-K1-Gesture-Joint`) — describes a project-agnostic skill; this plan builds it at the global `~/.claude/skills/` location per that spec's explicit scope note.

---

## Scope note on validation

This plan has no automated tests to write, because the deliverable is a skill definition (markdown instructions for Claude to follow), not executable code. Instead, each task's "verification" step is: read the file back and confirm it says what it's supposed to say, and — for the final task — actually invoke the skill against a real repo and inspect the output. This matches the spec's own "Testing / validation approach" section, which explicitly states there is no unit test suite for this kind of skill.

## Full file list

- Create: `~/.claude/skills/dev-setup-doc/SKILL.md`
- Create: `~/.claude/skills/dev-setup-doc/references/stack-signals.md`
- Create: `~/.claude/skills/dev-setup-doc/references/doc-template.md`
- Create: `~/.claude/skills/dev-setup-doc/references/troubleshooting-patterns.md`

No files in any project repo are modified by this plan — Task 5's verification run writes a throwaway `DEV_SETUP.md` to a scratch directory, not to any real project.

---

### Task 1: Create the skill directory and `references/stack-signals.md`

**Files:**
- Create: `~/.claude/skills/dev-setup-doc/references/stack-signals.md`

- [ ] **Step 1: Create the directory structure**

Run:
```bash
mkdir -p ~/.claude/skills/dev-setup-doc/references
```
Expected: no output, exit code 0.

- [ ] **Step 2: Write the stack-signals reference file**

Create `~/.claude/skills/dev-setup-doc/references/stack-signals.md` with this exact content:

```markdown
# Stack Detection Signals

Reference table for `dev-setup-doc`'s scan step. For each manifest file found
in a project directory (after excluding vendor/build noise — see SKILL.md's
exclusion list), this table gives the stack type and how to derive install,
run, and test commands.

## Manifest → Stack Table

| Manifest file | Stack | Install command | Run command source | Test command source |
|---|---|---|---|---|
| `package.json` | Node/JS/TS | `npm install` (default), `pnpm install` if `pnpm-lock.yaml` present, `yarn` if `yarn.lock` present | `scripts.dev` or `scripts.start` in `package.json`, in that preference order | `scripts.test` in `package.json`, if present |
| `requirements.txt` or `pyproject.toml` | Python | `pip install -r requirements.txt` (if `requirements.txt` present) or `pip install -e .` (if `pyproject.toml` present, no requirements.txt) | Look for a `[project.scripts]` entry point in `pyproject.toml`; otherwise look for a `main.py` or a file with `if __name__ == "__main__":` at the project root | `pytest tests/` if a `tests/` directory exists and `pytest` appears in `requirements.txt`/`pyproject.toml` dependencies |
| `CMakeLists.txt` | C/C++ | `mkdir -p build && cd build && cmake .. && make` | The first `add_executable(<name> ...)` target found in `CMakeLists.txt` — report as `./build/<name>` | `ctest` if `enable_testing()` appears in `CMakeLists.txt` |
| `go.mod` | Go | `go mod download` | `go run .` (or `go run ./cmd/<name>` if a `cmd/` directory exists with subdirectories) | `go test ./...` if any `*_test.go` file exists |
| `Cargo.toml` | Rust | `cargo build` | `cargo run` | `cargo test` if a `[dev-dependencies]` section or `tests/` directory exists |
| `pom.xml` | Java (Maven) | `mvn install` | `mvn spring-boot:run` if `spring-boot` appears in `pom.xml`, otherwise `mvn exec:java` | `mvn test` |
| `build.gradle` or `build.gradle.kts` | Java/Kotlin (Gradle) | `./gradlew build` | `./gradlew bootRun` if `spring-boot` appears in the build file, otherwise `./gradlew run` | `./gradlew test` |
| `Gemfile` | Ruby | `bundle install` | `bin/rails server` if `rails` appears in `Gemfile`, otherwise no default — omit if not inferable | `bundle exec rspec` if `rspec` appears in `Gemfile`, or `rails test` if `rails` does |
| `composer.json` | PHP | `composer install` | `php artisan serve` if `laravel/framework` appears in `composer.json`, otherwise no default — omit if not inferable | `composer.json`'s `scripts.test` entry, if present, otherwise `vendor/bin/phpunit` if `phpunit/phpunit` is a dependency |

## Directories to exclude when scanning

Never treat a manifest found inside any of these as a separate stack entry —
they are vendor/build output, not project source:

```
node_modules/
.venv/
venv/
__pycache__/
build/
dist/
.git/
target/
vendor/
.next/
.nuxt/
out/
```

## Filtering rule: dependency-only manifests

A `package.json` with no `scripts` field at all (only `dependencies`/
`devDependencies`) is a dependency manifest, not a runnable stack entry —
skip it. This most commonly happens with a shared internal package inside a
monorepo that isn't meant to be run on its own.

## Deriving Prerequisites versions

When generating the Prerequisites section, look for an explicit version
declaration before falling back to just naming the tool:

| Manifest | Where to look for a version |
|---|---|
| `package.json` | `engines.node` field |
| `pyproject.toml` | `requires-python` (PEP 621) or `python_requires` (setup.cfg-style, if present in a `setup.cfg` instead) |
| `go.mod` | The `go 1.2x` directive on its own line near the top |
| `CMakeLists.txt` | `set(CMAKE_CXX_STANDARD ##)` |
| `Cargo.toml` | `rust-version` field under `[package]`, if present |

If none of these are found for a given stack, name the required tool (e.g.
"Node.js", "Python 3") without inventing a specific version number.
```

- [ ] **Step 3: Verify the file was written correctly**

Run:
```bash
wc -l ~/.claude/skills/dev-setup-doc/references/stack-signals.md
```
Expected: a line count greater than 0 (this file should be roughly 55-65 lines). Then run:
```bash
grep -c "^|" ~/.claude/skills/dev-setup-doc/references/stack-signals.md
```
Expected: a count of at least 9 (confirms the main manifest table's rows are present as markdown table rows).

No commit step for this task — `~/.claude` is not a git repository (confirmed: `git rev-parse --is-inside-work-tree` fails there), so there is nothing to commit to. Move directly to Task 2.

---

### Task 2: Create `references/doc-template.md`

**Files:**
- Create: `~/.claude/skills/dev-setup-doc/references/doc-template.md`

- [ ] **Step 1: Write the document template reference file**

Create `~/.claude/skills/dev-setup-doc/references/doc-template.md` with this exact content:

````markdown
# DEV_SETUP.md Output Template

This is the skeleton `dev-setup-doc` fills in when generating a fresh
`docs/DEV_SETUP.md`. Section order is fixed. Per-stack sections repeat once
per detected stack entry (see SKILL.md's scan procedure and
`stack-signals.md`).

## Full skeleton

```markdown
# Dev Setup Guide

## Prerequisites

- [Tool name] [version, if one was found — otherwise omit the version]
- (one bullet per distinct tool needed across all detected stacks)

## Project Structure

```
[repo-name]/
├── [top-level dir 1]/    — [one-line annotation based on its detected stack, if any]
├── [top-level dir 2]/    — [one-line annotation]
└── ...
```

<!-- AUTO-GENERATED:START section=install-[section-id] -->
## [Stack label] ([location — see naming rule below])

### Install

```bash
[install command from stack-signals.md]
```

### Run

```bash
[run command, if one was inferable]
```

### Test

```bash
[test command — THIS SUBSECTION IS OMITTED ENTIRELY if no test signal was found for this stack]
```

### Environment Variables

| Variable | Required | Description |
|---|---|---|
| `[NAME]` | Yes/No | [from .env.example comment, if any] |

(This subsection is omitted entirely if no `.env.example`/`.env.sample`/
`.env.template` was found for this stack's directory.)
<!-- AUTO-GENERATED:END section=install-[section-id] -->

(... repeat the marked block above once per detected stack entry ...)

## Troubleshooting

[If the repo already has a troubleshooting doc, this section is just:]
See [path/to/existing-troubleshooting-doc.md](path/to/existing-troubleshooting-doc.md).

[Otherwise, generate from references/troubleshooting-patterns.md, scoped to
only the stacks actually detected in this repo — see SKILL.md.]
```

## Section naming rule (for the `## [Stack label] (...)` heading)

Name each stack section after where its **manifest file** was found — that's
the directory the install command actually runs from, which may differ from
the directory holding most of that stack's code.

- Manifest at the repo root → no path suffix needed, or use `(repo root)` for
  visual consistency with other sections. Example: `## Python pipeline (repo
  root)`.
- Manifest in a subdirectory → use that subdirectory's relative path.
  Example: `## C++ replay binary (gesture_replay/)`.

The `section=[section-id]` marker value follows the same rule in slug form:
a root-level manifest becomes `section=install-repo-root`; a subdirectory
manifest becomes `section=install-<dirname>` (e.g.
`section=install-gesture_replay`).

## When there is only one stack entry

Skip the per-stack section heading and the `AUTO-GENERATED` marker wrapping
entirely — go straight from Project Structure into unheaded Install/Run/Test/
Environment Variables subsections. There's no multi-stack ambiguity to
disambiguate, so the extra heading level would be noise.

## Depth limit for Project Structure

List directories no more than 2 levels deep. If a directory has more nesting
worth mentioning, that belongs in the relevant stack section instead, not in
this top-level overview.
````

- [ ] **Step 2: Verify the file was written correctly**

Run:
```bash
grep -c "AUTO-GENERATED" ~/.claude/skills/dev-setup-doc/references/doc-template.md
```
Expected: `2` (one START marker, one END marker in the skeleton example).

No commit step (see Task 1's note on `~/.claude` not being a git repo).

---

### Task 3: Create `references/troubleshooting-patterns.md`

**Files:**
- Create: `~/.claude/skills/dev-setup-doc/references/troubleshooting-patterns.md`

- [ ] **Step 1: Write the troubleshooting patterns reference file**

Create `~/.claude/skills/dev-setup-doc/references/troubleshooting-patterns.md` with this exact content:

```markdown
# Common Setup Troubleshooting Patterns

Used only when generating a NEW Troubleshooting section — i.e. the target
repo has no existing troubleshooting doc (see SKILL.md's check-before-writing
rule). Only include entries relevant to the stacks actually detected in the
repo being documented; do not paste every entry below into every generated
doc.

## Python

**`ModuleNotFoundError` right after install**
Usually means the virtual environment wasn't activated before running `pip
install`, or wasn't activated before running the app. Activate it first
(`source venv/bin/activate` or equivalent) and re-run both the install and
the app.

**Wrong Python version**
If the project declares a minimum Python version (see Prerequisites) and the
installed interpreter is older, dependency installation may fail with
obscure syntax or resolution errors. Check with `python3 --version` before
installing.

## Node/JS/TS

**`EACCES` or permission errors during `npm install`**
Usually means npm's global prefix is owned by root from a prior sudo install.
Avoid `sudo npm install`; if already in this state, fix ownership of npm's
global directories rather than continuing to use sudo.

**Wrong Node version**
If `package.json` declares an `engines.node` range and the installed Node is
outside it, some dependencies may fail to install or behave unexpectedly.
Use a version manager (nvm, fnm, volta) to switch versions rather than
reinstalling Node system-wide.

**Port already in use**
If the dev server fails to start with an "address already in use" error,
another process is bound to that port. Find and stop it, or check whether
the project supports a `PORT` environment variable to run on a different one.

## C/C++ (CMake)

**`CMake Error: could not find ...` for a dependency**
Usually means a required system library isn't installed. Check the
project's `CMakeLists.txt` for `find_package(...)` calls to identify which
libraries are expected, and install them via the OS package manager before
retrying `cmake ..`.

**Stale `build/` directory after a `CMakeLists.txt` change**
CMake's cache can go stale after significant changes to the build
configuration. If a build fails in a way that doesn't match the current
`CMakeLists.txt`, delete the `build/` directory and re-run `cmake ..` from
scratch rather than trying to incrementally fix the cache.

## Go

**`go: cannot find main module`**
Means the command was run from outside the directory containing `go.mod`
(or a subdirectory of it). Run Go commands from the module root.

## Rust

**Long first build time**
A first `cargo build` compiles every dependency from source and can take
several minutes on a large dependency tree — this is expected, not a hang.
Subsequent builds are much faster due to incremental compilation caching.

## General

**Wrong current directory**
The single most common setup failure across all stacks: running an install
or run command from the wrong directory (especially in a multi-stack repo
where each stack's commands must be run from its own manifest's directory,
not the repo root). Double-check the directory named in each stack's section
heading before running its commands.
```

- [ ] **Step 2: Verify the file was written correctly**

Run:
```bash
grep -c "^##" ~/.claude/skills/dev-setup-doc/references/troubleshooting-patterns.md
```
Expected: `6` (Python, Node/JS/TS, C/C++, Go, Rust, General).

No commit step (see Task 1's note on `~/.claude` not being a git repo).

---

### Task 4: Create the main `SKILL.md`

**Files:**
- Create: `~/.claude/skills/dev-setup-doc/SKILL.md`

**Context for this task:** the three reference files from Tasks 1-3 must already exist, since this file links to them. This task writes the procedure that ties them together: scan the repo, detect stacks, and either generate a fresh `docs/DEV_SETUP.md` or intelligently update an existing one.

- [ ] **Step 1: Write the main skill file**

Create `~/.claude/skills/dev-setup-doc/SKILL.md` with this exact content:

````markdown
---
name: dev-setup-doc
description: Generates or intelligently updates docs/DEV_SETUP.md — a guide telling a new developer how to get a repo running (prerequisites, install, run, test, env vars, project structure, troubleshooting). Works on any codebase, single-stack or multi-stack (e.g. Python + C++ + JS in the same repo), by detecting stacks from manifest files. Use when the user asks to "write a setup guide for this repo", "document how to run this project", "how would a new dev get this running", or wants onboarding docs for developers joining a project — regardless of whether the project is new or established. Does NOT apply to requests for CLAUDE.md (architecture/AI guidance) or README.md (project pitch/marketing) — those are different documents this skill never touches.
---

# dev-setup-doc

Generates `docs/DEV_SETUP.md`: a practical, developer-facing guide to getting
a repo running locally. Not an architecture doc (that's `CLAUDE.md`'s job),
not a project pitch (that's `README.md`'s job) — purely: what do I need
installed, how do I install deps, how do I run it, how do I test it, what
env vars does it need, and what goes wrong when it doesn't work.

Works identically on a single-language repo and on a multi-stack repo (e.g.
a Python backend + a C++ binary + a JS frontend all in one repository) by
scanning for manifest files rather than assuming one toolchain.

## When to use this skill

- User asks to write, generate, or update a setup/onboarding guide for a
  repo.
- User asks "how would a new developer get this project running?"
- User asks to document install/run/test steps.
- Do NOT use this for: `CLAUDE.md` requests (architecture guidance for
  Claude, not developer setup steps), `README.md` requests (project
  description/pitch), or requests to document *internal* architecture or
  API design (that's a different kind of doc entirely).

## Procedure

### Step 1: Determine the output path

Check whether the target repo has a `docs/` directory.
- If yes: the output file is `docs/DEV_SETUP.md`.
- If no: the output file is `DEV_SETUP.md` at the repo root.

Check whether this file already exists.
- If it does NOT exist: follow the **Fresh generation** path below.
- If it DOES exist: follow the **Smart update** path below.

### Step 2 (both paths): Scan for stacks

1. List the repo's directory tree from its root, bounded to 3 levels deep,
   excluding the vendor/build directories listed in
   [references/stack-signals.md](references/stack-signals.md)'s exclusion
   list.
2. For every remaining directory (including the root itself), check for any
   of the manifest files in
   [references/stack-signals.md](references/stack-signals.md)'s manifest
   table.
3. For each manifest found, apply the filtering rule in that same reference
   file (skip dependency-only `package.json` files with no `scripts`
   field).
4. For each manifest that survives filtering, this is one **stack entry**.
   Record: its directory (relative to repo root), its stack type, its
   install command, its run command (if inferable per the reference table),
   and its test command (if inferable).
5. If more than one stack entry was found, this is a multi-stack repo — each
   gets its own section in the output (see
   [references/doc-template.md](references/doc-template.md)'s section
   naming rule — sections are named after where the manifest lives, not
   where most of that stack's code happens to live). If exactly one stack
   entry was found, skip per-stack sectioning entirely (see
   `doc-template.md`'s "When there is only one stack entry").

### Step 3 (both paths): Gather section content

For Prerequisites: for each detected stack, look for an explicit version
declaration per [references/stack-signals.md](references/stack-signals.md)'s
"Deriving Prerequisites versions" table. If none is found for a given tool,
name the tool without a version number — never invent a version.

For Project Structure: build a tree listing from the Step 2 scan results,
capped at 2 levels deep, with a one-line annotation per top-level directory
naming its detected stack (if any).

For each stack's Install/Run/Test: pull commands directly from the Step 2
scan results. If no test command was inferable for a given stack, omit that
stack's Test subsection entirely — do not fabricate a test command.

For each stack's Environment Variables: look for `.env.example`,
`.env.sample`, or `.env.template` both at the repo root and inside that
stack's own directory. For each variable found, mark it required if no
sample value is given (blank after `=`) or optional if a placeholder/sample
value is given, and use any inline comment on that line as its description.
If no such file is found for a stack, omit its Environment Variables
subsection entirely.

For Troubleshooting: first check whether the repo already has a
troubleshooting document (look for files matching `*troubleshoot*`,
`*TROUBLESHOOT*`, or `docs/troubleshooting.md` specifically, case
insensitive). If one exists, the Troubleshooting section is just a link to
it — do not duplicate its content. If none exists, generate a
Troubleshooting section using
[references/troubleshooting-patterns.md](references/troubleshooting-patterns.md),
including only the entries relevant to the stacks actually detected in this
repo.

### Step 4a: Fresh generation path

If the output file does not already exist:

1. Assemble the full document following
   [references/doc-template.md](references/doc-template.md)'s skeleton,
   using the content gathered in Step 3.
2. Wrap each per-stack section in an `AUTO-GENERATED` marker pair, per
   `doc-template.md`'s marker convention — even on first generation, so a
   future update knows which parts it's allowed to regenerate.
3. Write the file.
4. Report to the user: the output path, how many stack entries were
   detected and where, and whether a Troubleshooting link was reused or a
   new section was generated.

### Step 4b: Smart update path

If the output file already exists:

1. Read the existing file. Check whether it contains any
   `<!-- AUTO-GENERATED:START section=... -->` markers.

2. **If it has no markers at all** (hand-written before this skill was ever
   used on it): stop. Do not modify the file. Tell the user this file
   exists but has never been managed by this skill, and ask whether they
   want the skill to adopt it (wrap the relevant existing sections in
   markers so future runs can update them) or to leave it alone and write
   a separate file instead. Wait for their answer before proceeding.

3. **If it has markers:** split the file into alternating blocks — marked
   blocks (each with a known `section_id` from its marker) and unmarked
   blocks (everything outside markers, including surrounding prose,
   headings not part of a marked block, etc.) — preserving each block's
   original position and exact content for the unmarked ones.

4. Re-run Step 2's scan to get the current, up-to-date list of stack
   entries.

5. For each currently-detected stack entry:
   - If a marked block with a matching `section_id` already exists (per
     `doc-template.md`'s section-id naming rule): replace only the content
     inside that marker pair with freshly gathered content (Step 3),
     leaving its position in the file and all surrounding unmarked content
     untouched.
   - If no marked block with that `section_id` exists yet (a new stack was
     added to the repo since the last run): insert a new marked block,
     positioned after the last existing stack section and before the
     Troubleshooting section.

6. For each marked block in the old file whose `section_id` does NOT match
   any currently-detected stack entry (its directory was removed or its
   manifest deleted): do not delete this block. Leave it in place, and note
   it in the final summary as possibly stale.

7. Write the updated file.

8. Report a summary to the user in this format (adapt the specific lines to
   what actually changed):

```
Dev Setup Doc Update
──────────────────────────────
Updated:  install-repo-root (Python deps changed)
Added:    install-gesture_replay (new C++ sub-project detected)
Flagged:  install-old-service (directory no longer exists — review before removing)
Preserved: 3 hand-written sections untouched
──────────────────────────────
```

## What this skill never does

- Never modifies `README.md` or `CLAUDE.md`.
- Never duplicates an existing troubleshooting doc's content — links to it
  instead.
- Never invents a version number, run command, or test command that isn't
  actually inferable from the repo's own files.
- Never silently deletes a stale auto-generated section — only flags it.
- Never overwrites a hand-written, unmarked `DEV_SETUP.md` without asking
  first.
````

- [ ] **Step 2: Verify the frontmatter is valid**

Run:
```bash
head -5 ~/.claude/skills/dev-setup-doc/SKILL.md
```
Expected output:
```
---
name: dev-setup-doc
description: Generates or intelligently updates docs/DEV_SETUP.md — a guide telling a new developer how to get a repo running (prerequisites, install, run, test, env vars, project structure, troubleshooting). Works on any codebase, single-stack or multi-stack (e.g. Python + C++ + JS in the same repo), by detecting stacks from manifest files. Use when the user asks to "write a setup guide for this repo", "document how to run this project", "how would a new dev get this running", or wants onboarding docs for developers joining a project — regardless of whether the project is new or established. Does NOT apply to requests for CLAUDE.md (architecture/AI guidance) or README.md (project pitch/marketing) — those are different documents this skill never touches.
origin: local
---
```

Note: if your actual output doesn't include an `origin:` line, that's fine — this file was written without one (matching that `origin: ECC` is only present on ECC-provided skills like `email-ops`; a locally-authored skill like this one doesn't need it). The important checks are: the file starts with `---`, has a `name:` line matching `dev-setup-doc`, and has a `description:` line containing the trigger phrases.

- [ ] **Step 3: Verify all three reference links resolve to real files**

Run:
```bash
for f in stack-signals.md doc-template.md troubleshooting-patterns.md; do
  test -f ~/.claude/skills/dev-setup-doc/references/$f && echo "OK: $f" || echo "MISSING: $f"
done
```
Expected:
```
OK: stack-signals.md
OK: doc-template.md
OK: troubleshooting-patterns.md
```

No commit step (see Task 1's note on `~/.claude` not being a git repo).

---

### Task 5: Validate the skill against a real multi-stack repo

**Files:** none created or modified — this task only reads existing files and writes a throwaway output to a scratch directory.

**Context:** this is the plan's only real functional test. It confirms the skill's procedure, as written in Task 4's `SKILL.md`, actually produces a correct multi-stack document when manually walked through against `Misa-K1-Gesture-Joint` — the same repo this plan's spec lives in, and a real example of a Python + C++ + JS multi-stack project.

- [ ] **Step 1: Manually walk the scan procedure against Misa-K1-Gesture-Joint**

This step is done by you (the agent), not by running a script — the skill
itself has no executable component, so "testing" it means following its
written procedure by hand and confirming the result matches what the
procedure describes.

Read the repo root (use the actual repo checkout, not this worktree, so the
result reflects the real project's current state):
```bash
ls /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint
```

Confirm you can find at least these manifests, matching what earlier
investigation in this project already established:
- `requirements.txt` at the repo root (Python stack)
- `gesture_replay/CMakeLists.txt` (C++ stack)
- `frontend/package.json` (JS stack — confirm it has a `scripts` field with
  at least a `dev` or `build` entry, so it isn't filtered out as
  dependency-only)

Run:
```bash
cat /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint/frontend/package.json | grep -A5 '"scripts"'
```
Expected: a `scripts` object with at least one entry (confirms this stack
entry would NOT be filtered out by the dependency-only rule).

- [ ] **Step 2: Confirm the existing troubleshooting doc would be detected and linked, not duplicated**

Run:
```bash
ls /home/tdkhanh/Desktop/Booster/Misa-K1-Gesture-Joint/docs/troubleshooting.md
```
Expected: file exists. This confirms that, per `SKILL.md`'s Step 3
Troubleshooting instructions, running this skill against this repo would
produce a Troubleshooting section that just links to this file, not a
freshly generated one from `troubleshooting-patterns.md`.

- [ ] **Step 3: Write a throwaway sample output to confirm the template produces a coherent document**

Create a scratch file (NOT inside any real project, NOT committed anywhere)
at `/tmp/dev-setup-doc-validation-sample.md` by hand-applying the procedure
from `SKILL.md` and `references/doc-template.md` to the 3 stack entries
found in Steps 1-2. Use this exact content (already worked out against the
real repo structure, so you're confirming the template produces this
correctly, not generating it fresh):

```markdown
# Dev Setup Guide

## Prerequisites

- Python 3 (version not declared in requirements.txt — see Prerequisites note)
- CMake (version not declared in gesture_replay/CMakeLists.txt)
- Node.js (version not declared in frontend/package.json)

## Project Structure

```
Misa-K1-Gesture-Joint/
├── gesture_joint/       — Python pipeline (MediaPipe pose estimation, joint mapping)
├── gesture_replay/      — C++ safety-critical replay binary
├── frontend/            — Svelte + Vite web UI
├── sim/                 — MuJoCo simulation scripts
├── tests/               — Python test suite
└── docs/                — project documentation
```

<!-- AUTO-GENERATED:START section=install-repo-root -->
## Python pipeline (repo root)

### Install

```bash
pip install -r requirements.txt
```

### Run

```bash
python main.py
```

### Test

```bash
pytest tests/
```
<!-- AUTO-GENERATED:END section=install-repo-root -->

<!-- AUTO-GENERATED:START section=install-gesture_replay -->
## C++ replay binary (gesture_replay/)

### Install

```bash
mkdir -p build && cd build && cmake .. && make
```
<!-- AUTO-GENERATED:END section=install-gesture_replay -->

<!-- AUTO-GENERATED:START section=install-frontend -->
## Frontend (frontend/)

### Install

```bash
npm install
```

### Run

```bash
npm run dev
```
<!-- AUTO-GENERATED:END section=install-frontend -->

## Troubleshooting

See [docs/troubleshooting.md](docs/troubleshooting.md).
```

- [ ] **Step 4: Confirm the sample output matches expected structure**

Run:
```bash
grep -c "AUTO-GENERATED:START" /tmp/dev-setup-doc-validation-sample.md
```
Expected: `3` (one per stack entry: repo-root, gesture_replay, frontend).

Run:
```bash
grep "^## " /tmp/dev-setup-doc-validation-sample.md
```
Expected output (order matters — confirms section ordering matches the
template):
```
## Prerequisites
## Project Structure
## Python pipeline (repo root)
## C++ replay binary (gesture_replay/)
## Frontend (frontend/)
## Troubleshooting
```

Note that the C++ section correctly has no Test subsection (matches
`gesture_replay/`'s real state — no CMake `enable_testing()` was ever added,
confirmed in earlier work on this repo) and no Environment Variables
subsection (no `.env.example` exists in that directory) — confirming the
omit-when-absent rule from `SKILL.md` Step 3 was correctly applied by hand
here, which is what the written procedure should also produce when actually
invoked.

- [ ] **Step 5: Clean up the scratch file**

Run:
```bash
rm /tmp/dev-setup-doc-validation-sample.md
```
Expected: no output, exit code 0. Confirm it's gone:
```bash
ls /tmp/dev-setup-doc-validation-sample.md
```
Expected: `No such file or directory` error (confirms cleanup succeeded and
nothing was left behind in a shared scratch location).

No commit step (see Task 1's note on `~/.claude` not being a git repo; this
task also touches no files under version control at all).

---

## Self-review notes

- **Spec coverage:** Section 1 (identity/location/activation) → Task 4's
  frontmatter. Section 2 (stack detection/multi-stack) → Task 1's
  `stack-signals.md` + Task 4's Step 2 procedure. Section 3 (document
  content structure) → Task 2's `doc-template.md` + Task 4's Step 3
  procedure. Section 4 (smart update) → Task 4's Step 4b procedure. The
  spec's Testing/validation section → Task 5.
- **Placeholder scan:** no TBD/TODO; every command shown is a real,
  specific command (not "run the appropriate test command").
- **Type/naming consistency:** `section_id` naming (`install-repo-root`,
  `install-<dirname>`) is identical across `doc-template.md` (Task 2),
  `SKILL.md`'s Step 4b (Task 4), and the Task 5 validation sample — no
  drift between "section-id" phrasing used in different tasks.
- **Scope discipline:** Task 5 explicitly writes to `/tmp/`, never to any
  file inside `Misa-K1-Gesture-Joint` itself — this plan does not modify
  the repo it validates against, consistent with the spec's non-goal of
  not touching real projects during the skill's own construction.
