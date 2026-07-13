# ICM42688 Git Tracking Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Track the complete reproducible `ICM/ICM42688` firmware project without committing generated or personal files.

**Architecture:** A project-local `.gitignore` defines the exclusion boundary. Git stages only the current project subtree, then the staged path list and size are audited before one baseline commit.

**Tech Stack:** Git, PowerShell, STM32CubeMX, Keil MDK, STM32 HAL.

---

### Task 1: Project ignore boundary

**Files:**
- Create: `.gitignore`

- [ ] Verify RED with `git check-ignore` against `STM32G431KBU/MDK-ARM/icm_42688/main.o`, `STM32G431KBU/MDK-ARM/icm_42688.uvguix.QYYF000029`, `STM32G431KBU/MDK-ARM/icm42688.c.legacy`, and `runtime/file_operation_backups`; at least the project build/user/legacy paths must currently be unignored.
- [ ] Add exact project-relative patterns for the Keil output directory, `.uvguix.*`, root-level MDK `.lst`, `*.legacy`, `runtime/`, and `tests/*.exe`.
- [ ] Re-run `git check-ignore -v` and confirm every sample maps to the intended project `.gitignore` rule.

### Task 2: Stage and audit the reproducible project

**Files:**
- Track: `.gitignore`, `icm42688-p.PDF`, `STM32G431KBU/`, `tests/`, `docs/superpowers/plans/`

- [ ] Run `git add -- .` from `ICM/ICM42688` so no sibling project is staged.
- [ ] List every staged path and fail the audit if it contains `/icm_42688/`, `.uvguix.`, `.legacy`, `/runtime/`, `.exe`, `.o`, `.axf`, `.hex`, `.map`, `.crf`, or `.d`.
- [ ] Confirm the staged set includes `main.c`, `icm42688.c`, `vofa.c`, `.ioc`, `.uvprojx`, host tests, plans, and `icm42688-p.PDF`; report staged file count and byte size.

### Task 3: Commit and verify

**Files:**
- Commit: all audited staged files under `ICM/ICM42688`

- [ ] Commit with message `feat: track icm42688 firmware project`.
- [ ] Verify the critical files with `git ls-files` and confirm `git status --short -- .` is clean.
- [ ] Re-run the three host checks and inspect the latest Keil build result (`0 Error(s), 0 Warning(s)`) as the implementation verification boundary.
