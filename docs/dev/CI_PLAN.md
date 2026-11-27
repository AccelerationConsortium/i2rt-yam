# CI plan — i2rt-yam SiLA connector

Companion to [`PLAN.md`](./PLAN.md) and [`TEST_PLAN.md`](./TEST_PLAN.md).

GitHub Actions (matching the sibling connectors — flex uses `.github/workflows/test.yml`; the UniteLabs template ships GitLab CI, which we replace since the repo lives on GitHub).

## 1. `test.yml` — the gate

On `push: [main]` and `pull_request: [main]`.

```yaml
strategy:
  matrix:
    include:
      - { os: ubuntu-22.04, python: "3.10" }   # production target
      - { os: ubuntu-22.04, python: "3.11" }
      - { os: macos-14,     python: "3.11" }   # arm64, validates the §2A import path
```

Steps: checkout → `astral-sh/setup-uv` (pinned, cache enabled) → `uv python install` → system deps → `uv sync --all-extras` → ruff check → ruff format --check → pytest (tiers 1–4) → upload coverage.

**System dependencies.** `ruckig==0.15.3` is sdist-only and compiles from source, so Linux runners need `build-essential` + `cmake`; macOS runners need `libusb` (`brew install libusb`) for the gs_usb path. This is the most likely cause of a first-run red build.

**Why macOS is in the matrix.** Not to test hardware — no CAN adapter on a hosted runner. It catches the two things that break without one: the `import mujoco.viewer` → glfw/GL import failure, and `gs_usb`/`pyusb` being importable at all (they are undeclared by i2rt, §2A). Both are import-time failures, so a runner catches them for free.

**Headless import smoke test** runs before pytest, as its own step — a bare `python -c "import mujoco.viewer; import unitelabs.i2rt_yam"`. When GL libraries are missing this fails with a linker error that is far more legible as a dedicated step than buried in collection errors.

## 2. `drift.yml` — upstream tracking

Weekly `schedule:` plus `workflow_dispatch`. One job: compare `AccelerationConsortium/i2rt@macos-gs-usb-support` against `i2rt-robotics/i2rt@main`, report `behind_by`, and open or update a tracking issue when non-zero (deduped by label, since the title carries the commit count). Currently 0.

**A second job was specified here and removed.** It would have installed upstream `main` in place of the pinned SHA and run the contract tests, to learn that a rebase would break us before attempting one. That cannot work as written: `tests/test_i2rt_contract.py` imports the fork's `can_backend` module at collection time, so against upstream it errors before running a single assertion — reporting a guaranteed false breakage every week and costing ~12 minutes of ruckig compilation to do it. Making it work would mean splitting the fork-specific assertions into their own module and keeping the split honest forever, for a signal the rebase procedure already produces at the moment it matters. Checking the contract against a rebased SHA is step 3 of the procedure in `docs/i2rt_integration.md`.

Non-blocking — it reports, it does not gate PRs. A scheduled job that can redden `main` through no change of ours trains people to ignore CI.

## 3. `release.yml`

Manual dispatch. `commitizen` bump (already configured in `pyproject.toml` with the `clog` pre-bump hooks carried over from flex) → tag → changelog → GitHub Release. Version scheme `semver2`, `major_version_zero = true`, tag format `v$version`.

Deployment artifacts are deferred until §12 phase 3, when the systemd/Nomad packaging decision is made (Q5 in rev 1's terms — now folded into the deployment question). If a frozen single-file executable is required, budget real time: mujoco + mink + ruckig + viser + pygame is a hostile PyInstaller target, and the OT2 connector's `single_executable_plan.md` is the precedent to read first.

## 4. What CI deliberately does not do

- **No hardware.** Tiers 5–6 require a physical arm and CAN adapter; hosted runners have neither. They run on a bench machine and are recorded in `docs/yam_acceptance.md`. If a self-hosted runner with an arm attached is ever wanted, that is a deliberate later decision with real safety implications — a CI job that can move a robot arm needs an interlock story before it needs a YAML file.
- **No coverage gate.** See `TEST_PLAN.md` §8.
- **No auto-merge of dependency bumps.** The i2rt pin is a SHA on a fork; bumping it is a judgement call gated on tier 1 passing, not a bot decision.

## 5. Secrets and access

The UniteLabs package index (`[[tool.uv.index]]`, `authenticate = "auto"`) needs credentials for `unitelabs-cdk`. Flex's conftest already handles CDK absence by stubbing it, so open-source/offline CI degrades to simulation tests rather than failing outright — worth preserving here, since it keeps the suite runnable for anyone without index access.

Store as repository secrets; do not put the index token in `pyproject.toml`.

## 6. Branch protection

`main` protected; PRs require `test.yml` green on all three matrix legs. Conventional commits enforced by the template's `pre-commit` hook (`protect-main` is bypassed only for the initial commit, per the connector-factory instructions).
