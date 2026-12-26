# Security policy

## Reporting a vulnerability

Please do not open a public issue for a security problem. Use
**Security → Report a vulnerability** on this repository to send a private
report.

Only the latest commit on `main` is supported.

## Scope

The calibrator talks to a GRBL controller over a local serial port and needs
no network access or credentials. The main risk is unexpected machine motion.
Use `--dry-run` or `--simulate` to check a plan before you connect hardware,
and keep the machine's emergency stop within reach.

## Automated checks

- CI runs `pip-audit` against the requirements files and Ruff's security
  rules (`S`, from flake8-bandit) on every push, every pull request and once a
  week.
- CodeQL scans the Python code and the workflow files.
- Dependabot opens weekly update PRs for Python packages and GitHub Actions.
- The pre-commit hooks block committed private keys.
