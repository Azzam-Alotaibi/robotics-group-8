# Experiment launcher timeout cleanup

The Mac navigation rerun on c1f42cc reported successful checkpoint returns, but two cold starts stalled before any controller/logging began. The runner previously returned False on wall timeout without stopping Webots. Its orphaned instance could then block later experiments. That is an infrastructure failure, separate from navigation performance.

## Change

- Each macOS/Linux launch uses a new session and its own process group. A timeout sends SIGTERM, allows two seconds, then sends SIGKILL to that same group before waiting for the parent. Keeping the parent unreaped until the last signal also covers controllers that ignore TERM after their parent exits.
- Windows uses an owned process group and targets the exact launcher PID and its descendants with taskkill /PID /T /F. No global process-name kill is used; unrelated runs are outside the cleanup scope.
- Interrupts also clean up. Cleanup failure aborts the batch instead of silently advancing beside a stuck process. A failed executable start is recorded separately.
- Every phase writes launcher_outcome.json. Mapping failures and policy outcomes retain this launcher result, including infrastructure timeouts without robot logs. A timeout is False even if an observer file already exists.
- Wall timeout values must be finite and positive. Launcher-only tests use the standard library; numerical metrics import only when running a full pair.

Navigation algorithms, physical worlds, sensors and sampling selectors are unchanged. The existing ten-run guard-feedback evidence still verifies against the same runtime fingerprint.

## Verification

12 tests pass on Windows/Python 3.13.9 and separately on Ubuntu 24.04/WSL2 Python 3.12.3. Both hosts ran actual multi-level child-process termination and subsequent launch tests. The POSIX child and grandchild ignore TERM; the unrelated sentinel survives. Additional checks cover parent reaping order, unisolated-group refusal, disappearing processes, interrupts, failed cleanup, invalid timeouts, missing executables, and observer-file false positives.

A real Windows Webots R2025a smoke test deliberately exceeded a 1 s wall timeout, recorded successful owned-tree cleanup, then launched another isolated copy on the same port (1550). The second launch exited normally with its observer result. It completed all 10 mandatory points, recorded zero contacts, and physically returned within the existing 0.35 m tolerance. The exact return error, launch results and retained truth are in verification.json and truth.jsonl.gz.

The 69 autonomy checks also pass, and scripts/verify_guard_feedback_evidence.py still independently verifies the earlier seven main-runtime plus three Mac-selector compatibility runs. Those historical navigation traces are not presented as tests of the new runner.

## Mac handoff

After updating to the commit containing this fix, run:

```text
python3 scripts/test_experiment_launcher.py
```

All 12 tests should pass. Then repeat one real Webots wall-timeout followed by a normal launch using isolated project copies. Check that the first phase reports wall_timeout with owned_posix_group cleanup, the next launch starts normally, and manually opened/unrelated Webots instances remain untouched. Native macOS cleanup is not yet certified by the Windows/Linux tests. Preserve failed cold-start attempts in the results rather than replacing them with successful retries.

The Mac navigation acceptance report is stored separately in ../2026-11-25-mac-rerun/README.md, with the source screenshot and the explicit limitation that its original raw logs were not independently read on this host.

Implementation references: Python documents start_new_session in [subprocess](https://docs.python.org/3/library/subprocess.html), group signaling in [os.killpg](https://docs.python.org/3/library/os.html#os.killpg), and Microsoft documents PID-tree termination in [taskkill](https://learn.microsoft.com/en-us/windows-server/administration/windows-commands/taskkill).
