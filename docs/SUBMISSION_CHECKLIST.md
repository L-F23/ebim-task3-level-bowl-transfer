# EBiM submission checklist

The official repository-submission form requires one issue per team and task.
For this project, select **Task 3 — Assisted Living & Feeding**.

Before filing the issue:

- [ ] Push this project to a public GitHub repository.
- [ ] Confirm `Dockerfile` is visible at the repository root.
- [ ] Confirm `README.md` contains the exact build and run commands.
- [ ] Run `bash tests/smoke.sh`.
- [ ] Build all three Docker targets on an NVIDIA workstation.
- [ ] Run `bash run.sh --headless` through `TASK3_POLICY_COMPLETE`.
- [ ] Use the exact registered team name.
- [ ] Use the Member 1 / point-of-contact email from registration.
- [ ] Add supplementary links only if their integration is documented.

Issue URL:

<https://github.com/EBiM-Benchmark/submissions/issues/new?template=submission.yml>

Suggested optional notes:

> Complete Task 3 mobile-manipulation policy using a pinned EBiM baseline and
> Dockerized source overlay. The policy verifies spoon placement, contact-gated
> level bowl pickup, payload transport, return navigation, and final placement.
