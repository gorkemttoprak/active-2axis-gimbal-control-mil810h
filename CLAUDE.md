# Project development notes

- Use run_gimbal from a clean session. Keep physical parameters in src/config_gimbal.m.
- Preserve paired disturbances and compare isolation and controller changes separately.
- Keep measured results in results/. Regenerate metrics and figures from the same run.
- Keep archived figures, voltage FIS, preliminary SLX, and CAD evidence separate.
- Report numerical test status, the RMS objective and FEA availability independently.
- Do not infer compliance or hardware validation from a synthetic run.
