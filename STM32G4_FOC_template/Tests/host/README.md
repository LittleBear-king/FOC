# FOC host tests

Run from PowerShell:

```powershell
.\Tests\host\run_tests.ps1
```

The suite compiles the platform-independent FOC modules with C99, strict
warnings, and assertions for transforms, PI anti-windup, modulation, current
sensing, and safety fault latching. Generated files are placed under
`.codex-build\host-tests`.
