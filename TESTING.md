# TESTING.md — CI Build Pipeline

## What this covers
The GitHub Actions workflow at `.github/workflows/ci.yml` runs automatically on
every pull request. It performs, in order:

1. **Static analysis** — `cppcheck` (warning, performance and portability
   checks) on `SensingNode/Core/Src`. Fails the run on any finding.
2. **Build** — configures and builds the STM32 CMake project with the
   `arm-none-eabi` toolchain. Fails the run if the build breaks.

A pull request shows a single green check only if both steps pass. A red
❌ means at least one step failed — click the **Actions** tab on the repo,
open the run named after your commit, and read the failed step's log.

## Planned: unit tests
Abd El Wadod's Unity test suite in `/test` will be added as a third step,
covering individual developer functions and the Maintainer integration
functions. Until that step exists in `ci.yml`, CI does not run any unit tests,
so a green check does not mean tests passed.

## Where it runs (the two gates)
- **Gate 1 — PRs into `Maintaining`**: runs on each developer's individual
  function. This is the check Farah and Ali wait on before merging.
- **Gate 2 — PRs into `Testing`**: runs again on Farah's and Ali's combined
  functions. Integration-level tests will run here once the test step is added.

## Run the checks locally
From the `SensingNode` folder:

```
cppcheck --enable=warning,performance,portability --suppress=missingInclude --error-exitcode=1 --inline-suppr Core/Src
cmake --preset Debug
cmake --build --preset Debug
```

## What is NOT covered here
Real hardware behavior (I2C, UART, WiFi, HiveMQ) is not exercised in CI —
GitHub's runners have no board attached. Those calls are mocked in Abd El
Wadod's tests. The actual physical check (`SystemSelfTest_Run` on real
hardware) is Mostafa's responsibility and is logged separately in the
Hardware Verification sheet.