# Port suite CI

`.github/workflows/port-suite.yaml` is a focused check for the `stable-port`
branch and `enh/**` feature branches. It runs on every push to those branches
and can be started by hand from the Actions tab (**port suite** → **Run
workflow**, pick the branch).

## What it runs

1. **Read the port suite list.** Reads `openpilot/starpilot/tests/port_suite.txt`
   and fails if a listed path no longer exists.
2. **`./tools/op.sh setup`.** The same environment setup `tests.yaml` uses:
   it installs system packages, creates `.venv` with uv and puts it on `PATH`.
3. **Ruff.** Runs `ruff check` on the listed test files only, with the
   repository's `pyproject.toml` settings.
4. **Compile the cereal capnp schema.** Runs `capnpc` through scons for `log`,
   `deprecated`, `custom` and `car` (`openpilot/cereal/gen/cpp/*.capnp.h`),
   then loads `custom.capnp` and `log.capnp` with pycapnp. This catches mistakes
   in fields added to `custom.capnp`, such as duplicate ordinals or bad types.
5. **Build openpilot.** Runs a full host `scons`, starting from the
   `scons-host-x64-*` cache that `tests.yaml` saves, so the real Params
   extension, msgq, opendbc and the MPC libraries are available.
6. **Run the port suite.** Runs `pytest --import-mode=importlib` on every
   listed entry, with headless raylib and Mesa software GL set up the same way
   as the `custom pytest` jobs in `tests.yaml`.

## Adding tests

Add one repository-relative path per line to
`openpilot/starpilot/tests/port_suite.txt`. A pytest node ID such as
`path/to/test_x.py::TestY::test_z` also works. Lines starting with `#` are
comments.

## Running it locally (Linux or macOS)

```sh
./tools/op.sh setup
scons -j"$(nproc)"
grep -v '^\s*\(#\|$\)' openpilot/starpilot/tests/port_suite.txt \
  | xargs .venv/bin/python -m pytest -v --import-mode=importlib
```

On Windows, use WSL or the Actions run. Several of these tests need
Linux-only APIs (`os.O_DIRECTORY`, `os.O_NONBLOCK`), the compiled Params
extension and `capnpc`.

## Reading results

- The job summary shows which step failed. Ruff findings appear as inline
  annotations on the changed files.
- The **Run the port suite** log lists every test with `-v -rA`. The short
  summary at the end lists each `FAILED` or `ERROR` node.
- The `port-suite-results` artifact holds `junit.xml` and the full
  `pytest.log`. It is uploaded even when the run fails.
- If **Build openpilot** fails, the test step is skipped, and the native build
  needs to be fixed first. If **Compile the cereal capnp schema** fails, check
  the `capnpc` error. It names the schema line, usually a new field in
  `custom.capnp`.
