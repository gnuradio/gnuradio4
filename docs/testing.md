# Testing

Tests remain owned by their component repositories and run in their CI. The
workspace profiles do not build the core or blocks tests. To build and run them
from the workspace, enable them for each component when configuring:

```sh
cmake --preset dev \
  -DGR4_CORE_CMAKE_ARGS=-DENABLE_TESTING=ON \
  -DGR4_BLOCKS_CMAKE_ARGS=-DENABLE_TESTING=ON
cmake --build --preset dev
ctest --test-dir build/dev/projects/gnuradio4-core --output-on-failure
ctest --test-dir build/dev/projects/gnuradio4-blocks --output-on-failure
```

The blocks test tree includes the tests of the algorithm library in
`gnuradio4-blocks` `library/`.

Run the selected workspace's complete integration check with:

```sh
cmake --build --preset dev --target check
```

`check` is an integration gate rather than an aggregate component-QA runner.
It builds an external OOT consumer against the installed SDK. In the full
profile, it also starts the installed control plane, verifies its health
endpoint, and confirms that its GNU Radio plugin-backed block catalog is
nonempty. Component unit and QA tests, including Studio lint and Vitest, remain
in their owning repositories' CI. The `release` profile disables explicitly
registered child tests; all other supplied profiles permit them.

`check` also runs `tests/activate-smoke.sh` on Unix hosts. It renders
`cmake/activate.sh.in` against throw-away prefixes and sources the result in
each of `sh`, `bash`, `dash` and `zsh` that is installed, so a shell-specific
mistake in the activation script (for example zsh's "no matches found" for an
unmatched glob) fails the gate. The script can also be run on its own:

```sh
tests/activate-smoke.sh
```

`check` additionally builds and runs `tests/oot-smoke`, an external consumer
that discovers all three installed CMake packages. It verifies the installed
SDK rather than allowing headers or CMake targets from source trees to leak
into consumer builds.

When `GR4_FETCH_DEPS` is enabled, `check` also runs
`dependency-selection-smoke`. It configures the dependency superbuild with a
fixture package and verifies package preference, source-only mode, test-mode
changes and explicit overrides through reconfiguration of the same build tree.
It also checks that Control Plane requires a Boost CMake package and that
Control Plane, native Studio blocks and native core/blocks tests each require
the cpp-httplib CMake package. Core and blocks without tests can use
cpp-httplib's pkg-config metadata.
