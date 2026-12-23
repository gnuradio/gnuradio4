# Module configuration

`modules.cmake` is the checked-in workspace manifest. It declares repositories,
dependencies, build adapters, optional child-test integration, and membership
in named module groups.
`projects.local.cmake` is its ignored, machine-local extension.

## Select modules

| Group | Modules |
| --- | --- |
| `base` | core, blocks (with the algorithm library) |
| `full` | control-plane, Studio blocks and application |
| `applications` | control-plane, Studio blocks and application |

Select groups, add a registered module, or remove an optional module:

```sh
# Core stack plus applications
cmake --preset dev -DGR4_MODULE_GROUPS="base;applications"

# Add one registered module and its required dependencies
cmake --preset dev -DGR4_MODULES=gnuradio4-control-plane

# Full profile without the Studio application
cmake --preset full -DGR4_EXCLUDE_MODULES=gnuradio4-studio
```

Required dependencies are selected automatically. Excluding one is an error.

When `GR4_FETCH_DEPS` is enabled, core requires `gnuradio4-deps`.

### Migrate from the old enable switches

Update local presets and build scripts before reconfiguring. CMake can retain
the old switches in an existing cache and silently omit the requested modules.

| Removed option | Replacement |
| --- | --- |
| `-DGR4_ENABLE_CONTROL_PLANE=ON` | `-DGR4_MODULES=gnuradio4-control-plane` |
| `-DGR4_ENABLE_STUDIO=ON` | `-DGR4_MODULES=gnuradio4-studio` |

If you already set `GR4_MODULES`, append the names to the same semicolon-separated
list. For example, to select both applications and their dependencies, run

```sh
cmake --preset dev -DGR4_MODULES="gnuradio4-control-plane;gnuradio4-studio"
```

Remove old switches set to `OFF` or left empty. They already deferred to module
selection. Check the `Modules:` line in the configure output to verify the result.

When `GR4_FETCH_DEPS` is enabled, core requires `gnuradio4-deps`.

## Register a module

Add an ordered declaration after its dependencies in `modules.cmake` or in
machine-local `projects.local.cmake`:

```cmake
gr4_register_module(
  NAME gr4-radio-astronomy
  TYPE CMAKE
  SOURCE_DIR gr4-radio-astronomy
  SOURCE_KEY RADIO_ASTRONOMY
  OPTIONS_KEY RADIO_ASTRONOMY
  REPOSITORY https://github.com/example/gr4-radio-astronomy.git
  REF main
  GROUPS full
  DEPENDS gnuradio4-blocks
  TESTS)
```

The declaration creates build, download, clean, and aggregate integration and
exposes repository/ref/CMake-argument cache variables. `TESTS` enables and
registers the child test suite with the top-level `check` target. It is intended
for a locally registered project that does not have its own CI; first-party
component QA remains in its owning repository. The `CMAKE` and `NODE` module
types use generic adapters; `SOURCE_SUBDIR` covers a CMake project below a
repository root.

## Registration reference

| Argument | Meaning |
| --- | --- |
| `NAME` | Required unique target and module name |
| `TYPE` | `CMAKE` by default, or `NODE` |
| `SOURCE_DIR` | Source path; relative paths resolve below `GR4_SOURCE_ROOT` |
| `SOURCE_SUBDIR` | CMake project directory below repository root |
| `REPOSITORY` | Git URL used only when the source is missing |
| `REF` | Branch, tag, or commit; defaults to `main` |
| `SOURCE_KEY` | Cache-variable stem for `REPOSITORY` and `REF` overrides |
| `OPTIONS_KEY` | Cache-variable stem for component CMake arguments |
| `GROUPS` | Named groups that select the module |
| `DEPENDS` | Required registered modules, selected automatically |
| `OPTIONAL_DEPENDS` | Dependencies used only when independently selected |
| `SOURCE_PROVIDER` | For `NODE`, module that populates the shared repository |
| `CMAKE_ARGS` | Fixed additional arguments for a `CMAKE` child |
| `TESTS` | Enable and register child tests with the top-level `check` target |

Declarations are ordered: dependencies and source providers must come first.
Configuration rejects unknown arguments, missing values, unknown modules,
invalid cache keys, self-dependencies, forward dependencies, cycles, and
attempts to exclude a required dependency. `SOURCE_PROVIDER` and `REPOSITORY`
are mutually exclusive. Node-specific customization belongs in the owning
repository's package scripts rather than `CMAKE_ARGS`.

## Top-level options

| Option | Default | Description |
| --- | ---: | --- |
| `GR4_SOURCE_ROOT` | `src/` | First-party source repository location |
| `GR4_MODULE_GROUPS` | `base` | Registered module groups to build |
| `GR4_MODULES` | empty | Additional registered modules |
| `GR4_EXCLUDE_MODULES` | empty | Modules to remove from selected groups |
| `GR4_EXTRA_PROJECTS` | empty | Additional CMake project paths |
| `GR4_EXTRA_CMAKE_ARGS` | empty | CMake arguments for every child project |
| `GR4_BUILD_PARALLEL_LEVEL` | empty | Nested CMake job limit |
| `GR4_DEPS_CMAKE_ARGS` | empty | Arguments for the `gnuradio4-deps` build |
| `GR4_CORE_CMAKE_ARGS` | empty | Core-only CMake arguments |
| `GR4_BLOCKS_CMAKE_ARGS` | empty | Blocks-only CMake arguments |
| `GR4_CONTROL_PLANE_CMAKE_ARGS` | empty | Control-plane-only CMake arguments |
| `GR4_STUDIO_BLOCKS_CMAKE_ARGS` | empty | Studio-blocks-only CMake arguments |
| `GR4_DEPS_REPOSITORY`, `GR4_DEPS_REF` | GNU Radio, `main` | Dependency module clone source and revision |
| `GR4_CORE_REPOSITORY`, `GR4_CORE_REF` | GNU Radio, `main` | Core clone source and revision |
| `GR4_BLOCKS_REPOSITORY`, `GR4_BLOCKS_REF` | GNU Radio, `main` | Blocks clone source and revision |
| `GR4_CONTROL_PLANE_REPOSITORY`, `GR4_CONTROL_PLANE_REF` | GNU Radio, `main` | Control-plane clone source and revision |
| `GR4_STUDIO_REPOSITORY`, `GR4_STUDIO_REF` | GNU Radio, `main` | Studio clone source and revision |
| `GR4_BUILD_TESTING` | `ON` | Allow explicitly registered child-project tests |
| `GR4_FETCH_DEPS` | `ON` | Allow building third-party packages with `gnuradio4-deps` in the shared prefix. Set to `OFF` to require preinstalled packages. |
| `PREFER_SYSTEM_PACKAGES` | `ON` | Reuse compatible installed packages and build missing dependencies. Set to `OFF` to build the selected dependencies from pinned sources. |
| `GR4_WARNINGS_AS_ERRORS` | `ON` | Treat child warnings as errors |
| `GR4_ADDRESS_SANITIZER` | `OFF` | Enable AddressSanitizer in children |
| `GR4_UB_SANITIZER` | `OFF` | Enable UndefinedBehaviorSanitizer in children |
| `BUILD_SHARED_LIBS` | `ON` | Build shared libraries |
| `CMAKE_INSTALL_PREFIX` | `install/` | Shared installation prefix |
| `CMAKE_INSTALL_LIBDIR` | `lib` | Library directory under the prefix |

`GR4_STUDIO_REPOSITORY` and `GR4_STUDIO_REF` select the checkout shared by the
Studio-blocks and Node application modules.

`GR4_EXTRA_CMAKE_ARGS` applies a child-project option to all CMake modules.
For example:

```sh
cmake --preset dev \
  -DGR4_EXTRA_CMAKE_ARGS="-DUSE_CCACHE=ON" \
  -DGR4_BUILD_PARALLEL_LEVEL=6
```

`GR_BUILD_PARALLEL_LEVEL` is a core-project option; do not pass it through
`GR4_EXTRA_CMAKE_ARGS` as a workspace-wide job limit.
