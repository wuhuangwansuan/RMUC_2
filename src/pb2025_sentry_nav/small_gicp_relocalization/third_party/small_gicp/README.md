# small_gicp (vendored)

Vendored copy of <https://github.com/koide3/small_gicp> (v1.0.1, MIT License, see `LICENSE`).

Only the files needed by `small_gicp_relocalization` are included:

- `include/small_gicp/` — small_gicp headers
- `src/small_gicp/registration/registration.cpp`
- `src/small_gicp/registration/registration_helper.cpp`

Purpose: build the package offline without CMake FetchContent cloning the
upstream repository from GitHub at configure time.
