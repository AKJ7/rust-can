# Making a release

A tag such as `v0.6.0` starts [release.yml](../.github/workflows/release.yml). It runs all
tests, builds the programs and wheels, attaches them to a draft of a GitHub release, and then
publishes the crates on crates.io and `rust-can-python` on PyPI. At the end it installs both in
empty containers and exchanges a frame.

**A published version can't be changed or removed,** only yanked.

## Each time

1. Set the version in `Cargo.toml` (`workspace.package`, and in the dependencies on our own
   crates) and `python/Cargo.toml`, and update both `Cargo.lock` files.
2. In `CHANGELOG.md`, give "Unreleased" the version and the date. The workflow stops if either
   doesn't fit the tag.
3. Merge that into `main`, and wait until CI is green. Its job `package` does everything but the
   upload, and compares the API with the last version on crates.io.
4. Push the tag. If the environment `release` has reviewers, approve the uploads once the tests
   have passed.
5. Read the draft on GitHub, and publish it.

If an upload fails half way, run the failed jobs again. They skip what is there already.

## Once

- **GitHub:** create the environment `release` in the settings of the repository, with yourself
  as a required reviewer. Without that, every tag that passes the tests is published.
- **PyPI:** add a [pending publisher](https://docs.pypi.org/trusted-publishers/) for the project
  `rust-can-python`, with the workflow `release.yml` and the environment `release`. The first
  upload creates the project.
- **crates.io:** a [trusted publisher](https://crates.io/docs/trusted-publishing) belongs to a
  crate that exists. So the first version of each crate has to be uploaded by hand, with
  `cargo login` and then `tools/publish-crates.sh --execute`, which leaves out what is there.
  After that, add the workflow `release.yml` and the environment `release` in the settings of
  each crate: `rust-can`, `rust-can-core`, `rust-can-io`, `rust-can-isotp`, `rust-can-j1939`,
  `rust-can-canopen`, `rust-can-uds`, `rust-can-db`, `rust-can-doip`, `rust-can-xcp`,
  `rust-can-a2l`, `rust-can-bridge32` and `rust-can-cli`.
