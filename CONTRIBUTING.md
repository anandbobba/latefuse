# Contributing

The most useful things you can send:

- **A log from a real robot** where the position goes wrong, in the [log format](docs/LOG_FORMAT.md). Please only share data you are allowed to share.
- A case where latefuse does badly. Open an issue with the command you ran and the table it printed.
- A new filter idea as a new switch in `include/latefuse/filter.hpp`, plus a line in `variants.hpp`.

Before a pull request: `ctest --test-dir build --output-on-failure`. If you change the filter, change `docs/latefuse.mjs` too. A test checks that both give the same answer.
