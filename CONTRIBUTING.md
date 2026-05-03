# Contributing

Thanks for your interest in this project.

## Workflow

1. Fork the repository or create a working branch.
2. Make focused changes in one logical area.
3. Update related README files when behavior changes.
4. Ensure local secrets are not included in commits.
5. Open a pull request with a clear description.

## Coding Notes

- Keep packet structures in sync between sensors and hub.
- Avoid breaking existing command codes and flag values.
- Prefer small, reviewable commits.

## Before Pull Request

- Check `git diff` for accidental secret leaks.
- Verify that `config.h` files are not tracked.
- Confirm links and setup steps in documentation are valid.
