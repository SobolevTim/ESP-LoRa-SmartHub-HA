# Security Policy

## Supported Versions

The project is maintained in the main branch. Security fixes are applied to the latest state of the repository.

## Reporting a Vulnerability

If you find a vulnerability:

1. Do not publish exploit details in a public issue.
2. Create an issue with a minimal technical description and mark it as security-related.
3. Do not include credentials, Wi-Fi passwords, MQTT passwords, or private endpoints.

## Secret Handling Rules

- Never commit local `config.h` files.
- Use `config.example.h` as a template for publishing.
- If credentials were committed earlier, rotate them and clean git history before publishing.
