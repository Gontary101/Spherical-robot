#!/bin/bash
# Keep the CLI's exit status and diagnostics, including failed authentication.
exec "${COLAB_BIN:-colab}" "$@"
