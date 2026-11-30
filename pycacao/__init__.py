# SPDX-FileCopyrightText: 2026 Vincent Deo
#
# SPDX-License-Identifier: LGPL-3.0-or-later
"""Deprecated: frozen, no longer maintained. The numerics still in use live in moka.aoalg."""

import warnings

warnings.warn(
    "pycacao is deprecated and no longer maintained; its numerics live in moka.aoalg "
    "(milk python/).",
    FutureWarning,
    stacklevel=2,
)
